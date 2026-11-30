/*
 * Multi_Ant V1.1 - transceiver firmware for the CSI reception test.
 *
 * Flash onto each transceiver ESP32-S3 (U4). It listens for the test access
 * point's numbered packets, captures CSI for each one and checks it once a
 * second. Results print on the transceiver's own USB port (USB1..USB4).
 *
 * Written with AI assistance (Claude). Review before relying on it.
 *
 * Console commands (USB-Serial/JTAG):
 *   raw on|off        stream every CSI capture as a CSV line (for csi_monitor.py)
 *   stats             detailed report: last window and since reset
 *   reset             clear the since-reset totals
 *   period <s>        seconds per summary line (default 1)
 *   channel <n|auto>  fix the channel, or search for the AP automatically
 *   info              settings
 *
 * LEDs: DEBUG1 (GPIO8) 1 Hz = no CSI, fast flicker = CSI arriving.
 *       DEBUG2 (GPIO9) off = last window PASS, on = WARN, blinking = FAIL.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "esp_console.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "sdkconfig.h"
#include "csi_test_protocol.h"
#include "csi_stats.h"

#define PIN_LED1    8   /* DEBUG1 */
#define PIN_LED2    9   /* DEBUG2 */

#define CSI_QUEUE_LEN   24
#define FRAME_QUEUE_LEN 64
#define SEARCH_AFTER_MS 3000    /* no AP for this long -> start searching */
#define DWELL_MS        400     /* per channel while searching */

static const uint8_t SENDER_MAC[6] = CSIT_SENDER_MAC_INIT;

static QueueHandle_t s_csi_q;
static QueueHandle_t s_frame_q;
static volatile uint32_t s_csi_q_drops;

/* Packet-number recovery when the CSI callback doesn't carry the payload:
 * the AP's sending interface numbers its frames 0..4095 one per packet. */
static volatile bool     s_anchor_ok;
static volatile uint32_t s_anchor_seq;
static volatile uint16_t s_anchor_rx;

static volatile bool s_raw;
static volatile int  s_period_s = 1;
static volatile int  s_channel = CONFIG_CSIT_CHANNEL;
static volatile bool s_auto_channel = CONFIG_CSIT_AUTO_CHANNEL;
static volatile uint32_t s_ap_rate_hz;
static volatile int64_t s_last_heard_us;
static volatile bool s_reset_req;

static volatile csi_verdict_t s_led_verdict = CSI_FAIL;
static volatile int64_t s_last_csi_us;

static char s_name[8];
static uint8_t s_mac[6];

/* ------------------------------------------------------------------------ */
/* Wi-Fi callbacks (run in the Wi-Fi task: keep them short)                  */

static bool find_packet(const uint8_t *p, size_t n, csit_packet_t *out)
{
    if (!p || n < sizeof(csit_packet_t)) {
        return false;
    }
    const uint32_t magic = CSIT_MAGIC;
    for (size_t i = 0; i + sizeof(csit_packet_t) <= n; i++) {
        if (p[i] == (uint8_t)magic && memcmp(p + i, &magic, 4) == 0 &&
            p[i + 4] == CSIT_VERSION) {
            memcpy(out, p + i, sizeof(*out));
            return true;
        }
    }
    return false;
}

static void promisc_cb(void *buf, wifi_promiscuous_pkt_type_t type)
{
    if (type != WIFI_PKT_MGMT) {
        return;     /* ESP-NOW frames are management (action) frames */
    }
    const wifi_promiscuous_pkt_t *pkt = buf;
    int len = pkt->rx_ctrl.sig_len - 4;      /* drop FCS */
    if (len < 24 + (int)sizeof(csit_packet_t)) {
        return;
    }
    if (memcmp(pkt->payload + 10, SENDER_MAC, 6) != 0) {   /* addr2 = transmitter */
        return;
    }
    csit_packet_t p;
    if (!find_packet(pkt->payload + 24, len - 24, &p)) {
        return;
    }
    /* 802.11 sequence number: bytes 22-23, upper 12 bits */
    uint16_t sc = pkt->payload[22] | (pkt->payload[23] << 8);
    s_anchor_seq = p.seq;
    s_anchor_rx = sc >> 4;
    s_anchor_ok = true;
    s_ap_rate_hz = p.rate_hz;
    s_last_heard_us = esp_timer_get_time();
    uint32_t seq = p.seq;
    xQueueSend(s_frame_q, &seq, 0);
}

static void csi_cb(void *ctx, wifi_csi_info_t *info)
{
    (void)ctx;
    if (!info || !info->buf || memcmp(info->mac, SENDER_MAC, 6) != 0) {
        return;
    }
    static csi_rec_t r;     /* only ever used from the Wi-Fi task */
    const wifi_pkt_rx_ctrl_t *c = &info->rx_ctrl;

    csit_packet_t p;
    if (find_packet(info->payload, info->payload_len, &p)) {
        r.seq = p.seq;
        r.seq_src = 'p';
    } else if (s_anchor_ok) {
        r.seq = s_anchor_seq + (uint16_t)((info->rx_seq - s_anchor_rx) & 0x0FFF);
        r.seq_src = 's';
    } else {
        return;     /* can't number it yet */
    }
    r.rssi = c->rssi;
    r.noise_floor = c->noise_floor;
    r.sig_mode = c->sig_mode;
    r.mcs = c->mcs;
    r.cwb = c->cwb;
    r.stbc = c->stbc;
    r.channel = c->channel;
    r.timestamp = c->timestamp;
    r.first_word_invalid = info->first_word_invalid;
    r.len = info->len > CSI_MAX_LEN ? CSI_MAX_LEN : info->len;
    memcpy(r.buf, info->buf, r.len);

    s_last_heard_us = esp_timer_get_time();
    if (xQueueSend(s_csi_q, &r, 0) != pdTRUE) {
        s_csi_q_drops++;
    }
}

/* ------------------------------------------------------------------------ */
/* reporting                                                                 */

static void print_line(const csi_window_t *w)
{
    csi_summary_t s;
    csi_window_summarize(w, &s);
    s_led_verdict = s.verdict;

    printf("%s[%s ch%d %" PRIu32 "/s] rx %5.1f%% (%" PRIu32 "/%" PRIu32 ")  ",
           s_raw ? "# " : "", s_name, s_channel, s_ap_rate_hz,
           s.rx_pct, s.received, s.expected);
    if (w->csi == 0) {
        printf("no CSI  %s: %s\n", csi_verdict_str(s.verdict), s.reason);
        return;
    }
    printf("RSSI %4.0f dBm  NF %4.0f  fmt %3.0f%%  null %5.1f dB  LLTF~HT %5.1f dB  "
           "ampCV %4.1f%%  sat %.1f%%  ",
           s.rssi_avg, s.nf_avg, s.fmt_pct, s.null_db_ht, s.agree_db,
           s.amp_cv_pct, s.sat_pct);
    if (s.verdict == CSI_PASS) {
        printf("PASS\n");
    } else {
        printf("%s: %s\n", csi_verdict_str(s.verdict), s.reason);
    }
}

static void print_detail(const char *title, const csi_window_t *w)
{
    csi_summary_t s;
    csi_window_summarize(w, &s);
    printf("\n--- %s ---\n", title);
    printf("  Packets sent by AP ......... %" PRIu32 "\n", s.expected);
    printf("  Packets with CSI ........... %" PRIu32 "  (%.2f%%)\n", s.received, s.rx_pct);
    printf("  Test frames heard .......... %" PRIu32 "\n", w->frames);
    if (s.csi_per_frame_pct >= 0) {
        printf("  CSI per frame heard ........ %.1f%%\n", s.csi_per_frame_pct);
    }
    printf("  Repeated/out-of-order ...... %" PRIu32 "\n", w->csi_repeat);
    printf("  Packet id from payload ..... %.1f%% (rest from 802.11 seq)\n", s.payload_id_pct);
    printf("  RSSI avg / min / max ....... %.1f / %d / %d dBm\n", s.rssi_avg, s.rssi_min, s.rssi_max);
    printf("  Noise floor avg ............ %.1f dBm\n", s.nf_avg);
    printf("  HT20 format ................ %.1f%%\n", s.fmt_pct);
    printf("  first_word_invalid ......... %" PRIu32 "\n", w->fwi);
    printf("  Null/used power LLTF, HT ... %.1f dB, %.1f dB  (lower = cleaner)\n",
           s.null_db_lltf, s.null_db_ht);
    printf("  LLTF vs HT-LTF agreement ... %.1f dB  (lower = closer)\n", s.agree_db);
    printf("  Amplitude variation (CV) ... %.1f%%  (small if nothing moves)\n", s.amp_cv_pct);
    printf("  Clipped CSI values ......... %.2f%%\n", s.sat_pct);
    printf("  Captures dropped ........... %" PRIu32 "\n", w->queue_drops);
    printf("  Verdict .................... %s%s%s\n", csi_verdict_str(s.verdict),
           s.reason[0] ? " - " : "", s.reason);
}

static void print_raw(const csi_rec_t *r)
{
    static char line[16 + 64 + CSI_MAX_LEN * 5];
    int n = snprintf(line, sizeof(line),
                     "CSI,%s,%" PRIu32 ",%c,%d,%d,%u,%u,%u,%u,%u,%" PRIu32 ",%u,%u,",
                     s_name, r->seq, r->seq_src, r->rssi, r->noise_floor, r->sig_mode,
                     r->mcs, r->cwb, r->stbc, r->channel, r->timestamp, r->len,
                     r->first_word_invalid);
    for (int i = 0; i < r->len && n < (int)sizeof(line) - 6; i++) {
        n += snprintf(line + n, sizeof(line) - n, i ? " %d" : "%d", r->buf[i]);
    }
    line[n++] = '\n';
    fwrite(line, 1, n, stdout);
}

/* ------------------------------------------------------------------------ */
/* processing task                                                           */

static csi_window_t s_win, s_last_win, s_total;

static void process_task(void *arg)
{
    (void)arg;
    static csi_rec_t r;
    csi_window_start(&s_win, NULL);
    csi_window_start(&s_last_win, NULL);
    csi_window_start(&s_total, NULL);
    int64_t next_print = esp_timer_get_time() + 1000000;
    int64_t next_hop = 0;
    uint32_t drops_seen = 0;

    for (;;) {
        if (xQueueReceive(s_csi_q, &r, pdMS_TO_TICKS(20)) == pdTRUE) {
            csi_window_add(&s_win, &r);
            csi_window_add(&s_total, &r);
            s_last_csi_us = esp_timer_get_time();
            if (s_raw) {
                print_raw(&r);
            }
        }
        uint32_t seq;
        while (xQueueReceive(s_frame_q, &seq, 0) == pdTRUE) {
            csi_window_add_frame(&s_win);
            csi_window_add_frame(&s_total);
        }

        if (s_reset_req) {
            s_reset_req = false;
            csi_window_start(&s_total, &s_win);
        }

        int64_t now = esp_timer_get_time();

        /* channel search */
        if (s_auto_channel && now - s_last_heard_us > SEARCH_AFTER_MS * 1000LL && now > next_hop) {
            int ch = s_channel % 13 + 1;
            if (esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE) == ESP_OK) {
                s_channel = ch;
            }
            next_hop = now + DWELL_MS * 1000LL;
            if (ch == 1) {
                printf("%sSearching channels 1-13 for the test AP...\n", s_raw ? "# " : "");
            }
        }

        if (now >= next_print) {
            uint32_t d = s_csi_q_drops;
            s_win.queue_drops = d - drops_seen;
            s_total.queue_drops += d - drops_seen;
            drops_seen = d;
            print_line(&s_win);
            s_last_win = s_win;
            csi_window_start(&s_win, &s_last_win);
            next_print = now + (int64_t)s_period_s * 1000000;
        }
    }
}

/* ------------------------------------------------------------------------ */
/* LEDs                                                                      */

static void led_task(void *arg)
{
    (void)arg;
    for (uint32_t t = 0;; t++) {
        bool flowing = esp_timer_get_time() - s_last_csi_us < 1000000;
        gpio_set_level(PIN_LED1, flowing ? (t & 1) : ((t / 25) & 1));
        bool d2 = s_led_verdict == CSI_WARN ? true
                : s_led_verdict == CSI_FAIL ? ((t / 5) & 1) : false;
        gpio_set_level(PIN_LED2, d2);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ------------------------------------------------------------------------ */
/* console                                                                   */

static int cmd_raw(int argc, char **argv)
{
    if (argc > 1) {
        s_raw = (strcmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0);
    } else {
        s_raw = !s_raw;
    }
    printf("# raw CSI stream %s\n", s_raw ? "ON" : "OFF");
    if (s_raw) {
        printf("# CSI,node,seq,id_src,rssi,noise_floor,sig_mode,mcs,cwb,stbc,channel,"
               "timestamp_us,len,first_word_invalid,v0 v1 ... (imag,real per sub-carrier)\n");
    }
    return 0;
}

static int cmd_stats(int argc, char **argv)
{
    (void)argc; (void)argv;
    print_detail("Last window", &s_last_win);
    print_detail("Since boot / reset", &s_total);
    return 0;
}

static int cmd_reset(int argc, char **argv)
{
    (void)argc; (void)argv;
    s_reset_req = true;
    printf("totals cleared\n");
    return 0;
}

static int cmd_period(int argc, char **argv)
{
    int p = argc > 1 ? atoi(argv[1]) : 0;
    if (p < 1 || p > 3600) {
        printf("usage: period <1-3600 seconds>\n");
        return 1;
    }
    s_period_s = p;
    return 0;
}

static int cmd_channel(int argc, char **argv)
{
    if (argc < 2) {
        printf("channel %d (%s)\n", s_channel, s_auto_channel ? "auto search" : "fixed");
        return 0;
    }
    if (strcmp(argv[1], "auto") == 0) {
        s_auto_channel = true;
        printf("automatic channel search on\n");
        return 0;
    }
    int ch = atoi(argv[1]);
    if (ch < 1 || ch > 13) {
        printf("usage: channel <1-13|auto>\n");
        return 1;
    }
    s_auto_channel = false;
    ESP_ERROR_CHECK(esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE));
    s_channel = ch;
    printf("fixed on channel %d\n", ch);
    return 0;
}

static int cmd_info(int argc, char **argv)
{
    (void)argc; (void)argv;
    printf("Multi_Ant transceiver CSI test v%u, node %s, MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
           CSIT_FW_VERSION, s_name, s_mac[0], s_mac[1], s_mac[2], s_mac[3], s_mac[4], s_mac[5]);
    printf("Listening for AP %02x:%02x:%02x:%02x:%02x:%02x on channel %d (%s), HT20, "
           "summary every %d s, raw %s\n",
           SENDER_MAC[0], SENDER_MAC[1], SENDER_MAC[2], SENDER_MAC[3], SENDER_MAC[4], SENDER_MAC[5],
           s_channel, s_auto_channel ? "auto" : "fixed", s_period_s, s_raw ? "on" : "off");
    return 0;
}

static void console_start(void)
{
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t rc = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    rc.prompt = "";      /* output streams continuously; a prompt would just clutter it */
    rc.max_cmdline_length = 64;
    esp_console_dev_usb_serial_jtag_config_t hw = ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&hw, &rc, &repl));

    const esp_console_cmd_t cmds[] = {
        { .command = "raw",     .help = "Stream every CSI capture as CSV", .hint = "[on|off]", .func = cmd_raw },
        { .command = "stats",   .help = "Detailed report (last window and since reset)", .func = cmd_stats },
        { .command = "reset",   .help = "Clear the since-reset totals", .func = cmd_reset },
        { .command = "period",  .help = "Seconds per summary line", .hint = "<s>", .func = cmd_period },
        { .command = "channel", .help = "Fix the channel or search automatically", .hint = "<1-13|auto>",
          .func = cmd_channel },
        { .command = "info",    .help = "Show settings", .func = cmd_info },
    };
    for (size_t i = 0; i < sizeof(cmds) / sizeof(cmds[0]); i++) {
        ESP_ERROR_CHECK(esp_console_cmd_register(&cmds[i]));
    }
    ESP_ERROR_CHECK(esp_console_register_help_command());
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}

/* ------------------------------------------------------------------------ */

static void wifi_init(void)
{
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_channel(s_channel, WIFI_SECOND_CHAN_NONE));

    /* Sniffer mode: receive the AP's broadcasts without associating. */
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_rx_cb(promisc_cb));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));

    wifi_csi_config_t csi = {
        .lltf_en = true,
        .htltf_en = true,
        .stbc_htltf2_en = false,
        .ltf_merge_en = false,      /* keep LLTF and HT-LTF separate: they're compared */
        .channel_filter_en = false, /* keep sub-carriers independent: nulls must stay null */
        .manu_scale = false,
        .shift = 0,
    };
    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&csi));
    ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(csi_cb, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_csi(true));
}

void app_main(void)
{
    gpio_config_t led = {
        .pin_bit_mask = (1ULL << PIN_LED1) | (1ULL << PIN_LED2),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&led));

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(esp_read_mac(s_mac, ESP_MAC_WIFI_STA));
    if (CONFIG_XCVR_NODE_ID) {
        snprintf(s_name, sizeof(s_name), "T%d", CONFIG_XCVR_NODE_ID);
    } else {
        snprintf(s_name, sizeof(s_name), "%02x%02x", s_mac[4], s_mac[5]);
    }

    s_csi_q = xQueueCreate(CSI_QUEUE_LEN, sizeof(csi_rec_t));
    s_frame_q = xQueueCreate(FRAME_QUEUE_LEN, sizeof(uint32_t));
    s_last_heard_us = esp_timer_get_time();

    wifi_init();
    console_start();

    printf("\n=== Multi_Ant transceiver CSI test v%u (node %s) ===\n", CSIT_FW_VERSION, s_name);
    cmd_info(0, NULL);
    printf("One summary line per second. Type `help` for commands, `stats` for detail.\n\n");

    xTaskCreatePinnedToCore(process_task, "csi_proc", 8192, NULL, 5, NULL, 1);
    xTaskCreate(led_task, "led", 2048, NULL, 2, NULL);
}
