/*
 * Multi_Ant V1.1 - transceiver firmware for the PLL relock test.
 *
 * Question it answers: when a transceiver transmits and then goes back to
 * receiving, does its PLL keep the same phase, or does it re-lock at a new
 * random phase? The two-pass AoA self-calibration only works if it keeps it.
 *
 * Based on "CSI Testing/transceiver" (same capture, same per-second checks,
 * same `raw on` CSV stream), with four test commands added:
 *
 *   burst <id> [n] [gap_ms]   transmit n raw frames (default 10, 5 ms apart)
 *   mark  <id> [n] [gap_ms]   control: identical timing, but transmits nothing
 *   hop   <id> [ch] [ms]      control: leave for channel ch for ms, then return
 *                             (a channel change is known to re-lock the PLL)
 *   heard                     how many burst frames from other transceivers
 *                             this one has received (proves the DUT really sent)
 *
 * Each of burst/mark/hop prints one event line, for tools/relock_test.py:
 *   EVT,<node>,<BURST|MARK|HOP>,<id>,<seq_before>,<seq_after>,<sent>,<failed>,<t_us>
 * seq_before / seq_after = the last test-AP packet number heard just before
 * the action started and just after it finished.
 *
 * Written with AI assistance (Claude). Review before relying on it.
 *
 * Differences from CSI Testing that matter for this test:
 *   - Automatic channel search is OFF by default (it would re-lock the PLL).
 *   - Transmit power is set low at boot (CONFIG_RELOCK_TX_POWER_QDBM) so a
 *     burst doesn't overload the neighbouring receivers 6 cm away.
 *
 * LEDs: DEBUG1 (GPIO8) 1 Hz = no CSI, fast flicker = CSI arriving.
 *       DEBUG2 (GPIO9) on while a burst/mark/hop is running.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "esp_console.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "sdkconfig.h"
#include "csi_test_protocol.h"
#include "csi_stats.h"

#define RELOCK_FW_VERSION 1u

#define PIN_LED1    8   /* DEBUG1 */
#define PIN_LED2    9   /* DEBUG2 */

#define CSI_QUEUE_LEN   24
#define FRAME_QUEUE_LEN 64
#define SEARCH_AFTER_MS 3000
#define DWELL_MS        400
#define SETTLE_MS       20      /* after the last burst frame, before reading seq_after */

static const uint8_t SENDER_MAC[6] = CSIT_SENDER_MAC_INIT;

/* Payload marker of the burst frames, so other transceivers can count them. */
static const uint8_t BURST_MARKER[8] = { 'P', 'L', 'L', 'R', 'L', 'C', 'K', '1' };

static QueueHandle_t s_csi_q;
static QueueHandle_t s_frame_q;
static volatile uint32_t s_csi_q_drops;

static volatile bool     s_anchor_ok;
static volatile uint32_t s_anchor_seq;      /* last test-AP packet number heard */
static volatile uint16_t s_anchor_rx;

static volatile bool s_raw;
static volatile int  s_channel = CONFIG_CSIT_CHANNEL;
#ifdef CONFIG_CSIT_AUTO_CHANNEL
static volatile bool s_auto_channel = true;
#else
static volatile bool s_auto_channel = false;    /* default: a search would re-lock the PLL */
#endif
static volatile uint32_t s_ap_rate_hz;
static volatile int64_t s_last_heard_us;
static volatile int64_t s_last_csi_us;
static volatile bool s_busy;                /* a burst/mark/hop is running */
static volatile uint32_t s_burst_heard;     /* burst frames received from other transceivers */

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
        if (p[i] == (uint8_t)magic && memcmp(p + i, &magic, 4) == 0 && p[i + 4] == CSIT_VERSION) {
            memcpy(out, p + i, sizeof(*out));
            return true;
        }
    }
    return false;
}

static void promisc_cb(void *buf, wifi_promiscuous_pkt_type_t type)
{
    const wifi_promiscuous_pkt_t *pkt = buf;
    int len = pkt->rx_ctrl.sig_len - 4;      /* drop FCS */

    if (type == WIFI_PKT_DATA) {
        /* Another transceiver's burst frame: 24-byte header, then the marker. */
        if (len >= 24 + (int)sizeof(BURST_MARKER) &&
            memcmp(pkt->payload + 24, BURST_MARKER, sizeof(BURST_MARKER)) == 0 &&
            memcmp(pkt->payload + 10, s_mac, 6) != 0) {
            s_burst_heard++;
        }
        return;
    }
    if (type != WIFI_PKT_MGMT) {
        return;     /* the test AP's ESP-NOW frames are management (action) frames */
    }
    if (len < 24 + (int)sizeof(csit_packet_t) || memcmp(pkt->payload + 10, SENDER_MAC, 6) != 0) {
        return;
    }
    csit_packet_t p;
    if (!find_packet(pkt->payload + 24, len - 24, &p)) {
        return;
    }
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
        return;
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
/* output                                                                    */

static void print_line(const csi_window_t *w)
{
    csi_summary_t s;
    csi_window_summarize(w, &s);
    /* "# " prefix while the raw stream is on, so the PC tool skips it */
    printf("%s[%s ch%d %" PRIu32 "/s] rx %5.1f%% (%" PRIu32 "/%" PRIu32 ")  RSSI %4.0f dBm  "
           "LLTF~HT %5.1f dB  sat %.1f%%  burst frames heard %" PRIu32 "  %s%s%s\n",
           s_raw ? "# " : "", s_name, s_channel, s_ap_rate_hz, s.rx_pct, s.received, s.expected,
           s.rssi_avg, s.agree_db, s.sat_pct, s_burst_heard, csi_verdict_str(s.verdict),
           s.reason[0] ? ": " : "", s.reason);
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
    fwrite(line, 1, n, stdout);     /* one call, so lines from other tasks don't interleave */
}

static void print_event(const char *kind, long id, uint32_t seq0, uint32_t seq1,
                        int sent, int failed, int64_t t_us)
{
    printf("EVT,%s,%s,%ld,%" PRIu32 ",%" PRIu32 ",%d,%d,%" PRId64 "\n",
           s_name, kind, id, seq0, seq1, sent, failed, t_us);
}

/* ------------------------------------------------------------------------ */
/* processing task (same as CSI Testing)                                     */

static csi_window_t s_win, s_last_win;

static void process_task(void *arg)
{
    (void)arg;
    static csi_rec_t r;
    csi_window_start(&s_win, NULL);
    csi_window_start(&s_last_win, NULL);
    int64_t next_print = esp_timer_get_time() + 1000000;
    int64_t next_hop = 0;
    uint32_t drops_seen = 0;

    for (;;) {
        if (xQueueReceive(s_csi_q, &r, pdMS_TO_TICKS(20)) == pdTRUE) {
            csi_window_add(&s_win, &r);
            s_last_csi_us = esp_timer_get_time();
            if (s_raw) {
                print_raw(&r);
            }
        }
        uint32_t seq;
        while (xQueueReceive(s_frame_q, &seq, 0) == pdTRUE) {
            csi_window_add_frame(&s_win);
        }

        int64_t now = esp_timer_get_time();
        if (s_auto_channel && !s_busy && now - s_last_heard_us > SEARCH_AFTER_MS * 1000LL && now > next_hop) {
            int ch = s_channel % 13 + 1;
            if (esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE) == ESP_OK) {
                s_channel = ch;
            }
            next_hop = now + DWELL_MS * 1000LL;
        }

        if (now >= next_print) {
            uint32_t d = s_csi_q_drops;
            s_win.queue_drops = d - drops_seen;
            drops_seen = d;
            print_line(&s_win);
            s_last_win = s_win;
            csi_window_start(&s_win, &s_last_win);
            next_print = now + 1000000;
        }
    }
}

static void led_task(void *arg)
{
    (void)arg;
    for (uint32_t t = 0;; t++) {
        bool flowing = esp_timer_get_time() - s_last_csi_us < 1000000;
        gpio_set_level(PIN_LED1, flowing ? (t & 1) : ((t / 25) & 1));
        gpio_set_level(PIN_LED2, s_busy);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ------------------------------------------------------------------------ */
/* test actions                                                              */

/* Parse "<cmd> <id> [a] [b]" with defaults and limits. Returns false on error. */
static bool parse_args(int argc, char **argv, long *id, long *a, long a_def, long a_min, long a_max,
                       long *b, long b_def, long b_min, long b_max)
{
    if (argc < 2) {
        return false;
    }
    char *end;
    *id = strtol(argv[1], &end, 10);
    if (*end) {
        return false;
    }
    *a = a_def;
    *b = b_def;
    if (argc > 2) {
        *a = strtol(argv[2], &end, 10);
        if (*end || *a < a_min || *a > a_max) {
            return false;
        }
    }
    if (argc > 3) {
        *b = strtol(argv[3], &end, 10);
        if (*end || *b < b_min || *b > b_max) {
            return false;
        }
    }
    return true;
}

/* burst and mark share this so their timing is identical; only `transmit`
 * differs. That makes `mark` a fair control for `burst`. */
static int run_burst(const char *kind, bool transmit, int argc, char **argv)
{
    long id, n, gap;
    if (!parse_args(argc, argv, &id, &n, 10, 1, 200, &gap, 5, 1, 100)) {
        printf("usage: %s <id> [frames 1-200] [gap_ms 1-100]\n", argv[0]);
        return 1;
    }
    /* Non-QoS broadcast data frame, sent from this transceiver's own MAC. */
    uint8_t f[24 + sizeof(BURST_MARKER) + 8];
    memset(f, 0, sizeof(f));
    f[0] = 0x08;                            /* type data, subtype 0 */
    memset(f + 4, 0xff, 6);                 /* addr1: broadcast */
    memcpy(f + 10, s_mac, 6);               /* addr2: transmitter */
    memcpy(f + 16, s_mac, 6);               /* addr3: BSSID (none; use own MAC) */
    memcpy(f + 24, BURST_MARKER, sizeof(BURST_MARKER));
    uint32_t idv = (uint32_t)id;
    memcpy(f + 24 + sizeof(BURST_MARKER), &idv, sizeof(idv));

    s_busy = true;
    uint32_t seq0 = s_anchor_seq;
    int64_t t0 = esp_timer_get_time();
    int sent = 0, failed = 0;
    for (long i = 0; i < n; i++) {
        if (transmit) {
            uint32_t k = (uint32_t)i;
            memcpy(f + 24 + sizeof(BURST_MARKER) + 4, &k, sizeof(k));
            if (esp_wifi_80211_tx(WIFI_IF_STA, f, sizeof(f), true) == ESP_OK) {
                sent++;
            } else {
                failed++;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(gap));
    }
    vTaskDelay(pdMS_TO_TICKS(SETTLE_MS));
    uint32_t seq1 = s_anchor_seq;
    s_busy = false;
    print_event(kind, id, seq0, seq1, sent, failed, t0);
    return 0;
}

static int cmd_burst(int argc, char **argv)
{
    return run_burst("BURST", true, argc, argv);
}

static int cmd_mark(int argc, char **argv)
{
    return run_burst("MARK", false, argc, argv);
}

static int cmd_hop(int argc, char **argv)
{
    long id, ch, ms;
    int home = s_channel;
    long def_ch = home > 6 ? home - 5 : home + 5;
    if (!parse_args(argc, argv, &id, &ch, def_ch, 1, 13, &ms, 50, 5, 1000) || ch == home) {
        printf("usage: hop <id> [other channel 1-13, not %d] [ms 5-1000]\n", home);
        return 1;
    }
    s_busy = true;
    uint32_t seq0 = s_anchor_seq;
    int64_t t0 = esp_timer_get_time();
    int failed = 0;
    if (esp_wifi_set_channel((uint8_t)ch, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
        failed++;
    }
    vTaskDelay(pdMS_TO_TICKS(ms));
    if (esp_wifi_set_channel((uint8_t)home, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
        failed++;
    }
    vTaskDelay(pdMS_TO_TICKS(SETTLE_MS));
    uint32_t seq1 = s_anchor_seq;
    s_busy = false;
    print_event("HOP", id, seq0, seq1, failed ? 0 : 1, failed, t0);
    return 0;
}

static int cmd_heard(int argc, char **argv)
{
    (void)argc; (void)argv;
    printf("EVT,%s,HEARD,0,%" PRIu32 ",%" PRIu32 ",0,0,%" PRId64 "\n",
           s_name, s_anchor_seq, s_burst_heard, esp_timer_get_time());
    return 0;
}

/* ------------------------------------------------------------------------ */
/* other console commands                                                    */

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

static int cmd_channel(int argc, char **argv)
{
    if (argc < 2) {
        printf("# channel %d (%s)\n", s_channel, s_auto_channel ? "auto search" : "fixed");
        return 0;
    }
    if (strcmp(argv[1], "auto") == 0) {
        s_auto_channel = true;
        printf("# automatic channel search ON (this re-locks the PLL: don't use during a test)\n");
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
    printf("# fixed on channel %d\n", ch);
    return 0;
}

static int cmd_restart(int argc, char **argv)
{
    (void)argc; (void)argv;
    printf("# restarting (the USB port will disconnect for a few seconds)\n");
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_restart();
    return 0;
}

static int cmd_info(int argc, char **argv)
{
    (void)argc; (void)argv;
    int8_t pwr = 0;
    esp_wifi_get_max_tx_power(&pwr);
    printf("# Multi_Ant PLL relock test v%u, node %s, MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
           RELOCK_FW_VERSION, s_name, s_mac[0], s_mac[1], s_mac[2], s_mac[3], s_mac[4], s_mac[5]);
    printf("# AP channel %d (%s), max TX power %.2f dBm, raw %s\n",
           s_channel, s_auto_channel ? "auto search" : "fixed", pwr * 0.25, s_raw ? "on" : "off");
    return 0;
}

static void console_start(void)
{
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t rc = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    rc.prompt = "";
    rc.max_cmdline_length = 64;
    esp_console_dev_usb_serial_jtag_config_t hw = ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&hw, &rc, &repl));

    const esp_console_cmd_t cmds[] = {
        { .command = "raw",     .help = "Stream every CSI capture as CSV", .hint = "[on|off]", .func = cmd_raw },
        { .command = "burst",   .help = "Transmit raw frames, then go back to receiving",
          .hint = "<id> [frames] [gap_ms]", .func = cmd_burst },
        { .command = "mark",    .help = "Control: same timing as burst, no transmission",
          .hint = "<id> [frames] [gap_ms]", .func = cmd_mark },
        { .command = "hop",     .help = "Control: briefly change channel (re-locks the PLL)",
          .hint = "<id> [channel] [ms]", .func = cmd_hop },
        { .command = "heard",   .help = "Burst frames received from other transceivers", .func = cmd_heard },
        { .command = "channel", .help = "Fix the channel or search", .hint = "<1-13|auto>", .func = cmd_channel },
        { .command = "restart", .help = "Reboot this transceiver (manual reset control)", .func = cmd_restart },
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
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(CONFIG_RELOCK_TX_POWER_QDBM));
    ESP_ERROR_CHECK(esp_wifi_set_channel(s_channel, WIFI_SECOND_CHAN_NONE));

    /* Sniffer mode: the AP's test packets (management) and other
     * transceivers' burst frames (data). */
    wifi_promiscuous_filter_t filt = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA,
    };
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_filter(&filt));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_rx_cb(promisc_cb));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));

    wifi_csi_config_t csi = {
        .lltf_en = true,
        .htltf_en = true,
        .stbc_htltf2_en = false,
        .ltf_merge_en = false,
        .channel_filter_en = false,
        .manu_scale = false,        /* scaling only changes |H|, not the phase measured here */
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

    printf("\n# === Multi_Ant PLL relock test v%u (node %s) ===\n", RELOCK_FW_VERSION, s_name);
    cmd_info(0, NULL);
    printf("# Type `help` for commands. Run tools/relock_test.py on the PC.\n\n");

    xTaskCreatePinnedToCore(process_task, "csi_proc", 8192, NULL, 5, NULL, 1);
    xTaskCreate(led_task, "led", 2048, NULL, 2, NULL);
}
