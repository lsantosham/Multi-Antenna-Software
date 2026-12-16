/*
 * Multi_Ant V1.1 - transceiver firmware for angle of arrival (AoA v1).
 *
 * "CSI over SPI" v3 (capture + per-second checks + SPI slave), plus the
 * transceiver's part of two-pass self-calibration:
 *   - On the master's CSIL_CMD_CAL_TX it sends a burst of calibration frames
 *     (broadcast data frames at HT MCS0, low power) and reports when done.
 *   - It captures CSI from the other transceivers' calibration frames and
 *     hands them to the master like any record, flagged CSIL_REC_CAL.
 *   - Automatic channel search is off by default: every channel change
 *     re-locks the PLL and invalidates the calibration.
 *
 * Written with AI assistance (Claude). Review before relying on it.
 *
 * Pins: SPI slave CS=GPIO10 MOSI=GPIO11 SCLK=GPIO12 MISO=GPIO13 (as in
 * SPI Testing). LEDs DEBUG1=GPIO8, DEBUG2=GPIO9.
 *
 * Its own USB port still works for debugging: one summary line per second,
 * plus `stats`, `link`, `channel <n|auto>`, `scale <auto|0-15>`, `info`,
 * and `caltx <frames> <session>` to send a calibration burst by hand.
 *
 * CSI scaling (v3): by default the chip scales each packet's CSI by its own
 * power of two, so |H| can jump 2x between packets. A fixed scale
 * (manu_scale + shift) can be chosen in menuconfig, with `scale` here, or
 * from the master (`scale` on its console), which sends it in each poll.
 *
 * LEDs: DEBUG1 fast flicker = CSI arriving, 1 Hz = none.
 *       DEBUG2 off = master polling and checks PASS, on = WARN,
 *       blinking = FAIL or master not polling.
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
#include "driver/spi_slave.h"
#include "esp_heap_caps.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_console.h"
#include "nvs_flash.h"
#include "sdkconfig.h"
#include "csi_test_protocol.h"
#include "csi_stats.h"
#include "csil_link.h"

#define PIN_CS      10
#define PIN_MOSI    11
#define PIN_SCLK    12
#define PIN_MISO    13
#define PIN_LED1    8
#define PIN_LED2    9
#define SLAVE_HOST  SPI2_HOST

#define CSI_QUEUE_LEN   24
#define SEARCH_AFTER_MS 3000
#define DWELL_MS        400

static const uint8_t SENDER_MAC[6] = CSIT_SENDER_MAC_INIT;

#define CAL_GAP_MS      CONFIG_XCVR_CAL_GAP_MS
#define CAL_SETTLE_MS   20      /* after the last frame, before reporting done */

static QueueHandle_t s_csi_q;
static volatile uint32_t s_csi_q_drops;
static volatile uint32_t s_frames_heard;

static volatile bool     s_anchor_ok;
static volatile uint32_t s_anchor_seq;
static volatile uint16_t s_anchor_rx;

static volatile int  s_channel = CONFIG_CSIT_CHANNEL;
#ifdef CONFIG_CSIT_AUTO_CHANNEL
static volatile bool s_auto_channel = true;
#else
static volatile bool s_auto_channel = false;    /* default: a search re-locks the PLL */
#endif
static volatile bool s_cal_busy;        /* sending a calibration burst */
static volatile uint32_t s_cal_heard;   /* calibration frames from the others, with CSI */
static volatile uint32_t s_cal_sent, s_cal_failed;
static volatile uint32_t s_ap_rate_hz;
static volatile int64_t s_last_heard_us;
static volatile int64_t s_last_csi_us;
static volatile int64_t s_last_poll_us;
static volatile csi_verdict_t s_verdict = CSI_FAIL;
static volatile uint8_t s_scale;        /* CSIL_SCALE_* in effect */

static char s_name[8];
static uint8_t s_mac[6];

static csil_slave_t s_link;             /* ~25 kB, static */
static csi_window_t s_win, s_last_win;
static csi_summary_t s_last_sum;

/* ------------------------------------------------------------------------ */
/* Wi-Fi callbacks - same as CSI Testing                                     */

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
    if (type != WIFI_PKT_MGMT) {
        return;
    }
    const wifi_promiscuous_pkt_t *pkt = buf;
    int len = pkt->rx_ctrl.sig_len - 4;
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
    s_frames_heard++;
}

/* A calibration frame from another transceiver? Its payload carries
 * csil_cal_frame_t somewhere; find it by its magic. */
static bool find_cal(const uint8_t *p, size_t n, csil_cal_frame_t *out)
{
    if (!p || n < sizeof(csil_cal_frame_t)) {
        return false;
    }
    const uint32_t magic = CSIL_MAGIC_CAL;
    for (size_t i = 0; i + sizeof(csil_cal_frame_t) <= n; i++) {
        if (p[i] == (uint8_t)magic && memcmp(p + i, &magic, 4) == 0 && p[i + 4] == 1) {
            memcpy(out, p + i, sizeof(*out));
            return true;
        }
    }
    return false;
}

static void csi_cb(void *ctx, wifi_csi_info_t *info)
{
    (void)ctx;
    if (!info || !info->buf) {
        return;
    }
    static csi_rec_t r;
    const wifi_pkt_rx_ctrl_t *c = &info->rx_ctrl;
    csit_packet_t p;
    csil_cal_frame_t cf;
    if (memcmp(info->mac, SENDER_MAC, 6) != 0) {
        /* not the test AP: only another transceiver's calibration frame is kept */
        if (memcmp(info->mac, s_mac, 6) == 0 || !find_cal(info->payload, info->payload_len, &cf)) {
            return;
        }
        r.seq = ((uint32_t)cf.session << 16) | cf.frame_idx;
        r.seq_src = 'c';
        s_cal_heard++;
    } else if (find_packet(info->payload, info->payload_len, &p)) {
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
    if (r.seq_src != 'c') {
        s_last_heard_us = esp_timer_get_time();
    }
    if (xQueueSend(s_csi_q, &r, 0) != pdTRUE) {
        s_csi_q_drops++;
    }
}

/* ------------------------------------------------------------------------ */
/* checks -> status block for the master                                     */

static int16_t db_x10(float v)
{
    return isnan(v) ? INT16_MIN : (int16_t)lroundf(v * 10.0f);
}

static void publish_status(const csi_summary_t *s, uint32_t window_id)
{
    csil_status_t st;
    memset(&st, 0, sizeof(st));
    memcpy(st.mac, s_mac, 6);
    st.node_id = CONFIG_XCVR_NODE_ID;
    st.fw_version = CSIL_FW_VERSION;
    st.channel = (uint8_t)s_channel;
    st.verdict = (uint8_t)s->verdict;
    st.ap_rate_hz = (uint16_t)s_ap_rate_hz;
    st.window_id = window_id;
    st.expected = s->expected;
    st.received = s->received;
    st.rssi_x10 = (int16_t)lroundf(s->rssi_avg * 10.0f);
    st.nf_x10 = (int16_t)lroundf(s->nf_avg * 10.0f);
    st.null_db_x10 = db_x10(s->null_db_ht);
    st.agree_db_x10 = db_x10(s->agree_db);
    st.amp_cv_x10 = (uint16_t)lroundf(s->amp_cv_pct * 10.0f);
    st.sat_x100 = (uint16_t)lroundf(s->sat_pct * 100.0f);
    st.fmt_pct = (uint8_t)lroundf(s->fmt_pct);
    st.csi_scale = s_scale;
    st.q_drops = s_csi_q_drops;
    st.uptime_ms = (uint32_t)(esp_timer_get_time() / 1000);
    strncpy(st.reason, s->reason, sizeof(st.reason) - 1);
    csil_slave_set_status(&s_link, &st);   /* link counters are added when the reply is built */
}

/* ------------------------------------------------------------------------ */
/* CSI scaling                                                               */

static void scale_str(uint8_t sc, char *out, size_t n)
{
    if (sc & CSIL_SCALE_MANUAL) {
        snprintf(out, n, "fixed shift %u", sc & CSIL_SCALE_SHIFT_MASK);
    } else {
        snprintf(out, n, "auto");
    }
}

static esp_err_t set_csi_config(uint8_t sc)
{
    wifi_csi_config_t csi = {
        .lltf_en = true,
        .htltf_en = true,
        .stbc_htltf2_en = false,
        .ltf_merge_en = false,      /* keep LLTF and HT-LTF separate: they're compared */
        .channel_filter_en = false, /* keep sub-carriers independent: nulls must stay null */
        .manu_scale = (sc & CSIL_SCALE_MANUAL) != 0,
        .shift = (sc & CSIL_SCALE_MANUAL) ? (sc & CSIL_SCALE_SHIFT_MASK) : 0,
    };
    return esp_wifi_set_csi_config(&csi);
}

/* Change the scaling while capturing. Called from the processing task only. */
static void apply_scale(uint8_t sc)
{
    if (sc != CSIL_SCALE_AUTO && !(sc & CSIL_SCALE_MANUAL)) {
        return;                                 /* KEEP or unknown value */
    }
    esp_wifi_set_csi(false);
    esp_err_t e = set_csi_config(sc);
    esp_wifi_set_csi(true);
    char a[24], b[24];
    scale_str(s_scale, a, sizeof(a));
    scale_str(sc, b, sizeof(b));
    if (e == ESP_OK) {
        s_scale = sc;
        printf("[%s] CSI scaling: %s -> %s\n", s_name, a, b);
    } else {
        printf("[%s] CSI scaling %s refused: %s\n", s_name, b, esp_err_to_name(e));
    }
}

static volatile uint8_t s_console_scale = CSIL_SCALE_KEEP;   /* set by `scale`, applied by process_task */

/* ------------------------------------------------------------------------ */
/* tasks                                                                     */

static void process_task(void *arg)
{
    (void)arg;
    static csi_rec_t r;
    static csil_record_t lr;
    csi_window_start(&s_win, NULL);
    csi_window_start(&s_last_win, NULL);
    int64_t next_print = esp_timer_get_time() + 1000000;
    int64_t next_hop = 0;
    uint32_t drops_seen = 0, frames_seen = 0, window_id = 0;
    uint8_t last_req = CSIL_SCALE_KEEP;

    for (;;) {
        /* Scaling requests: from the master (in its polls; it repeats the
         * request every poll, so act only when it changes) or the console. */
        uint8_t req = s_link.req_scale;
        if (req != last_req) {
            last_req = req;
            if (req != CSIL_SCALE_KEEP && req != s_scale) {
                apply_scale(req);
            }
        }
        uint8_t creq = s_console_scale;
        if (creq != CSIL_SCALE_KEEP) {
            s_console_scale = CSIL_SCALE_KEEP;
            apply_scale(creq);
        }

        if (xQueueReceive(s_csi_q, &r, pdMS_TO_TICKS(20)) == pdTRUE) {
            bool cal = r.seq_src == 'c';
            if (!cal) {
                csi_window_add(&s_win, &r);     /* calibration captures don't count as AP packets */
            }
            s_last_csi_us = esp_timer_get_time();

            lr.h.ap_seq = r.seq;
            lr.h.timestamp = r.timestamp;
            lr.h.rssi = r.rssi;
            lr.h.noise_floor = r.noise_floor;
            lr.h.sig_mode = r.sig_mode;
            lr.h.mcs = r.mcs;
            lr.h.cwb = r.cwb;
            lr.h.stbc = r.stbc;
            lr.h.channel = r.channel;
            uint8_t sc = s_scale;
            lr.h.flags = (r.first_word_invalid ? CSIL_REC_FWI : 0) |
                         (r.seq_src != 's' ? CSIL_REC_SEQ_PAYLOAD : 0) |
                         (cal ? CSIL_REC_CAL : 0) |
                         ((sc & CSIL_SCALE_MANUAL)
                          ? (CSIL_REC_MANUAL | CSIL_REC_SHIFT_BITS(sc & CSIL_SCALE_SHIFT_MASK)) : 0);
            lr.h.len = r.len;
            memcpy(lr.csi, r.buf, r.len);
            csil_slave_push(&s_link, &lr);
        }

        int64_t now = esp_timer_get_time();
        if (s_auto_channel && !s_cal_busy && now - s_last_heard_us > SEARCH_AFTER_MS * 1000LL && now > next_hop) {
            int ch = s_channel % 13 + 1;
            if (esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE) == ESP_OK) {
                s_channel = ch;
            }
            next_hop = now + DWELL_MS * 1000LL;
        }

        if (now >= next_print) {
            uint32_t f = s_frames_heard;
            for (; frames_seen != f; frames_seen++) {
                csi_window_add_frame(&s_win);
            }
            uint32_t d = s_csi_q_drops;
            s_win.queue_drops = d - drops_seen;
            drops_seen = d;

            csi_window_summarize(&s_win, &s_last_sum);
            s_verdict = s_last_sum.verdict;
            publish_status(&s_last_sum, ++window_id);

            bool polled = now - s_last_poll_us < 1000000;
            char scs[24];
            scale_str(s_scale, scs, sizeof(scs));
            printf("[%s ch%d] rx %5.1f%%  RSSI %4.0f  null %5.1f dB  LLTF~HT %5.1f dB  sat %.1f%%  scale %s  %s%s%s | "
                   "master %s, polls ok %" PRIu32 " bad %" PRIu32 ", resends %" PRIu32 ", buffer %" PRIu32 "/%d, drops %" PRIu32
                   " | cal heard %" PRIu32 " sent %" PRIu32 "\n",
                   s_name, s_channel, s_last_sum.rx_pct, s_last_sum.rssi_avg,
                   s_last_sum.null_db_ht, s_last_sum.agree_db, s_last_sum.sat_pct, scs,
                   csi_verdict_str(s_last_sum.verdict),
                   s_last_sum.reason[0] ? ": " : "", s_last_sum.reason,
                   polled ? "polling" : "NOT polling", s_link.polls_ok, s_link.polls_bad,
                   s_link.resends, s_link.head - s_link.acked, CSIL_RING, s_link.ring_drops,
                   s_cal_heard, s_cal_sent);

            s_last_win = s_win;
            csi_window_start(&s_win, &s_last_win);
            next_print = now + 1000000;
        }
    }
}

/* ------------------------------------------------------------------------ */
/* calibration bursts                                                        */

/* Send `frames` calibration frames for `session`. Returns CSIL_RES_*. */
static uint8_t send_cal_burst(uint8_t frames, uint8_t session)
{
    if (frames == 0) {
        return CSIL_RES_FAILED;
    }
    /* Non-QoS broadcast data frame from our own MAC (as in PLL Relock Test),
     * sent at HT MCS0 (set in wifi_init) so receivers get an HT-LTF. */
    uint8_t f[24 + sizeof(csil_cal_frame_t)];
    memset(f, 0, sizeof(f));
    f[0] = 0x08;                            /* type data, subtype 0 */
    memset(f + 4, 0xff, 6);                 /* addr1: broadcast */
    memcpy(f + 10, s_mac, 6);               /* addr2: transmitter */
    memcpy(f + 16, s_mac, 6);               /* addr3: BSSID (none; own MAC) */
    csil_cal_frame_t cf = {
        .magic = CSIL_MAGIC_CAL,
        .version = 1,
        .session = session,
        .frames = frames,
    };
    s_cal_busy = true;
    int sent = 0, failed = 0;
    for (uint16_t i = 0; i < frames; i++) {
        cf.frame_idx = i;
        memcpy(f + 24, &cf, sizeof(cf));
        if (esp_wifi_80211_tx(WIFI_IF_STA, f, sizeof(f), true) == ESP_OK) {
            sent++;
        } else {
            failed++;
        }
        vTaskDelay(pdMS_TO_TICKS(CAL_GAP_MS));
    }
    vTaskDelay(pdMS_TO_TICKS(CAL_SETTLE_MS));
    s_cal_busy = false;
    s_cal_sent += sent;
    s_cal_failed += failed;
    printf("[%s] calibration burst, session %u: %d sent, %d refused\n", s_name, session, sent, failed);
    return sent == 0 ? CSIL_RES_FAILED : (failed ? CSIL_RES_PARTIAL : CSIL_RES_OK);
}

/* Runs commands from the master (CSIL_CMD_*), each id once. */
static void cmd_task(void *arg)
{
    (void)arg;
    uint8_t last_id = 0;
    for (;;) {
        uint8_t cmd;
        uint16_t a;
        uint8_t id = csil_slave_get_cmd(&s_link, &cmd, &a);
        if (id != 0 && id != last_id) {
            last_id = id;
            uint8_t res = CSIL_RES_FAILED;
            if (cmd == CSIL_CMD_CAL_TX) {
                res = send_cal_burst(CSIL_CAL_FRAMES(a), CSIL_CAL_SESSION(a));
            }
            csil_slave_cmd_done(&s_link, id, res);
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

static void spi_task(void *arg)
{
    (void)arg;
    uint8_t *rx = heap_caps_aligned_calloc(4, 1, CONFIG_CSIL_FRAME_LEN, MALLOC_CAP_DMA);
    uint8_t *tx = heap_caps_aligned_calloc(4, 1, CONFIG_CSIL_FRAME_LEN, MALLOC_CAP_DMA);
    if (!rx || !tx) {
        printf("DMA buffer allocation failed\n");
        abort();
    }

    spi_bus_config_t bus = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = CONFIG_CSIL_FRAME_LEN,
    };
    spi_slave_interface_config_t slv = {
        .spics_io_num = PIN_CS,
        .queue_size = 1,
        .mode = CONFIG_CSIL_SPI_MODE,
    };
    ESP_ERROR_CHECK(spi_slave_initialize(SLAVE_HOST, &bus, &slv, SPI_DMA_CH_AUTO));
    const int pins[] = { PIN_CS, PIN_SCLK, PIN_MOSI, PIN_MISO };
    for (size_t i = 0; i < 4; i++) {
        gpio_set_pull_mode(pins[i], GPIO_FLOATING);
    }

    csil_slave_build_reply(&s_link, tx, CONFIG_CSIL_FRAME_LEN);
    spi_slave_transaction_t t;
    for (;;) {
        memset(&t, 0, sizeof(t));
        t.length = CONFIG_CSIL_FRAME_LEN * 8;
        t.tx_buffer = tx;
        t.rx_buffer = rx;
        if (spi_slave_transmit(SLAVE_HOST, &t, portMAX_DELAY) != ESP_OK) {
            vTaskDelay(1);
            continue;
        }
        s_last_poll_us = esp_timer_get_time();
        csil_slave_on_poll(&s_link, rx, t.trans_len / 8);
        csil_slave_build_reply(&s_link, tx, CONFIG_CSIL_FRAME_LEN);
    }
}

static void led_task(void *arg)
{
    (void)arg;
    for (uint32_t t = 0;; t++) {
        int64_t now = esp_timer_get_time();
        bool flowing = now - s_last_csi_us < 1000000;
        bool polled = now - s_last_poll_us < 1000000;
        gpio_set_level(PIN_LED1, flowing ? (t & 1) : ((t / 25) & 1));
        bool d2;
        if (!polled || s_verdict == CSI_FAIL) {
            d2 = (t / 5) & 1;
        } else {
            d2 = s_verdict == CSI_WARN;
        }
        gpio_set_level(PIN_LED2, d2);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ------------------------------------------------------------------------ */
/* console (debugging on the transceiver's own USB port)                     */

static int cmd_stats(int argc, char **argv)
{
    (void)argc; (void)argv;
    const csi_summary_t *s = &s_last_sum;
    printf("Last second: %" PRIu32 "/%" PRIu32 " AP packets with CSI (%.1f%%), RSSI %.1f dBm, NF %.1f, "
           "fmt %.0f%%, null %.1f dB, LLTF~HT %.1f dB, ampCV %.1f%%, sat %.2f%% -> %s %s\n",
           s->received, s->expected, s->rx_pct, s->rssi_avg, s->nf_avg, s->fmt_pct,
           s->null_db_ht, s->agree_db, s->amp_cv_pct, s->sat_pct,
           csi_verdict_str(s->verdict), s->reason);
    return 0;
}

static int cmd_link(int argc, char **argv)
{
    (void)argc; (void)argv;
    printf("SPI link: boot id %08" PRIx32 ", polls ok %" PRIu32 " bad %" PRIu32 ", resends %" PRIu32
           ", records made %" PRIu32 " confirmed %" PRIu32 ", buffer %" PRIu32 "/%d, buffer-full drops %" PRIu32
           ", capture-queue drops %" PRIu32 "\n",
           s_link.boot_id, s_link.polls_ok, s_link.polls_bad, s_link.resends,
           s_link.head, s_link.acked, s_link.head - s_link.acked, CSIL_RING,
           s_link.ring_drops, s_csi_q_drops);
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
    return 0;
}

static int cmd_scale(int argc, char **argv)
{
    char scs[24];
    if (argc < 2) {
        scale_str(s_scale, scs, sizeof(scs));
        printf("CSI scaling: %s\n", scs);
        return 0;
    }
    if (strcmp(argv[1], "auto") == 0) {
        s_console_scale = CSIL_SCALE_AUTO;
        return 0;
    }
    char *end;
    long sh = strtol(argv[1], &end, 10);
    if (*end || sh < 0 || sh > 15) {
        printf("usage: scale <auto|0-15>\n");
        return 1;
    }
    s_console_scale = (uint8_t)(CSIL_SCALE_MANUAL | sh);
    printf("(a later `scale` command on the master overrides this)\n");
    return 0;
}

static int cmd_caltx(int argc, char **argv)
{
    int frames = argc > 1 ? atoi(argv[1]) : 20;
    int session = argc > 2 ? atoi(argv[2]) : 255;
    if (frames < 1 || frames > 255 || session < 1 || session > 255) {
        printf("usage: caltx [frames 1-255] [session 1-255]\n");
        return 1;
    }
    send_cal_burst((uint8_t)frames, (uint8_t)session);
    return 0;
}

static int cmd_info(int argc, char **argv)
{
    (void)argc; (void)argv;
    char scs[24];
    scale_str(s_scale, scs, sizeof(scs));
    int8_t pwr = 0;
    esp_wifi_get_max_tx_power(&pwr);
    printf("Multi_Ant transceiver, AoA v1 (link v%u), node %s, MAC %02x:%02x:%02x:%02x:%02x:%02x, "
           "calibration TX %.2f dBm\n",
           CSIL_FW_VERSION, s_name, s_mac[0], s_mac[1], s_mac[2], s_mac[3], s_mac[4], s_mac[5], pwr * 0.25);
    printf("Test AP channel %d (%s), SPI frame %d bytes, mode %d, buffer %d records, CSI scaling %s\n",
           s_channel, s_auto_channel ? "auto" : "fixed", CONFIG_CSIL_FRAME_LEN,
           CONFIG_CSIL_SPI_MODE, CSIL_RING, scs);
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
        { .command = "stats",   .help = "Last second's CSI checks", .func = cmd_stats },
        { .command = "link",    .help = "SPI link counters", .func = cmd_link },
        { .command = "channel", .help = "Fix the channel or search", .hint = "<1-13|auto>", .func = cmd_channel },
        { .command = "scale",   .help = "CSI scaling: auto (chip picks per packet) or a fixed shift",
          .hint = "<auto|0-15>", .func = cmd_scale },
        { .command = "caltx",   .help = "Send a calibration burst by hand", .hint = "[frames] [session]",
          .func = cmd_caltx },
        { .command = "info",    .help = "Settings", .func = cmd_info },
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
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(CONFIG_XCVR_CAL_TX_POWER_QDBM));
    ESP_ERROR_CHECK(esp_wifi_config_80211_tx_rate(WIFI_IF_STA, WIFI_PHY_RATE_MCS0_LGI));
    ESP_ERROR_CHECK(esp_wifi_set_channel(s_channel, WIFI_SECOND_CHAN_NONE));
    /* The AP's test packets are management frames; calibration frames are data. */
    wifi_promiscuous_filter_t filt = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA,
    };
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_filter(&filt));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_rx_cb(promisc_cb));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    s_scale = CONFIG_XCVR_CSI_SHIFT < 0 ? CSIL_SCALE_AUTO
                                        : (uint8_t)(CSIL_SCALE_MANUAL | CONFIG_XCVR_CSI_SHIFT);
    ESP_ERROR_CHECK(set_csi_config(s_scale));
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

    csil_slave_init(&s_link, esp_random());
    s_csi_q = xQueueCreate(CSI_QUEUE_LEN, sizeof(csi_rec_t));
    s_last_heard_us = esp_timer_get_time();

    /* SPI first, so the master gets valid (empty) replies straight away */
    xTaskCreatePinnedToCore(spi_task, "spi_slave", 4096, NULL, configMAX_PRIORITIES - 2, NULL, 1);
    wifi_init();
    console_start();
    printf("\n=== Multi_Ant transceiver: AoA v1, link v%u (node %s) ===\n", CSIL_FW_VERSION, s_name);
    cmd_info(0, NULL);

    xTaskCreatePinnedToCore(process_task, "csi_proc", 8192, NULL, 5, NULL, 1);
    xTaskCreate(led_task, "led", 2048, NULL, 2, NULL);
    xTaskCreate(cmd_task, "cmd", 4096, NULL, 4, NULL);
}
