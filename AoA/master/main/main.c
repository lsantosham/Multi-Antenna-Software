/*
 * Multi_Ant V1.1 - master firmware for angle of arrival (AoA v1): collect CSI
 * from all four transceivers over the main SPI bus, stream it to a PC over
 * USB (USB6), and run the two-pass self-calibration.
 *
 * Based on "CSI over SPI" v3. Added for AoA: the calibration sequencer
 * (cal_step, below). Pass A tells Transceiver-1 to send a burst of
 * calibration frames, pass B tells Transceiver-2; the other transceivers
 * capture them and their records reach the PC flagged as calibration
 * records. Each step is reported to the PC as an 'E' frame (stream format 3).
 * It runs on its own after boot, after any transceiver restarts (its PLL has
 * re-locked), and every CONFIG_AOA_CAL_PERIOD_S seconds; `cal` runs it now.
 * The angle itself is computed on the PC for now (tools/aoa.py).
 *
 * Written with AI assistance (Claude). Review before relying on it.
 *
 * Pins (ant-master.kicad_sch, U12): bus 1 MOSI1=GPIO11 SCLK1=GPIO12
 * MISO1=GPIO13, CS1..CS4 = GPIO10, 9, 8, 7 -> Transceiver-1..4 (named T1..T4).
 * LEDs DEBUG1=GPIO1, DEBUG2=GPIO2.
 *
 * Without the PC script: one status line per transceiver per second.
 * With `stream on` (the PC scripts send it): binary frames (stream format 2,
 * see stream_frame.h) - one per CSI record, each transceiver's once-a-second
 * checks, its SPI link counters, and the master's own USB throughput. By
 * default a record carries only the HT-LTF (128 bytes): about 160 bytes on the
 * wire instead of ~580 for the old hex text line.
 * `stream text` gives the old CSX/STAT/LINK text lines (format 1) instead.
 * Commands: stream on|text|off, csi ht|full, scale [T1-T4] auto|0-15|keep,
 * cal [now|every <s>|frames <n>|status], clock <MHz>, poll <Hz>, status,
 * info, help.
 *
 * `scale` (v3) sets the transceivers' CSI scaling: it rides along in every
 * poll as a small settings block, and each transceiver reports what it uses.
 *
 * LEDs: DEBUG1 fast flicker = CSI records arriving, 1 Hz = none.
 *       DEBUG2 solid = all 4 linked and PASS, slow blink = WARN or fewer
 *       than 4, fast blink = a FAIL or none linked.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_console.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "sdkconfig.h"
#include "csil_link.h"
#include "stream_frame.h"

#define BUS1_HOST   SPI2_HOST
#define PIN_MOSI1   11
#define PIN_SCLK1   12
#define PIN_MISO1   13
#define PIN_LED1    1
#define PIN_LED2    2
#define NUM_XCVR    4
static const int CS_PINS[NUM_XCVR] = { 10, 9, 8, 7 };

#define ABSENT_AFTER    20      /* consecutive failed polls before backing off */
#define ABSENT_EVERY    50      /* then poll it once every this many rounds */
#define OUT_QUEUE_LEN   48
#define USB_TX_BUF      16384   /* ~1/4 s of the full stream; the default is 256 */
#define USB_RX_BUF      512
#define USB_WAIT_MS     10      /* give up on a frame if the PC isn't reading */

static const char *const VERDICT[] = { "PASS", "WARN", "FAIL" };

/* ------------------------------------------------------------------------ */
/* messages from the poll task to the output task                            */

typedef enum { MSG_REC, MSG_STAT, MSG_EVT } msg_type_t;

typedef struct {
    uint8_t type;
    uint8_t x;              /* transceiver 0..3 */
    union {
        struct {
            csil_rec_hdr_t h;
            uint8_t csi[CSIL_MAX_CSI];
        } rec;
        csil_status_t stat;
        sf_event_t evt;
    };
} msg_t;

static QueueHandle_t s_out_q;
static volatile uint32_t s_host_drops[NUM_XCVR];

static csil_peer_t s_peer[NUM_XCVR];
static volatile uint32_t s_fail_run[NUM_XCVR];
static uint32_t s_last_window[NUM_XCVR];

/* CSI scaling to request from each transceiver (CSIL_SCALE_*; KEEP = none) */
#if CONFIG_CSIL_CSI_SCALE_REQ == -2
#define SCALE_REQ_BOOT CSIL_SCALE_KEEP
#elif CONFIG_CSIL_CSI_SCALE_REQ == -1
#define SCALE_REQ_BOOT CSIL_SCALE_AUTO
#else
#define SCALE_REQ_BOOT (CSIL_SCALE_MANUAL | CONFIG_CSIL_CSI_SCALE_REQ)
#endif
static volatile uint8_t s_scale_req[NUM_XCVR] = { SCALE_REQ_BOOT, SCALE_REQ_BOOT, SCALE_REQ_BOOT, SCALE_REQ_BOOT };

/* "auto", "s4" (fixed shift 4), "?" (unknown / older transceiver) - the same
 * tokens csi_stream.py uses for the binary stream. */
static const char *scale_token(uint8_t sc, char *buf, size_t n)
{
    if (sc & CSIL_SCALE_MANUAL) {
        snprintf(buf, n, "s%u", sc & CSIL_SCALE_SHIFT_MASK);
    } else if (sc == CSIL_SCALE_AUTO) {
        snprintf(buf, n, "auto");
    } else {
        snprintf(buf, n, "?");
    }
    return buf;
}

typedef enum { STREAM_OFF, STREAM_BIN, STREAM_TEXT } stream_mode_t;
static volatile uint8_t s_stream = STREAM_OFF;
static volatile uint8_t s_layout = SF_LAYOUT_HT;
static volatile uint32_t s_req_hz;       /* clock change request, 0 = none */
static volatile uint32_t s_cur_hz = CONFIG_CSIL_SPI_MHZ * 1000000u;
static volatile uint32_t s_poll_hz = CONFIG_CSIL_POLL_HZ;
static volatile int64_t s_last_rec_us;

/* ------------------------------------------------------------------------ */
/* two-pass calibration (runs inside the poll task, so the peers' command    */
/* fields are only ever touched by one task)                                 */

#define CAL_PASSES       2
static const int CAL_TX[CAL_PASSES] = { 0, 1 };    /* pass A: Transceiver-1, pass B: Transceiver-2 */
#define CAL_TIMEOUT_MS   3000                       /* per pass, from command to "done" */
#define CAL_BOOT_DELAY_MS 3000                      /* all four linked this long before the first one */
#define CAL_RESET_DELAY_MS 2000                     /* after a transceiver restart */
#ifdef CONFIG_AOA_CAL_AUTO
#define CAL_AUTO 1
#else
#define CAL_AUTO 0
#endif

typedef enum { CAL_IDLE, CAL_WAIT } cal_state_t;

static volatile bool     s_cal_request;             /* `cal` typed */
static volatile uint32_t s_cal_period_s = CONFIG_AOA_CAL_PERIOD_S;
static volatile uint8_t  s_cal_frames = CONFIG_AOA_CAL_FRAMES;
static volatile uint16_t s_cal_count;               /* sequences completed */
static volatile uint16_t s_cal_failed;              /* sequences abandoned */
static volatile uint8_t  s_cal_last_result = 0xFF;  /* SF_EV_SEQ_DONE / _PASS_TIMEOUT / _PASS_SKIPPED, 0xFF = none yet */
static volatile int64_t  s_cal_last_us;

static void emit_event(uint8_t x, uint8_t kind, uint8_t pass, uint8_t session, uint8_t result,
                       uint16_t frames, uint16_t seq_no)
{
    msg_t m = { .type = MSG_EVT, .x = x };
    m.evt = (sf_event_t){
        .kind = kind, .pass = pass, .session = session, .result = result,
        .frames = frames, .seq_no = seq_no,
        .uptime_ms = (uint32_t)(esp_timer_get_time() / 1000),
    };
    xQueueSend(s_out_q, &m, pdMS_TO_TICKS(5));
}

static bool linked(int x);

/* One step of the calibration state machine; called once per poll round. */
static void cal_step(void)
{
    static cal_state_t state = CAL_IDLE;
    static int pass;
    static uint8_t session, cmd_id[NUM_XCVR];
    static uint16_t seq_no;
    static int64_t deadline, all_linked_since, due_at = -1;
    static uint32_t resyncs_seen[NUM_XCVR];
    static uint8_t why;
    int64_t now = esp_timer_get_time();

    if (state == CAL_IDLE) {
        bool all = true;
        for (int x = 0; x < NUM_XCVR; x++) {
            all &= linked(x);
        }
        if (!all) {
            all_linked_since = 0;
        } else if (!all_linked_since) {
            all_linked_since = now;
        }
        /* A transceiver that restarted has a new PLL phase: recalibrate. */
        for (int x = 0; x < NUM_XCVR; x++) {
            uint32_t r = s_peer[x].resyncs;
            if (r != resyncs_seen[x]) {
                if (resyncs_seen[x] != 0 && due_at < 0 && CAL_AUTO) {   /* not the first contact */
                    due_at = now + CAL_RESET_DELAY_MS * 1000LL;
                    why = SF_WHY_RESET;
                }
                resyncs_seen[x] = r;
            }
        }
        bool start = false;
        if (s_cal_request) {
            s_cal_request = false;
            start = true;
            why = SF_WHY_COMMAND;
        } else if (all_linked_since && s_cal_count == 0 && s_cal_failed == 0 &&
                   now - all_linked_since > CAL_BOOT_DELAY_MS * 1000LL && CAL_AUTO) {
            start = true;
            why = SF_WHY_BOOT;
        } else if (due_at >= 0 && now >= due_at && all_linked_since) {
            start = true;               /* `why` set when it was scheduled */
        } else if (s_cal_period_s && s_cal_last_us &&
                   now - s_cal_last_us > (int64_t)s_cal_period_s * 1000000LL) {
            start = true;
            why = SF_WHY_PERIODIC;
        }
        if (!start) {
            return;
        }
        due_at = -1;
        seq_no++;
        emit_event(0, SF_EV_SEQ_START, 0, 0, why, s_cal_frames, seq_no);
        pass = 0;
        /* fall through to start pass A */
    } else {
        int x = CAL_TX[pass];
        csil_peer_t *p = &s_peer[x];
        bool done = (p->cmd_done & 0xFF) == cmd_id[x];
        if (!done && now < deadline) {
            return;
        }
        p->cmd = CSIL_CMD_NONE;     /* stop repeating it */
        if (!done) {
            emit_event((uint8_t)x, SF_EV_PASS_TIMEOUT, (uint8_t)pass, session, 0, s_cal_frames, seq_no);
            s_cal_failed++;
            s_cal_last_result = SF_EV_PASS_TIMEOUT;
            s_cal_last_us = now;
            state = CAL_IDLE;
            return;
        }
        emit_event((uint8_t)x, SF_EV_PASS_DONE, (uint8_t)pass, session, (uint8_t)(p->cmd_done >> 8),
                   s_cal_frames, seq_no);
        if (++pass == CAL_PASSES) {
            emit_event(0, SF_EV_SEQ_DONE, 0, 0, 0, s_cal_frames, seq_no);
            s_cal_count++;
            s_cal_last_result = SF_EV_SEQ_DONE;
            s_cal_last_us = now;
            state = CAL_IDLE;
            return;
        }
    }

    /* start pass `pass` */
    int x = CAL_TX[pass];
    if (!linked(x)) {
        emit_event((uint8_t)x, SF_EV_PASS_SKIPPED, (uint8_t)pass, 0, 0, s_cal_frames, seq_no);
        s_cal_failed++;
        s_cal_last_result = SF_EV_PASS_SKIPPED;
        s_cal_last_us = now;
        state = CAL_IDLE;
        return;
    }
    session = (uint8_t)(session % 255 + 1);                 /* 1..255 */
    cmd_id[x] = (uint8_t)(cmd_id[x] % 255 + 1);             /* 1..255, never 0 */
    if ((s_peer[x].cmd_done & 0xFF) == cmd_id[x]) {         /* stale echo after a wrap: skip it */
        cmd_id[x] = (uint8_t)(cmd_id[x] % 255 + 1);
    }
    s_peer[x].cmd_arg = CSIL_CAL_ARG(s_cal_frames, session);
    s_peer[x].cmd_id = cmd_id[x];
    s_peer[x].cmd = CSIL_CMD_CAL_TX;
    emit_event((uint8_t)x, SF_EV_PASS_START, (uint8_t)pass, session, 0, s_cal_frames, seq_no);
    deadline = now + CAL_TIMEOUT_MS * 1000LL;
    state = CAL_WAIT;
}

/* ------------------------------------------------------------------------ */
/* polling                                                                   */

static spi_device_handle_t s_dev[NUM_XCVR];

static void add_devices(uint32_t hz)
{
    for (int x = 0; x < NUM_XCVR; x++) {
        if (s_dev[x]) {
            spi_bus_remove_device(s_dev[x]);
            s_dev[x] = NULL;
        }
    }
    for (int x = 0; x < NUM_XCVR; x++) {
        spi_device_interface_config_t dc = {
            .mode = CONFIG_CSIL_SPI_MODE,
            .clock_speed_hz = (int)hz,
            .spics_io_num = CS_PINS[x],
            .queue_size = 1,
            .cs_ena_posttrans = 2,
            .flags = SPI_DEVICE_NO_DUMMY,
        };
        ESP_ERROR_CHECK(spi_bus_add_device(BUS1_HOST, &dc, &s_dev[x]));
    }
    s_cur_hz = hz;
}

static void on_record(void *ctx, const csil_rec_hdr_t *h, const uint8_t *csi)
{
    static msg_t m;         /* only used from the poll task */
    m.type = MSG_REC;
    m.x = (uint8_t)(uintptr_t)ctx;
    m.rec.h = *h;
    memcpy(m.rec.csi, csi, h->len);
    if (xQueueSend(s_out_q, &m, 0) != pdTRUE) {
        s_host_drops[m.x]++;
    }
    s_last_rec_us = esp_timer_get_time();
}

static void poll_task(void *arg)
{
    (void)arg;
    uint8_t *tx = heap_caps_aligned_calloc(4, 1, CONFIG_CSIL_FRAME_LEN, MALLOC_CAP_DMA);
    uint8_t *rx = heap_caps_aligned_calloc(4, 1, CONFIG_CSIL_FRAME_LEN, MALLOC_CAP_DMA);
    if (!tx || !rx) {
        printf("DMA buffer allocation failed\n");
        abort();
    }
    spi_bus_config_t bc = {
        .mosi_io_num = PIN_MOSI1,
        .miso_io_num = PIN_MISO1,
        .sclk_io_num = PIN_SCLK1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = CONFIG_CSIL_FRAME_LEN,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(BUS1_HOST, &bc, SPI_DMA_CH_AUTO));
    add_devices(s_cur_hz);
    for (int x = 0; x < NUM_XCVR; x++) {
        csil_peer_init(&s_peer[x]);
    }

    TickType_t last = xTaskGetTickCount();
    for (uint32_t round = 0;; round++) {
        if (s_req_hz) {
            add_devices(s_req_hz);
            s_req_hz = 0;
        }
        for (int x = 0; x < NUM_XCVR; x++) {
            if (s_fail_run[x] >= ABSENT_AFTER && (round % ABSENT_EVERY) != (uint32_t)x) {
                continue;       /* not answering: try it now and then only */
            }
            memset(tx, 0, CONFIG_CSIL_FRAME_LEN);
            s_peer[x].csi_scale_req = s_scale_req[x];
            csil_master_build_poll(&s_peer[x], tx);
            spi_transaction_t t = {
                .length = CONFIG_CSIL_FRAME_LEN * 8,
                .tx_buffer = tx,
                .rx_buffer = rx,
            };
            if (spi_device_polling_transmit(s_dev[x], &t) != ESP_OK) {
                continue;
            }
            int r = csil_master_on_reply(&s_peer[x], rx, CONFIG_CSIL_FRAME_LEN,
                                         on_record, (void *)(uintptr_t)x);
            s_fail_run[x] = (r < 0) ? s_fail_run[x] + 1 : 0;

            if (r >= 0 && s_peer[x].status.window_id != s_last_window[x]) {
                s_last_window[x] = s_peer[x].status.window_id;
                msg_t m = { .type = MSG_STAT, .x = (uint8_t)x };
                m.stat = s_peer[x].status;
                xQueueSend(s_out_q, &m, 0);   /* a lost status line is harmless */
            }
        }
        cal_step();
        uint32_t period = 1000 / (s_poll_hz ? s_poll_hz : 1);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(period ? period : 1));
    }
}

/* ------------------------------------------------------------------------ */
/* output                                                                    */

static const char *const EV_NAME[] = { "?", "SEQ_START", "PASS_START", "PASS_DONE", "PASS_TIMEOUT",
                                        "PASS_SKIPPED", "SEQ_DONE" };

static void print_event(int x, const sf_event_t *e, bool stream_text)
{
    const char *name = e->kind < sizeof(EV_NAME) / sizeof(EV_NAME[0]) ? EV_NAME[e->kind] : "?";
    if (stream_text) {
        printf("CALEVT,T%d,%s,%u,%u,%u,%u,%u,%" PRIu32 "\n", x + 1, name, e->pass, e->session,
               e->result, e->frames, e->seq_no, e->uptime_ms);
    } else if (e->kind == SF_EV_PASS_START || e->kind == SF_EV_PASS_DONE ||
               e->kind == SF_EV_PASS_TIMEOUT || e->kind == SF_EV_PASS_SKIPPED) {
        printf("# calibration #%u pass %c (T%d sends, session %u): %s%s\n", e->seq_no, 'A' + e->pass, x + 1,
               e->session, name, e->kind == SF_EV_PASS_DONE ? (e->result == 0 ? " ok" : " with errors") : "");
    } else {
        printf("# calibration #%u: %s\n", e->seq_no, name);
    }
}

static bool linked(int x)
{
    return s_peer[x].replies_ok > 0 && s_fail_run[x] < ABSENT_AFTER;
}

static void print_human(const uint32_t rec_per_s[NUM_XCVR])
{
    printf("\n--- %.1f s  SPI %.2f MHz, polling %" PRIu32 " Hz ---\n",
           esp_timer_get_time() / 1e6, s_cur_hz / 1e6, s_poll_hz);
    for (int x = 0; x < NUM_XCVR; x++) {
        const csil_peer_t *p = &s_peer[x];
        if (!linked(x)) {
            printf("  T%d  NO REPLY on CS%d  (flashed with the CSI-over-SPI transceiver firmware? powered?)\n",
                   x + 1, x + 1);
            continue;
        }
        const csil_status_t *s = &p->status;
        float rx = s->expected ? 100.0f * s->received / s->expected : 0;
        char sc[8];
        printf("  T%d  %3" PRIu32 " rec/s | CSI %s rx %5.1f%% RSSI %5.1f null %5.1f LLTF~HT %5.1f sat %.1f%% scale %s%s%s | "
               "SPI bad %" PRIu32 " noreply %" PRIu32 " resends %" PRIu32 " drops %" PRIu32 "+%" PRIu32 "\n",
               x + 1, rec_per_s[x], VERDICT[s->verdict > 2 ? 2 : s->verdict], rx,
               s->rssi_x10 / 10.0f,
               s->null_db_x10 == INT16_MIN ? 0.0f : s->null_db_x10 / 10.0f,
               s->agree_db_x10 == INT16_MIN ? 0.0f : s->agree_db_x10 / 10.0f,
               s->sat_x100 / 100.0f, scale_token(s->csi_scale, sc, sizeof(sc)),
               s->reason[0] ? " " : "", s->reason,
               p->replies_bad, p->no_reply, s->resends, s->ring_drops, s_host_drops[x]);
        if (s->node_id && s->node_id != x + 1) {
            printf("      ! transceiver built as #%u answers on CS%d - CS lines swapped?\n", s->node_id, x + 1);
        }
    }
}

static void print_stream_link(void)
{
    for (int x = 0; x < NUM_XCVR; x++) {
        const csil_peer_t *p = &s_peer[x];
        printf("LINK,T%d,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32
               ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%d\n",
               x + 1, p->polls, p->replies_ok, p->replies_bad, p->no_reply, p->stale_replies,
               p->out_of_order, p->resyncs, p->records,
               p->status.polls_bad, p->status.resends, p->status.ring_drops, p->status.q_drops,
               s_host_drops[x], linked(x) ? 1 : 0);
    }
}

static void print_stream_stat(int x, const csil_status_t *s)
{
    char reason[sizeof(s->reason) + 1];
    memcpy(reason, s->reason, sizeof(s->reason));
    reason[sizeof(s->reason)] = 0;
    for (char *c = reason; *c; c++) {
        if (*c == ',') *c = ';';
    }
    char sc[8];
    printf("STAT,T%d,%" PRIu32 ",%s,%" PRIu32 ",%" PRIu32 ",%d,%d,%d,%d,%u,%u,%u,%u,%u,%u,"
           "%02x:%02x:%02x:%02x:%02x:%02x,scale=%s,%s\n",
           x + 1, s->window_id, VERDICT[s->verdict > 2 ? 2 : s->verdict], s->received, s->expected,
           s->rssi_x10, s->nf_x10, s->null_db_x10, s->agree_db_x10, s->amp_cv_x10, s->sat_x100,
           s->fmt_pct, s->channel, s->ap_rate_hz, s->node_id,
           s->mac[0], s->mac[1], s->mac[2], s->mac[3], s->mac[4], s->mac[5],
           scale_token(s->csi_scale, sc, sizeof(sc)), reason);
}

static void print_stream_rec(int x, const csil_rec_hdr_t *h, const uint8_t *csi)
{
    static char line[96 + 2 * CSIL_MAX_CSI];
    static const char HEX[] = "0123456789abcdef";
    char sc[8];
    int n = snprintf(line, sizeof(line), "CSX,T%d,%" PRIu32 ",%c,%d,%d,%u,%u,%u,%u,%u,%" PRIu32 ",%u,%u,%s,",
                     x + 1, h->ap_seq, (h->flags & CSIL_REC_SEQ_PAYLOAD) ? 'p' : 's',
                     h->rssi, h->noise_floor, h->sig_mode, h->mcs, h->cwb, h->stbc,
                     h->channel, h->timestamp, h->len, (h->flags & CSIL_REC_FWI) ? 1 : 0,
                     scale_token((h->flags & CSIL_REC_MANUAL)
                                 ? (uint8_t)(CSIL_SCALE_MANUAL | CSIL_REC_SHIFT(h->flags)) : CSIL_SCALE_AUTO,
                                 sc, sizeof(sc)));
    for (int i = 0; i < h->len; i++) {
        line[n++] = HEX[csi[i] >> 4];
        line[n++] = HEX[csi[i] & 15];
    }
    line[n++] = '\n';
    fwrite(line, 1, n, stdout);
}

/* Binary frames: built and written only by the output task. */
static uint8_t s_raw[SF_MAX_RAW];
static uint8_t s_enc[SF_MAX_ENC];
static uint32_t s_usb_bytes, s_usb_frames, s_usb_fail;

static bool send_frame(size_t n)
{
    size_t m = sf_finish(s_raw, n, s_enc);
    /* All-or-nothing copy into the driver's buffer, so console text can't
     * end up in the middle of a frame. */
    if (usb_serial_jtag_write_bytes(s_enc, m, pdMS_TO_TICKS(USB_WAIT_MS)) == (int)m) {
        s_usb_bytes += m;
        s_usb_frames++;
        return true;
    }
    s_usb_fail++;
    return false;
}

static void send_link_frames(void)
{
    for (int x = 0; x < NUM_XCVR; x++) {
        const csil_peer_t *p = &s_peer[x];
        sf_link_t l = {
            .linked = linked(x) ? 1 : 0,
            .c = { p->polls, p->replies_ok, p->replies_bad, p->no_reply, p->stale_replies,
                   p->out_of_order, p->resyncs, p->records,
                   p->status.polls_bad, p->status.resends, p->status.ring_drops, p->status.q_drops,
                   s_host_drops[x] },
        };
        send_frame(sf_build_link(s_raw, (uint8_t)x, &l));
    }
}

static void output_task(void *arg)
{
    (void)arg;
    static msg_t m;
    uint32_t rec_count[NUM_XCVR] = {0}, rec_per_s[NUM_XCVR] = {0};
    uint32_t q_peak = 0;
    int64_t next = esp_timer_get_time() + 1000000;

    for (;;) {
        UBaseType_t waiting = uxQueueMessagesWaiting(s_out_q);
        q_peak = waiting > q_peak ? waiting : q_peak;
        if (xQueueReceive(s_out_q, &m, pdMS_TO_TICKS(50)) == pdTRUE) {
            uint8_t mode = s_stream;
            if (m.type == MSG_REC) {
                rec_count[m.x]++;
                if (mode == STREAM_BIN) {
                    if (!send_frame(sf_build_rec(s_raw, m.x, s_layout, &m.rec.h, m.rec.csi))) {
                        s_host_drops[m.x]++;      /* counted with queue-full drops */
                    }
                } else if (mode == STREAM_TEXT) {
                    print_stream_rec(m.x, &m.rec.h, m.rec.csi);
                }
            } else if (m.type == MSG_EVT) {
                if (mode == STREAM_BIN) {
                    send_frame(sf_build_event(s_raw, m.x, &m.evt));
                } else {
                    print_event(m.x, &m.evt, mode == STREAM_TEXT);
                }
            } else if (mode == STREAM_BIN) {
                send_frame(sf_build_stat(s_raw, m.x, &m.stat));
            } else if (mode == STREAM_TEXT) {
                print_stream_stat(m.x, &m.stat);
            }
        }
        if (esp_timer_get_time() >= next) {
            next += 1000000;
            for (int x = 0; x < NUM_XCVR; x++) {
                rec_per_s[x] = rec_count[x];
                rec_count[x] = 0;
            }
            uint8_t mode = s_stream;
            if (mode == STREAM_BIN) {
                send_link_frames();
                sf_master_t mf = {
                    .fmt_version = SF_FORMAT_VERSION,
                    .layout = s_layout,
                    .n_xcvr = NUM_XCVR,
                    .uptime_ms = (uint32_t)(esp_timer_get_time() / 1000),
                    .spi_hz = s_cur_hz,
                    .poll_hz = s_poll_hz,
                    .usb_bytes_1s = s_usb_bytes,
                    .usb_frames_1s = s_usb_frames,
                    .usb_fail_total = s_usb_fail,
                    .q_peak = (uint16_t)q_peak,
                    .q_len = OUT_QUEUE_LEN,
                };
                send_frame(sf_build_master(s_raw, &mf));
            } else if (mode == STREAM_TEXT) {
                print_stream_link();
            } else {
                print_human(rec_per_s);
            }
            s_usb_bytes = s_usb_frames = 0;
            q_peak = 0;
            fflush(stdout);
        }
    }
}

/* ------------------------------------------------------------------------ */
/* LEDs                                                                      */

static void led_task(void *arg)
{
    (void)arg;
    for (uint32_t t = 0;; t++) {
        bool flowing = esp_timer_get_time() - s_last_rec_us < 1000000;
        gpio_set_level(PIN_LED1, flowing ? (t & 1) : ((t / 25) & 1));

        int n_linked = 0, worst = 0;
        for (int x = 0; x < NUM_XCVR; x++) {
            if (linked(x)) {
                n_linked++;
                int v = s_peer[x].status.verdict;
                worst = v > worst ? v : worst;
            }
        }
        bool d2;
        if (n_linked == 0 || worst >= 2) {
            d2 = (t / 5) & 1;                       /* fast blink */
        } else if (n_linked < NUM_XCVR || worst == 1) {
            d2 = (t / 25) & 1;                      /* slow blink */
        } else {
            d2 = true;
        }
        gpio_set_level(PIN_LED2, d2);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ------------------------------------------------------------------------ */
/* console                                                                   */

static int cmd_stream(int argc, char **argv)
{
    const char *a = argc > 1 ? argv[1] : (s_stream == STREAM_OFF ? "on" : "off");
    if (strcmp(a, "on") == 0 || strcmp(a, "1") == 0 || strcmp(a, "bin") == 0) {
        printf("# stream on: binary frames, format %u, %s (decode with tools/csi_stream.py)\n",
               SF_FORMAT_VERSION, s_layout == SF_LAYOUT_HT ? "HT-LTF only" : "full CSI");
        fflush(stdout);
        s_stream = STREAM_BIN;
    } else if (strcmp(a, "text") == 0) {
        printf("# stream text: CSX,T,seq,id_src,rssi,nf,sig_mode,mcs,cwb,stbc,channel,timestamp_us,len,fwi,hex | "
               "STAT,... | LINK,...\n");
        s_stream = STREAM_TEXT;
    } else if (strcmp(a, "off") == 0 || strcmp(a, "0") == 0) {
        s_stream = STREAM_OFF;
        printf("stream off\n");
    } else {
        printf("usage: stream on|text|off\n");
        return 1;
    }
    return 0;
}

static int cmd_csi(int argc, char **argv)
{
    if (argc > 1 && strcmp(argv[1], "ht") == 0) {
        s_layout = SF_LAYOUT_HT;
    } else if (argc > 1 && strcmp(argv[1], "full") == 0) {
        s_layout = SF_LAYOUT_FULL;
    } else {
        printf("usage: csi ht|full   (now %s)\n", s_layout == SF_LAYOUT_HT ? "ht" : "full");
        return 1;
    }
    printf("binary records carry %s\n", s_layout == SF_LAYOUT_HT
           ? "the HT-LTF only (128 bytes)" : "the full CSI buffer (LLTF + HT-LTF, 256 bytes)");
    return 0;
}

static bool parse_scale(const char *a, uint8_t *out)
{
    if (strcmp(a, "auto") == 0) {
        *out = CSIL_SCALE_AUTO;
        return true;
    }
    if (strcmp(a, "keep") == 0) {
        *out = CSIL_SCALE_KEEP;
        return true;
    }
    char *end;
    long sh = strtol(a, &end, 10);
    if (*a && !*end && sh >= 0 && sh <= 15) {
        *out = (uint8_t)(CSIL_SCALE_MANUAL | sh);
        return true;
    }
    return false;
}

static int cmd_scale(int argc, char **argv)
{
    int first = 0, last = NUM_XCVR - 1;
    const char *val = NULL;
    if (argc == 2) {
        val = argv[1];
    } else if (argc == 3 && (argv[1][0] == 'T' || argv[1][0] == 't') &&
               argv[1][1] >= '1' && argv[1][1] <= '0' + NUM_XCVR && !argv[1][2]) {
        first = last = argv[1][1] - '1';
        val = argv[2];
    } else if (argc != 1) {
        val = "";
    }
    uint8_t sc = CSIL_SCALE_KEEP;
    if (val && !parse_scale(val, &sc)) {
        printf("usage: scale [T1-T4] auto|0-15|keep\n"
               "  auto = the chip picks a power-of-two scale per packet (|H| can jump 2x)\n"
               "  0-15 = fixed left shift: higher = bigger numbers, but strong signals clip\n"
               "  keep = stop requesting; transceivers keep their current setting\n");
        return 1;
    }
    if (val) {
        for (int x = first; x <= last; x++) {
            s_scale_req[x] = sc;
        }
    }
    for (int x = 0; x < NUM_XCVR; x++) {
        char a[8], b[8];
        const csil_status_t *s = &s_peer[x].status;
        printf("  T%d  using %-4s  requested %-4s  saturated %.1f%%\n", x + 1,
               linked(x) ? scale_token(s->csi_scale, a, sizeof(a)) : "-",
               s_scale_req[x] == CSIL_SCALE_KEEP ? "-" : scale_token(s_scale_req[x], b, sizeof(b)),
               s->sat_x100 / 100.0f);
    }
    if (val) {
        printf("  (transceivers switch within a poll or two; their status catches up within a second)\n");
    }
    return 0;
}

static int cmd_cal(int argc, char **argv)
{
    const char *a = argc > 1 ? argv[1] : "now";
    if (strcmp(a, "now") == 0) {
        s_cal_request = true;
        printf("# calibration requested (pass A: T1 sends, pass B: T2 sends)\n");
    } else if (strcmp(a, "every") == 0 && argc > 2) {
        int s = atoi(argv[2]);
        if (s < 0 || s > 86400) {
            printf("usage: cal every <seconds, 0 = off>\n");
            return 1;
        }
        s_cal_period_s = (uint32_t)s;
        printf("# calibration repeats every %d s%s\n", s, s ? "" : " (off)");
    } else if (strcmp(a, "frames") == 0 && argc > 2) {
        int n = atoi(argv[2]);
        if (n < 1 || n > 255) {
            printf("usage: cal frames <1-255>\n");
            return 1;
        }
        s_cal_frames = (uint8_t)n;
    } else if (strcmp(a, "status") == 0) {
        printf("# calibration: %u done, %u abandoned, last %s %.0f s ago, %u frames per pass, repeat every %" PRIu32 " s\n",
               s_cal_count, s_cal_failed,
               s_cal_last_result == 0xFF ? "none" : EV_NAME[s_cal_last_result],
               s_cal_last_us ? (esp_timer_get_time() - s_cal_last_us) / 1e6 : 0.0,
               s_cal_frames, s_cal_period_s);
    } else {
        printf("usage: cal [now|every <s>|frames <n>|status]\n");
        return 1;
    }
    return 0;
}

static int cmd_clock(int argc, char **argv)
{
    double mhz = argc > 1 ? strtod(argv[1], NULL) : 0;
    if (mhz < 0.1 || mhz > 40) {
        printf("usage: clock <0.1-40 MHz>   (now %.2f MHz)\n", s_cur_hz / 1e6);
        return 1;
    }
    s_req_hz = (uint32_t)(mhz * 1e6 + 0.5);
    printf("SPI clock -> %.2f MHz (nearest step of 80 MHz / n)\n", mhz);
    return 0;
}

static int cmd_poll(int argc, char **argv)
{
    int hz = argc > 1 ? atoi(argv[1]) : 0;
    if (hz < 1 || hz > 1000) {
        printf("usage: poll <1-1000 Hz per transceiver>   (now %" PRIu32 ")\n", s_poll_hz);
        return 1;
    }
    s_poll_hz = (uint32_t)hz;
    return 0;
}

static int cmd_status(int argc, char **argv)
{
    (void)argc; (void)argv;
    uint32_t zero[NUM_XCVR] = {0};
    print_human(zero);
    printf("  (rec/s shows 0 here; it's measured in the once-a-second lines)\n");
    return 0;
}

static int cmd_info(int argc, char **argv)
{
    (void)argc; (void)argv;
    printf("Multi_Ant master: AoA v1 (link v%u), PC stream format %u. Bus 1 MOSI=GPIO%d SCLK=GPIO%d MISO=GPIO%d, "
           "CS1..4=GPIO%d,%d,%d,%d. SPI %.2f MHz mode %d, %d-byte frames, poll %" PRIu32 " Hz/transceiver. "
           "Binary records: %s.\n",
           CSIL_FW_VERSION, SF_FORMAT_VERSION, PIN_MOSI1, PIN_SCLK1, PIN_MISO1,
           CS_PINS[0], CS_PINS[1], CS_PINS[2], CS_PINS[3],
           s_cur_hz / 1e6, CONFIG_CSIL_SPI_MODE, CONFIG_CSIL_FRAME_LEN, s_poll_hz,
           s_layout == SF_LAYOUT_HT ? "HT-LTF only" : "full CSI");
    return 0;
}

/* Our own line reader instead of the esp_console REPL: the REPL installs the
 * USB driver with a 256-byte TX buffer, which is what held the old stream
 * back. Typed characters are echoed unless the binary stream is on. */
static void console_task(void *arg)
{
    (void)arg;
    char line[80];
    size_t n = 0;
    for (;;) {
        uint8_t c;
        if (usb_serial_jtag_read_bytes(&c, 1, portMAX_DELAY) != 1) {
            continue;
        }
        bool echo = s_stream != STREAM_BIN;
        if (c == '\r' || c == '\n') {
            if (n == 0) {
                continue;
            }
            line[n] = 0;
            n = 0;
            if (echo) {
                printf("\n");
            }
            int ret = 0;
            esp_err_t e = esp_console_run(line, &ret);
            if (e == ESP_ERR_NOT_FOUND) {
                printf("unknown command '%s' - try help\n", line);
            }
            fflush(stdout);
        } else if (c == 0x08 || c == 0x7f) {
            if (n) {
                n--;
                if (echo) {
                    printf("\b \b");
                    fflush(stdout);
                }
            }
        } else if (c >= 0x20 && c < 0x7f && n < sizeof(line) - 1) {
            line[n++] = (char)c;
            if (echo) {
                putchar(c);
                fflush(stdout);
            }
        }
    }
}

static void console_start(void)
{
    usb_serial_jtag_driver_config_t uc = {
        .tx_buffer_size = USB_TX_BUF,
        .rx_buffer_size = USB_RX_BUF,
    };
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&uc));
    usb_serial_jtag_vfs_use_driver();       /* printf goes through the same driver */

    esp_console_config_t cc = ESP_CONSOLE_CONFIG_DEFAULT();
    cc.max_cmdline_length = 80;
    ESP_ERROR_CHECK(esp_console_init(&cc));
    const esp_console_cmd_t cmds[] = {
        { .command = "stream", .help = "Stream for the PC scripts: on = binary (format 2), text = old hex lines",
          .hint = "[on|text|off]", .func = cmd_stream },
        { .command = "scale",  .help = "Transceivers' CSI scaling: auto, or a fixed shift (stops 2x jumps)",
          .hint = "[T1-T4] auto|0-15|keep", .func = cmd_scale },
        { .command = "csi",    .help = "What binary records carry: ht = HT-LTF only (default), full = whole buffer",
          .hint = "ht|full", .func = cmd_csi },
        { .command = "cal",    .help = "Two-pass AoA calibration: run now, repeat period, burst length, status",
          .hint = "[now|every <s>|frames <n>|status]", .func = cmd_cal },
        { .command = "clock",  .help = "SPI clock in MHz", .hint = "<MHz>", .func = cmd_clock },
        { .command = "poll",   .help = "Polls per second per transceiver", .hint = "<Hz>", .func = cmd_poll },
        { .command = "status", .help = "Print the status table now", .func = cmd_status },
        { .command = "info",   .help = "Settings and pin map", .func = cmd_info },
    };
    for (size_t i = 0; i < sizeof(cmds) / sizeof(cmds[0]); i++) {
        ESP_ERROR_CHECK(esp_console_cmd_register(&cmds[i]));
    }
    ESP_ERROR_CHECK(esp_console_register_help_command());
    xTaskCreate(console_task, "console", 4096, NULL, 3, NULL);
}

void app_main(void)
{
    gpio_config_t led = {
        .pin_bit_mask = (1ULL << PIN_LED1) | (1ULL << PIN_LED2),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&led));

    s_out_q = xQueueCreate(OUT_QUEUE_LEN, sizeof(msg_t));
    console_start();
    printf("\n=== Multi_Ant master: AoA v1, link v%u ===\n", CSIL_FW_VERSION);
    cmd_info(0, NULL);
    printf("One status line per transceiver per second. `stream on` for the PC scripts, `help` for more.\n");

    xTaskCreatePinnedToCore(poll_task, "poll", 6144, NULL, configMAX_PRIORITIES - 3, NULL, 1);
    xTaskCreatePinnedToCore(output_task, "output", 6144, NULL, 4, NULL, 0);
    xTaskCreate(led_task, "leds", 2048, NULL, 2, NULL);
}
