/*
 * tests.c - main SPI bus tests run from the Multi_Ant master.
 * Written with AI assistance (Claude). Review before relying on it.
 */
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_idf_version.h"
#include "esp_chip_info.h"
#include "sdkconfig.h"
#include "board.h"
#include "bus.h"
#include "tests.h"

/* ------------------------------------------------------------------------ */
/* shared state                                                              */

typedef struct {
    bool scanned;
    bool present;
    stp_slave_info_t info;
    bool swept;
    uint32_t max_clean_hz;  /* highest sweep step with every lower step clean */
} xcvr_state_t;

static xcvr_state_t s_x[NUM_XCVR];

static const uint32_t SWEEP_HZ[] = {
    1000000, 2000000, 5000000, 8000000, 10000000,
    13333333, 16000000, 20000000, 26666667, 40000000,
};
#define N_SWEEP (sizeof(SWEEP_HZ) / sizeof(SWEEP_HZ[0]))

#define SCAN_HZ  1000000u
#define SCAN_LEN 64u

const char *test_result_str(test_result_t r)
{
    switch (r) {
    case RES_PASS: return "PASS";
    case RES_WARN: return "WARN";
    case RES_FAIL: return "FAIL";
    default:       return "SKIP";
    }
}

static test_result_t worst(test_result_t a, test_result_t b)
{
    return a > b ? a : b;
}

static void banner(const char *title)
{
    printf("\n=================================================================\n");
    printf(" %s\n", title);
    printf("=================================================================\n");
}

static void print_mac(const uint8_t *m)
{
    printf("%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
}

static double mhz(uint32_t hz)
{
    return hz / 1e6;
}

/* ------------------------------------------------------------------------ */
/* 1. pin test                                                               */

typedef struct {
    const char *name;
    int gpio;
    bool is_cs;
    bool drive;     /* safe for the master to drive during the test */
} net_t;

static const net_t NETS[] = {
    { "MOSI1", PIN_MOSI1, false, true  },
    { "SCLK1", PIN_SCLK1, false, true  },
    { "MISO1", PIN_MISO1, false, false },  /* transceivers drive this one */
    { "CS1",   PIN_CS1,   true,  true  },
    { "CS2",   PIN_CS2,   true,  true  },
    { "CS3",   PIN_CS3,   true,  true  },
    { "CS4",   PIN_CS4,   true,  true  },
};
#define N_NETS   (sizeof(NETS) / sizeof(NETS[0]))
#define IDX_MISO 2

typedef enum { IDLE_FLOAT, IDLE_HIGH, IDLE_LOW, IDLE_ODD } idle_t;

static void set_in(int gpio, gpio_pull_mode_t pull)
{
    gpio_set_direction(gpio, GPIO_MODE_INPUT);
    gpio_set_pull_mode(gpio, pull);
}

static void settle(void)
{
    esp_rom_delay_us(200);   /* weak pull (~45k) into a few tens of pF */
}

test_result_t test_pins(void)
{
    banner("[1] Pin test: idle levels and shorts on the main SPI bus nets");
    printf("Checks the master-side nets with the SPI peripheral released.\n"
           "Transceivers may be running or not; CS lines are kept deselected\n"
           "except when a CS line itself is under test.\n\n");

    bool was_init = bus_is_init();
    if (was_init) {
        bus_deinit();
    }

    for (size_t i = 0; i < N_NETS; i++) {
        gpio_reset_pin(NETS[i].gpio);
        set_in(NETS[i].gpio, GPIO_PULLUP_ONLY);
    }
    settle();

    /* --- idle check: weak pull-up, then weak pull-down, one net at a time --- */
    idle_t idle[N_NETS];
    test_result_t res = RES_PASS;
    printf("  Net    GPIO  pull-up  pull-down  Verdict\n");
    printf("  -----  ----  -------  ---------  ---------------------------------\n");
    for (size_t n = 0; n < N_NETS; n++) {
        int g = NETS[n].gpio;
        set_in(g, GPIO_PULLUP_ONLY);
        settle();
        int u = gpio_get_level(g);
        set_in(g, GPIO_PULLDOWN_ONLY);
        settle();
        int d = gpio_get_level(g);
        set_in(g, GPIO_PULLUP_ONLY);

        const char *v;
        if (u == 1 && d == 0) {
            idle[n] = IDLE_FLOAT;
            v = "OK - follows the pull (nothing driving it)";
        } else if (u == 1 && d == 1) {
            idle[n] = IDLE_HIGH;
            v = "WARN - held HIGH by something";
            res = worst(res, RES_WARN);
        } else if (u == 0 && d == 0) {
            idle[n] = IDLE_LOW;
            v = "WARN - held LOW (short to GND? unpowered transceiver?)";
            res = worst(res, RES_WARN);
        } else {
            idle[n] = IDLE_ODD;
            v = "WARN - inverted response, unstable net";
            res = worst(res, RES_WARN);
        }
        printf("  %-5s  %4d  %7d  %9d  %s\n", NETS[n].name, g, u, d, v);
    }
    if (idle[IDX_MISO] != IDLE_FLOAT) {
        printf("\n  MISO1 should float while every CS is high. If it is held, a\n"
               "  transceiver (or a short) is driving MISO while deselected, which\n"
               "  will corrupt replies from the other transceivers.\n");
    }

    /* --- short check: drive one net, see whether any other net follows --- */
    bool shorted[N_NETS][N_NETS];
    memset(shorted, 0, sizeof(shorted));
    for (size_t dn = 0; dn < N_NETS; dn++) {
        if (!NETS[dn].drive) {
            continue;
        }
        for (int level = 1; level >= 0; level--) {
            for (size_t p = 0; p < N_NETS; p++) {
                if (p == dn) {
                    continue;
                }
                /* CS lines stay pulled up (deselected); other nets get the
                 * pull opposite to the driven level. */
                gpio_pull_mode_t pull = NETS[p].is_cs ? GPIO_PULLUP_ONLY
                                        : (level ? GPIO_PULLDOWN_ONLY : GPIO_PULLUP_ONLY);
                set_in(NETS[p].gpio, pull);
            }
            gpio_set_level(NETS[dn].gpio, level);
            gpio_set_direction(NETS[dn].gpio, GPIO_MODE_OUTPUT);
            settle();

            for (size_t p = 0; p < N_NETS; p++) {
                if (p == dn || idle[p] != IDLE_FLOAT) {
                    continue;       /* a held net can't show a short */
                }
                if (NETS[p].is_cs && level == 1) {
                    continue;       /* pulled up anyway, not informative */
                }
                if (NETS[dn].is_cs && level == 0 && p == IDX_MISO) {
                    continue;       /* a selected transceiver may drive MISO */
                }
                if (gpio_get_level(NETS[p].gpio) == level) {
                    size_t a = dn < p ? dn : p, b = dn < p ? p : dn;
                    shorted[a][b] = true;
                }
            }
            set_in(NETS[dn].gpio, GPIO_PULLUP_ONLY);
        }
    }

    int nshort = 0;
    printf("\n  Pin-to-pin shorts:");
    for (size_t a = 0; a < N_NETS; a++) {
        for (size_t b = a + 1; b < N_NETS; b++) {
            if (shorted[a][b]) {
                printf("%s %s<->%s (GPIO%d-GPIO%d)", nshort ? "," : "",
                       NETS[a].name, NETS[b].name, NETS[a].gpio, NETS[b].gpio);
                nshort++;
            }
        }
    }
    if (nshort) {
        printf("\n  FAIL - check for solder bridges on U12 and the transceiver U4s,\n"
               "  and for copper between these traces.\n");
        res = RES_FAIL;
    } else {
        printf(" none found\n");
    }

    for (size_t i = 0; i < N_NETS; i++) {
        gpio_reset_pin(NETS[i].gpio);
    }
    if (was_init && bus_init() != ESP_OK) {
        printf("  ERROR: could not re-initialise the SPI bus\n");
        res = RES_FAIL;
    }
    printf("\n  Pin test: %s\n", test_result_str(res));
    return res;
}

/* ------------------------------------------------------------------------ */
/* 2. scan                                                                   */

static const char *no_resp_hint(const burst_stats_t *st)
{
    if (st->miso_err) {
        return "replies corrupted: two transceivers answering at once (see isolate),\n"
               "                  or a bad SCLK/MISO connection";
    }
    if (st->first_hdr_byte == 0xFF) {
        return "MISO stayed high: nobody answered (not flashed? not powered? CS open?)";
    }
    if (st->first_hdr_byte == 0x00) {
        return "MISO stayed low: nobody answered, or MISO is shorted to GND";
    }
    return "no valid reply";
}

test_result_t test_scan(void)
{
    banner("[2] Transceiver scan (1 MHz, 64-byte frames)");
    if (bus_init() != ESP_OK) {
        printf("  ERROR: SPI bus init failed\n");
        return RES_FAIL;
    }

    int found = 0;
    test_result_t res = RES_PASS;
    printf("  CS   GPIO  Result    MAC                Node  FW  Uptime\n");
    printf("  ---  ----  --------  -----------------  ----  --  --------\n");
    for (int x = 0; x < NUM_XCVR; x++) {
        burst_stats_t st;
        /* 1st frame resets the transceiver's counters; 3 replies checked. */
        esp_err_t err = bus_burst(x, SCAN_HZ, SCAN_LEN, 3, bus_default_gap_us(SCAN_LEN),
                                  PATTERN_ROTATE, STP_CMD_RESET_STATS, &st);
        s_x[x].scanned = true;
        s_x[x].present = (err == ESP_OK) && st.info_valid && st.ok > 0;
        s_x[x].swept = false;
        s_x[x].max_clean_hz = 0;

        printf("  CS%d  %4d  ", x + 1, g_cs_pins[x]);
        if (!s_x[x].present) {
            printf("NO REPLY  %s\n", err == ESP_OK ? no_resp_hint(&st) : esp_err_to_name(err));
            continue;
        }
        found++;
        s_x[x].info = st.last_info;
        printf("%-8s  ", st.ok == st.frames ? "PRESENT" : "FLAKY");
        print_mac(st.last_info.mac);
        printf("  %4u  %2u  %6.1f s\n", st.last_info.node_id, st.last_info.fw_version,
               st.last_info.uptime_ms / 1000.0);
        if (st.ok != st.frames) {
            printf("       only %" PRIu32 "/%" PRIu32 " replies were clean even at 1 MHz\n",
                   st.ok, st.frames);
            res = worst(res, RES_FAIL);
        }
        if (st.last_info.fw_version != STP_FW_VERSION) {
            printf("       transceiver firmware v%u, master expects v%u - reflash both\n",
                   st.last_info.fw_version, STP_FW_VERSION);
            res = worst(res, RES_WARN);
        }
        if (st.last_info.node_id != 0 && st.last_info.node_id != x + 1) {
            printf("       FAIL: transceiver built as #%u answered on CS%d - CS lines swapped?\n",
                   st.last_info.node_id, x + 1);
            res = RES_FAIL;
        }
    }

    for (int a = 0; a < NUM_XCVR; a++) {
        for (int b = a + 1; b < NUM_XCVR; b++) {
            if (s_x[a].present && s_x[b].present &&
                memcmp(s_x[a].info.mac, s_x[b].info.mac, 6) == 0) {
                printf("  FAIL: the same transceiver answered on CS%d and CS%d -"
                       " those CS lines are shorted or cross-wired\n", a + 1, b + 1);
                res = RES_FAIL;
            }
        }
    }

    if (found == 0) {
        printf("\n  No transceiver answered. Flash the transceiver firmware onto at\n"
               "  least one transceiver, power the board, then run `scan` again.\n");
        res = RES_FAIL;
    } else if (found < NUM_XCVR) {
        res = worst(res, RES_WARN);
    }
    printf("\n  Found %d/%d transceivers. Scan: %s\n", found, NUM_XCVR, test_result_str(res));
    return res;
}

/* ------------------------------------------------------------------------ */
/* 3. CS isolation                                                           */

static bool read_info(int x, stp_slave_info_t *info)
{
    burst_stats_t st;
    if (bus_burst(x, SCAN_HZ, SCAN_LEN, 1, bus_default_gap_us(SCAN_LEN),
                  PATTERN_ROTATE, STP_CMD_DATA, &st) != ESP_OK || !st.info_valid) {
        return false;
    }
    *info = st.last_info;
    return true;
}

test_result_t test_isolation(void)
{
    banner("[3] Chip-select isolation: traffic on CSn must reach only transceiver n");
    int present = 0;
    for (int x = 0; x < NUM_XCVR; x++) {
        present += s_x[x].present;
    }
    if (present < 1) {
        printf("  Needs at least one transceiver answering (run `scan`). SKIP\n");
        return RES_SKIP;
    }

    const uint32_t N = 20;
    test_result_t res = RES_PASS;

    /* Drive every CS line, including ones whose transceiver didn't answer:
     * a transceiver that also responds to a "dead" CS line is still a fault. */
    for (int i = 0; i < NUM_XCVR; i++) {
        stp_slave_info_t before[NUM_XCVR], after[NUM_XCVR];
        bool okb[NUM_XCVR] = {0}, oka[NUM_XCVR] = {0};

        for (int j = 0; j < NUM_XCVR; j++) {
            if (s_x[j].present) {
                okb[j] = read_info(j, &before[j]);
            }
        }
        burst_stats_t st;
        bus_burst(i, SCAN_HZ, SCAN_LEN, N, bus_default_gap_us(SCAN_LEN),
                  PATTERN_ROTATE, STP_CMD_DATA, &st);
        for (int j = 0; j < NUM_XCVR; j++) {
            if (s_x[j].present) {
                oka[j] = read_info(j, &after[j]);
            }
        }

        /* Each counter read costs two frames; between the two snapshots every
         * transceiver sees 2 of its own frames, plus N+1 for the target. */
        printf("  Traffic on CS%d (%" PRIu32 " frames%s):", i + 1, N + 1,
               s_x[i].present ? "" : ", no transceiver answers here");
        bool line_ok = true;
        for (int j = 0; j < NUM_XCVR; j++) {
            if (!s_x[j].present) {
                continue;
            }
            if (!okb[j] || !oka[j]) {
                printf(" CS%d=unreadable", j + 1);
                line_ok = false;
                continue;
            }
            uint32_t got = after[j].rx_frames - before[j].rx_frames;
            uint32_t want = 2 + (j == i ? N + 1 : 0);
            printf(" CS%d=%+" PRId32, j + 1, (int32_t)(got - 2));
            if (got != want) {
                line_ok = false;
                if (j != i) {
                    printf("(!)");
                }
            }
        }
        printf("  -> %s\n", line_ok ? "OK" : "FAIL");
        if (!line_ok) {
            res = RES_FAIL;
        }
    }
    if (res == RES_FAIL) {
        printf("\n  (!) = that transceiver also saw frames meant for another CS.\n"
               "  Look for shorts between CS traces or a CS net routed to the wrong\n"
               "  transceiver.\n");
    }
    printf("\n  CS isolation: %s\n", test_result_str(res));
    return res;
}

/* ------------------------------------------------------------------------ */
/* 4. clock sweep                                                            */

static void print_burst_row(const char *label, const burst_stats_t *st, bool pass)
{
    printf("  %-9s %6.2f  %6" PRIu32 "  %6" PRIu32 "  %6" PRIu32 "  %6" PRIu32
           "  %6" PRIu32 "  %8" PRIu64 "  %s\n",
           label, st->actual_khz / 1000.0, st->frames, st->ok,
           st->mosi_err, st->miso_err + st->no_resp, st->seq_err,
           st->bit_errs, pass ? "PASS" : "FAIL");
}

static bool burst_clean(const burst_stats_t *st)
{
    return st->frames > 0 && st->ok == st->frames && st->slave_crc_err == 0;
}

test_result_t test_sweep(uint32_t mask, uint32_t frames, uint32_t max_hz, size_t len)
{
    char title[96];
    snprintf(title, sizeof(title), "[4] Clock sweep (%u-byte frames, %" PRIu32 " per step, up to %.2f MHz)",
             (unsigned)len, frames, mhz(max_hz));
    banner(title);
    printf("  MOSI err = frames the transceiver received corrupted\n"
           "  MISO err = replies the master received corrupted (or no reply)\n"
           "  Missed   = transceiver wasn't ready for a frame (raise the gap)\n");

    if (bus_init() != ESP_OK) {
        printf("  ERROR: SPI bus init failed\n");
        return RES_FAIL;
    }

    test_result_t res = RES_PASS;
    int tested = 0;
    for (int x = 0; x < NUM_XCVR; x++) {
        bool want = mask ? (mask & (1u << x)) : s_x[x].present;
        if (!want) {
            continue;
        }
        tested++;
        printf("\n  --- CS%d (Transceiver-%d) ---\n", x + 1, x + 1);
        printf("  Step      MHz     Frames  OK      MOSI    MISO    Missed  BitErrs   Result\n");

        bool still_clean = true;
        uint32_t max_clean = 0;
        for (size_t f = 0; f < N_SWEEP && SWEEP_HZ[f] <= max_hz; f++) {
            burst_stats_t st;
            esp_err_t err = bus_burst(x, SWEEP_HZ[f], len, frames, bus_default_gap_us(len),
                                      PATTERN_ROTATE, STP_CMD_DATA, &st);
            if (err != ESP_OK) {
                printf("  step %u: %s\n", (unsigned)f, esp_err_to_name(err));
                still_clean = false;
                continue;
            }
            bool pass = burst_clean(&st);
            char label[12];
            snprintf(label, sizeof(label), "step %u", (unsigned)(f + 1));
            print_burst_row(label, &st, pass);
            if (pass && still_clean) {
                max_clean = SWEEP_HZ[f];
            } else {
                still_clean = false;
            }
        }
        s_x[x].swept = true;
        s_x[x].max_clean_hz = max_clean;

        if (max_clean == 0) {
            printf("  => CS%d: not clean even at the lowest step\n", x + 1);
            res = RES_FAIL;
        } else {
            printf("  => CS%d: clean up to %.2f MHz\n", x + 1, mhz(max_clean));
            if (max_clean < (uint32_t)CONFIG_STP_REQUIRED_MHZ * 1000000u) {
                printf("     below the %d MHz target - see README troubleshooting\n",
                       CONFIG_STP_REQUIRED_MHZ);
                res = worst(res, RES_WARN);
            }
        }
    }
    if (!tested) {
        printf("\n  No transceivers to test (run `scan` first). SKIP\n");
        return RES_SKIP;
    }
    printf("\n  Clock sweep: %s\n", test_result_str(res));
    return res;
}

/* ------------------------------------------------------------------------ */
/* 5. gap (slave turnaround) test                                            */

test_result_t test_gap(int x, uint32_t hz, size_t len)
{
    static const uint32_t GAPS[] = { 1000, 500, 300, 200, 150, 100, 75, 50, 40, 30, 20, 15, 10, 5, 2, 0 };
    const uint32_t N = 200;
    char title[96];
    snprintf(title, sizeof(title), "[gap] CS%d turnaround: %u-byte frames at %.2f MHz",
             x + 1, (unsigned)len, mhz(hz));
    banner(title);
    printf("  Finds the shortest pause between frames that the transceiver keeps\n"
           "  up with. There is no data-ready line on V1.1, so the master has to\n"
           "  wait at least this long between polls.\n\n");
    if (bus_init() != ESP_OK) {
        return RES_FAIL;
    }

    printf("  Gap(us)   MHz     Frames  OK      MOSI    MISO    Missed  BitErrs   Result   Frames/s\n");
    int32_t min_ok = -1;
    double best_fps = 0;
    bool still = true;
    for (size_t g = 0; g < sizeof(GAPS) / sizeof(GAPS[0]); g++) {
        burst_stats_t st;
        if (bus_burst(x, hz, len, N, GAPS[g], PATTERN_ROTATE, STP_CMD_DATA, &st) != ESP_OK) {
            break;
        }
        bool pass = burst_clean(&st);
        double fps = st.elapsed_us ? (st.frames + 1) * 1e6 / (double)st.elapsed_us : 0;
        char label[12];
        snprintf(label, sizeof(label), "%" PRIu32, GAPS[g]);
        printf("  %-9s %6.2f  %6" PRIu32 "  %6" PRIu32 "  %6" PRIu32 "  %6" PRIu32
               "  %6" PRIu32 "  %8" PRIu64 "  %-7s  %8.0f\n",
               label, st.actual_khz / 1000.0, st.frames, st.ok,
               st.mosi_err, st.miso_err + st.no_resp,
               st.seq_err, st.bit_errs, pass ? "PASS" : "FAIL", fps);
        if (pass && still) {
            min_ok = (int32_t)GAPS[g];
            best_fps = fps;
        } else {
            still = false;
        }
    }
    if (min_ok < 0) {
        printf("\n  Not clean even with a 1 ms gap - run `sweep` first.\n");
        return RES_FAIL;
    }
    printf("\n  (When the gap is too short, errors can land in any column: a\n"
           "  transceiver that isn't re-armed in time sends no valid reply or\n"
           "  captures half a frame.)\n");
    printf("\n  Shortest clean gap: %" PRId32 " us  ->  ~%.0f frames/s, ~%.1f kB/s of %u-byte frames\n",
           min_ok, best_fps, best_fps * len / 1000.0, (unsigned)len);
    printf("  (Measured with the test firmware's CRC work on the transceiver; real\n"
           "  CSI firmware will differ, so leave margin.)\n");
    return RES_PASS;
}

/* ------------------------------------------------------------------------ */
/* 6. stress                                                                 */

test_result_t test_stress(int x, uint32_t hz, uint32_t seconds, size_t len)
{
    char title[96];
    snprintf(title, sizeof(title), "[stress] CS%d: %u-byte frames at %.2f MHz for %" PRIu32 " s",
             x + 1, (unsigned)len, mhz(hz), seconds);
    banner(title);
    if (bus_init() != ESP_OK) {
        return RES_FAIL;
    }
    uint32_t gap = bus_default_gap_us(len);
    uint64_t tot_frames = 0, tot_bad = 0, tot_bits = 0, tot_bit_errs = 0;

    printf("  Sec   Frames   Errors   BitErrs   Throughput\n");
    for (uint32_t s = 1; s <= seconds; s++) {
        int64_t end = esp_timer_get_time() + 1000000;
        uint32_t frames = 0, bad = 0;
        uint64_t biterr = 0, bits = 0;
        int64_t busy = 0;
        while (esp_timer_get_time() < end) {
            burst_stats_t st;
            if (bus_burst(x, hz, len, 100, gap, PATTERN_ROTATE, STP_CMD_DATA, &st) != ESP_OK) {
                printf("  bus error\n");
                return RES_FAIL;
            }
            frames += st.frames;
            bad += st.frames - st.ok;   /* slave CRC failures show up as MOSI errors */
            biterr += st.bit_errs;
            bits += st.bits_checked;
            busy += st.elapsed_us;
        }
        double kbps = busy ? (frames * (double)len) / (busy / 1e6) / 1000.0 : 0;
        printf("  %3" PRIu32 "  %7" PRIu32 "  %7" PRIu32 "  %8" PRIu64 "  %7.1f kB/s each way\n",
               s, frames, bad, biterr, kbps);
        tot_frames += frames;
        tot_bad += bad;
        tot_bits += bits;
        tot_bit_errs += biterr;
    }
    printf("\n  Total: %" PRIu64 " frames, %" PRIu64 " bad, %" PRIu64 " bit errors in %" PRIu64 " bits checked\n",
           tot_frames, tot_bad, tot_bit_errs, tot_bits);
    if (tot_bad == 0 && tot_bits > 0) {
        printf("  No errors: bit error rate below ~%.1e (MOSI direction; MISO is CRC-checked)\n",
               1.0 / (double)tot_bits);
    }
    test_result_t r = tot_bad ? RES_FAIL : RES_PASS;
    printf("  Stress: %s\n", test_result_str(r));
    return r;
}

/* ------------------------------------------------------------------------ */
/* all                                                                       */

test_result_t test_all(void)
{
    int64_t t0 = esp_timer_get_time();
    test_result_t r_pins = test_pins();
    test_result_t r_scan = test_scan();
    test_result_t r_iso = test_isolation();
    test_result_t r_sweep = test_sweep(0, CONFIG_STP_SWEEP_FRAMES,
                                       (uint32_t)CONFIG_STP_SWEEP_MAX_MHZ * 1000000u,
                                       CONFIG_STP_FRAME_LEN);

    int found = 0;
    for (int x = 0; x < NUM_XCVR; x++) {
        found += s_x[x].present;
    }

    banner("SUMMARY - main SPI bus (bus 1)");
    printf("  [1] Pin / short test ...... %s\n", test_result_str(r_pins));
    printf("  [2] Transceivers found .... %d/%d  (", found, NUM_XCVR);
    for (int x = 0; x < NUM_XCVR; x++) {
        printf("%sCS%d:%s", x ? " " : "", x + 1, s_x[x].present ? "yes" : "no");
    }
    printf(")  %s\n", test_result_str(r_scan));
    printf("  [3] CS isolation .......... %s\n", test_result_str(r_iso));
    printf("  [4] Max clean clock ....... ");
    for (int x = 0; x < NUM_XCVR; x++) {
        if (s_x[x].swept) {
            printf("CS%d %.2f MHz  ", x + 1, mhz(s_x[x].max_clean_hz));
        }
    }
    printf(" %s\n", test_result_str(r_sweep));

    test_result_t overall = worst(worst(r_pins, r_scan), worst(r_iso, r_sweep));
    printf("\n  OVERALL: %s   (%.1f s)\n", test_result_str(overall),
           (esp_timer_get_time() - t0) / 1e6);
    printf("  Type `help` for individual tests (gap, stress, sweep ...).\n");
    return overall;
}

/* ------------------------------------------------------------------------ */

void tests_print_info(void)
{
    esp_chip_info_t ci;
    esp_chip_info(&ci);
    banner("Multi_Ant V1.1 master - main SPI bus test firmware");
    printf("  Firmware v%u, ESP-IDF %s, chip rev v%d.%d, %d cores\n",
           STP_FW_VERSION, esp_get_idf_version(), ci.revision / 100, ci.revision % 100, ci.cores);
    printf("  Bus 1 (SPI2/FSPI, IO-MUX pins): MOSI1=GPIO%d SCLK1=GPIO%d MISO1=GPIO%d, SPI mode %d\n",
           PIN_MOSI1, PIN_SCLK1, PIN_MISO1, CONFIG_STP_SPI_MODE);
    printf("  CS1..CS4 = GPIO%d, GPIO%d, GPIO%d, GPIO%d -> Transceiver-1..4\n",
           PIN_CS1, PIN_CS2, PIN_CS3, PIN_CS4);
    printf("  LEDs: DEBUG1=GPIO%d (activity)  DEBUG2=GPIO%d (result)  Button: USER_IN=GPIO%d\n",
           PIN_LED_DEBUG1, PIN_LED_DEBUG2, PIN_USER_IN);
    printf("  Default frame %d bytes, sweep %d frames/step up to %d MHz, target %d MHz\n",
           CONFIG_STP_FRAME_LEN, CONFIG_STP_SWEEP_FRAMES, CONFIG_STP_SWEEP_MAX_MHZ,
           CONFIG_STP_REQUIRED_MHZ);
}
