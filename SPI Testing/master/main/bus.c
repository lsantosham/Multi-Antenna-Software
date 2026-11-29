/*
 * bus.c - main SPI bus driver wrapper and the frame/echo checker.
 * Written with AI assistance (Claude).
 */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "esp_check.h"
#include "sdkconfig.h"
#include "board.h"
#include "bus.h"

static const char *TAG = "bus";

const int g_cs_pins[NUM_XCVR] = { PIN_CS1, PIN_CS2, PIN_CS3, PIN_CS4 };

static bool s_init;
static spi_device_handle_t s_dev[NUM_XCVR];
static uint32_t s_dev_hz[NUM_XCVR];
static uint8_t *s_tx[2];
static uint8_t *s_rx;
static uint32_t s_seq = 1;

#define INIT_HZ 1000000u

static const char *const s_pattern_names[NUM_PATTERNS] = {
    "0x00", "0xFF", "0xAA", "0x55", "walking-1", "counter", "pseudo-random",
};

const char *bus_pattern_name(int pattern)
{
    if (pattern < 0) {
        return "rotating";
    }
    return s_pattern_names[pattern % NUM_PATTERNS];
}

uint32_t bus_default_gap_us(size_t len)
{
    /* The slave CRCs the frame it got, copies it and CRCs its reply before it
     * can re-arm. ~100 us fixed + ~0.25 us/byte leaves a wide margin at
     * 240 MHz; use the `gap` command to measure the real minimum. */
    return 100 + (uint32_t)(len / 4);
}

static esp_err_t add_dev(int x, uint32_t hz)
{
    spi_device_interface_config_t dc = {
        .mode = CONFIG_STP_SPI_MODE,
        .clock_speed_hz = (int)hz,
        .spics_io_num = g_cs_pins[x],
        .queue_size = 1,
        .cs_ena_posttrans = 2,
        /* Allow full-duplex reads above the driver's conservative limit:
         * finding where reads start failing is the point of this test. */
        .flags = SPI_DEVICE_NO_DUMMY,
    };
    esp_err_t err = spi_bus_add_device(BUS1_HOST, &dc, &s_dev[x]);
    if (err == ESP_OK) {
        s_dev_hz[x] = hz;
    } else {
        s_dev[x] = NULL;
    }
    return err;
}

static esp_err_t get_dev(int x, uint32_t hz, spi_device_handle_t *out)
{
    if (s_dev[x] == NULL || s_dev_hz[x] != hz) {
        if (s_dev[x]) {
            spi_bus_remove_device(s_dev[x]);
            s_dev[x] = NULL;
        }
        ESP_RETURN_ON_ERROR(add_dev(x, hz), TAG, "add device CS%d @ %u Hz", x + 1, (unsigned)hz);
    }
    *out = s_dev[x];
    return ESP_OK;
}

esp_err_t bus_init(void)
{
    if (s_init) {
        return ESP_OK;
    }
    if (!s_rx) {
        s_tx[0] = heap_caps_aligned_calloc(4, 1, STP_MAX_FRAME, MALLOC_CAP_DMA);
        s_tx[1] = heap_caps_aligned_calloc(4, 1, STP_MAX_FRAME, MALLOC_CAP_DMA);
        s_rx    = heap_caps_aligned_calloc(4, 1, STP_MAX_FRAME, MALLOC_CAP_DMA);
        ESP_RETURN_ON_FALSE(s_tx[0] && s_tx[1] && s_rx, ESP_ERR_NO_MEM, TAG, "DMA buffers");
    }

    spi_bus_config_t bc = {
        .mosi_io_num = PIN_MOSI1,
        .miso_io_num = PIN_MISO1,
        .sclk_io_num = PIN_SCLK1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = STP_MAX_FRAME,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(BUS1_HOST, &bc, SPI_DMA_CH_AUTO), TAG, "bus init");

    /* Register all four chip selects straight away so every CS line is
     * actively driven high (deselected) from here on. */
    for (int x = 0; x < NUM_XCVR; x++) {
        esp_err_t err = add_dev(x, INIT_HZ);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "CS%d: %s", x + 1, esp_err_to_name(err));
            bus_deinit();
            return err;
        }
    }
    s_init = true;
    return ESP_OK;
}

void bus_deinit(void)
{
    for (int x = 0; x < NUM_XCVR; x++) {
        if (s_dev[x]) {
            spi_bus_remove_device(s_dev[x]);
            s_dev[x] = NULL;
        }
    }
    spi_bus_free(BUS1_HOST);
    s_init = false;
}

bool bus_is_init(void)
{
    return s_init;
}

static void fill_pattern(uint8_t *p, size_t n, int pat, uint32_t seq)
{
    switch (pat) {
    case 0: memset(p, 0x00, n); break;
    case 1: memset(p, 0xFF, n); break;
    case 2: memset(p, 0xAA, n); break;
    case 3: memset(p, 0x55, n); break;
    case 4:
        for (size_t i = 0; i < n; i++) {
            p[i] = (uint8_t)(1u << ((i + seq) & 7));
        }
        break;
    case 5:
        for (size_t i = 0; i < n; i++) {
            p[i] = (uint8_t)(i + seq);
        }
        break;
    default: {
        uint32_t s = seq * 2654435761u | 1u;   /* xorshift32 */
        for (size_t i = 0; i < n; i++) {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            p[i] = (uint8_t)s;
        }
        break;
    }
    }
}

static void build_frame(uint8_t *buf, size_t len, uint32_t seq, uint8_t cmd, int pat)
{
    stp_header_t h = {
        .magic = STP_MAGIC_MASTER,
        .version = STP_VERSION,
        .cmd = cmd,
        .seq = seq,
        .len = (uint16_t)len,
        .reserved = 0,
        .crc = 0,
    };
    memcpy(buf, &h, sizeof(h));
    fill_pattern(buf + STP_HDR_SIZE, len - STP_HDR_SIZE, pat, seq);
    uint32_t crc = stp_frame_crc(buf, len);
    memcpy(buf + offsetof(stp_header_t, crc), &crc, sizeof(crc));
}

static uint32_t bit_diff(const uint8_t *a, const uint8_t *b, size_t n)
{
    uint32_t d = 0;
    for (size_t i = 0; i < n; i++) {
        d += (uint32_t)__builtin_popcount((unsigned)(a[i] ^ b[i]));
    }
    return d;
}

static void check_reply(const uint8_t *rx, size_t len, const uint8_t *sent,
                        uint32_t sent_seq, burst_stats_t *st)
{
    st->frames++;
    st->first_hdr_byte = rx[0];

    bool all00 = true, allff = true;
    for (size_t i = 0; i < STP_HDR_SIZE; i++) {
        all00 &= (rx[i] == 0x00);
        allff &= (rx[i] == 0xFF);
    }
    if (all00 || allff) {
        st->no_resp++;
        return;
    }

    stp_header_t h;
    memcpy(&h, rx, sizeof(h));
    if (h.magic != STP_MAGIC_SLAVE || h.version != STP_VERSION ||
        h.len != len || stp_frame_crc(rx, len) != h.crc) {
        st->miso_err++;
        return;
    }

    stp_slave_info_t info;
    memcpy(&info, rx + STP_HDR_SIZE, sizeof(info));
    if (!st->info_valid) {
        st->first_info = info;
        st->info_valid = true;
    }
    st->last_info = info;

    if (!(h.cmd & STP_FLAG_ECHO_VALID)) {
        st->seq_err++;              /* slave hasn't received anything yet */
        return;
    }
    bool slave_crc_ok = (h.cmd & STP_FLAG_PREV_CRC_OK) != 0;

    if (h.seq != sent_seq && slave_crc_ok) {
        /* The slave holds a different, intact frame: it missed ours
         * (it wasn't re-armed in time). */
        st->seq_err++;
        return;
    }

    /* Either the right frame, or a corrupted one (possibly with a corrupted
     * seq field). Compare what the slave received with what we sent. */
    size_t el = STP_ECHO_LEN(len);
    uint32_t d = bit_diff(rx + STP_REPLY_ECHO_OFF, sent + STP_HDR_SIZE, el);
    st->bits_checked += (uint64_t)el * 8;
    st->bit_errs += d;
    if (d || !slave_crc_ok) {
        /* !slave_crc_ok with d == 0: the corruption was in the header or the
         * last 32 bytes, which aren't echoed. Still a MOSI-direction error. */
        st->mosi_err++;
    } else {
        st->ok++;
    }
}

esp_err_t bus_burst(int x, uint32_t hz, size_t len, uint32_t nframes,
                    uint32_t gap_us, int pattern, uint8_t first_cmd,
                    burst_stats_t *st)
{
    memset(st, 0, sizeof(*st));
    ESP_RETURN_ON_FALSE(s_init, ESP_ERR_INVALID_STATE, TAG, "bus not initialised");
    ESP_RETURN_ON_FALSE(x >= 0 && x < NUM_XCVR, ESP_ERR_INVALID_ARG, TAG, "bad transceiver");

    len &= ~(size_t)3;
    if (len < STP_MIN_FRAME) {
        len = STP_MIN_FRAME;
    }
    if (len > STP_MAX_FRAME) {
        len = STP_MAX_FRAME;
    }

    spi_device_handle_t dev;
    ESP_RETURN_ON_ERROR(get_dev(x, hz, &dev), TAG, "device");
    int khz = 0;
    spi_device_get_actual_freq(dev, &khz);
    st->actual_khz = khz;

    ESP_RETURN_ON_ERROR(spi_device_acquire_bus(dev, portMAX_DELAY), TAG, "acquire");

    int cur = 0;
    uint32_t prev_seq = 0;
    esp_err_t err = ESP_OK;
    int64_t t0 = esp_timer_get_time();

    for (uint32_t i = 0; i <= nframes; i++) {
        uint32_t seq = s_seq++;
        int pat = (pattern < 0) ? (int)(seq % NUM_PATTERNS) : pattern;
        build_frame(s_tx[cur], len, seq, (i == 0) ? first_cmd : STP_CMD_DATA, pat);

        spi_transaction_t t = {
            .length = len * 8,
            .tx_buffer = s_tx[cur],
            .rx_buffer = s_rx,
        };
        err = spi_device_polling_transmit(dev, &t);
        if (err != ESP_OK) {
            break;
        }
        if (i > 0) {
            check_reply(s_rx, len, s_tx[cur ^ 1], prev_seq, st);
        }
        prev_seq = seq;
        cur ^= 1;

        if (gap_us) {
            esp_rom_delay_us(gap_us);
        }
        /* Let the idle task run now and then so the task watchdog stays quiet
         * during long bursts. */
        if ((i & 255) == 255) {
            spi_device_release_bus(dev);
            vTaskDelay(1);
            spi_device_acquire_bus(dev, portMAX_DELAY);
        }
    }

    st->elapsed_us = esp_timer_get_time() - t0;
    spi_device_release_bus(dev);

    /* Errors on the very first frame aren't in this delta, but the echo check
     * of that frame (in the first reply) still catches them. */
    if (st->info_valid) {
        st->slave_crc_err = st->last_info.rx_crc_err - st->first_info.rx_crc_err;
    }
    return err;
}
