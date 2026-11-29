/*
 * Multi_Ant V1.1 - transceiver firmware for the main-SPI-bus test.
 *
 * Flash this onto each of the four transceiver ESP32-S3s (U4 on the
 * Transceiver-1..4 sheets). It turns the transceiver into an SPI slave that
 * echoes every frame the master sends and reports its own counters, so the
 * master firmware can measure the bus in both directions.
 *
 * Written with AI assistance (Claude). Review before relying on it.
 *
 * Transceiver pin map (from transceiver.kicad_sch, U4):
 *   CS   GPIO10   MOSI GPIO11   SCLK GPIO12   MISO GPIO13   (FSPI IO-MUX pins)
 *   DEBUG1 LED GPIO8   DEBUG2 LED GPIO9   (active high through 1k)
 *   USB-Serial/JTAG on GPIO19/20 (console + flashing)
 *
 * LEDs:
 *   DEBUG1  slow 1 Hz blink = alive, no SPI traffic in the last second
 *           fast flicker    = receiving good frames
 *   DEBUG2  lit for 250 ms after any bad frame (CRC/magic/length error)
 */
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/spi_slave.h"
#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_mac.h"
#include "esp_log.h"
#include "esp_err.h"
#include "sdkconfig.h"
#include "spi_test_protocol.h"

#define PIN_CS      10
#define PIN_MOSI    11
#define PIN_SCLK    12
#define PIN_MISO    13
#define PIN_LED1    8   /* DEBUG1 */
#define PIN_LED2    9   /* DEBUG2 */

#define SLAVE_HOST  SPI2_HOST

static const char *TAG = "xcvr";

static uint8_t *s_rx;   /* DMA buffers, STP_MAX_FRAME bytes each */
static uint8_t *s_tx;

/* Written only by the SPI task; read by the LED/log task. */
static stp_slave_info_t s_info;
static volatile uint32_t s_last_good_ms;
static volatile uint32_t s_last_bad_ms;

static inline uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void build_reply(const uint8_t *rx, size_t rx_len, uint8_t flags)
{
    /* The reply is as long as the frame we just received, rounded down to a
     * multiple of 4 and clamped to the valid range. The master normally sends
     * the same length again, so it gets the whole reply. */
    size_t L = rx_len & ~(size_t)3;
    if (L < STP_MIN_FRAME) {
        L = STP_MIN_FRAME;
    }
    if (L > STP_MAX_FRAME) {
        L = STP_MAX_FRAME;
    }

    stp_header_t h = {
        .magic = STP_MAGIC_SLAVE,
        .version = STP_VERSION,
        .cmd = flags,
        .seq = 0xFFFFFFFFu,
        .len = (uint16_t)L,
        .reserved = 0,
        .crc = 0,
    };
    if (rx_len >= STP_HDR_SIZE) {
        stp_header_t rh;
        memcpy(&rh, rx, sizeof(rh));
        h.seq = rh.seq;
    }

    s_info.uptime_ms = now_ms();
    memcpy(s_tx, &h, sizeof(h));
    memcpy(s_tx + STP_HDR_SIZE, &s_info, sizeof(s_info));

    /* Echo what we actually received (bytes 16..L-32 of the master frame).
     * Bytes past rx_len are zero-filled so the master never sees stale data. */
    size_t echo_len = STP_ECHO_LEN(L);
    size_t avail = (rx_len > STP_HDR_SIZE) ? rx_len - STP_HDR_SIZE : 0;
    size_t n = avail < echo_len ? avail : echo_len;
    if (n) {
        memcpy(s_tx + STP_REPLY_ECHO_OFF, rx + STP_HDR_SIZE, n);
    }
    if (n < echo_len) {
        memset(s_tx + STP_REPLY_ECHO_OFF + n, 0, echo_len - n);
    }

    uint32_t crc = stp_frame_crc(s_tx, L);
    memcpy(s_tx + offsetof(stp_header_t, crc), &crc, sizeof(crc));
}

static void handle_frame(size_t n)
{
    uint8_t flags = STP_FLAG_ECHO_VALID;
    bool reset = false;

    s_info.rx_frames++;

    if (n < STP_HDR_SIZE || (n % 4) != 0) {
        s_info.rx_len_err++;
        s_last_bad_ms = now_ms();
    } else {
        stp_header_t h;
        memcpy(&h, s_rx, sizeof(h));
        if (h.magic != STP_MAGIC_MASTER || h.version != STP_VERSION) {
            s_info.rx_bad_magic++;
            s_last_bad_ms = now_ms();
        } else if (h.len != n) {
            s_info.rx_len_err++;
            s_last_bad_ms = now_ms();
        } else if (stp_frame_crc(s_rx, n) != h.crc) {
            s_info.rx_crc_err++;
            s_last_bad_ms = now_ms();
        } else {
            s_info.rx_good++;
            s_last_good_ms = now_ms();
            flags |= STP_FLAG_PREV_CRC_OK;
            reset = (h.cmd == STP_CMD_RESET_STATS);
        }
    }

    if (reset) {
        s_info.rx_frames = 0;
        s_info.rx_good = 0;
        s_info.rx_crc_err = 0;
        s_info.rx_bad_magic = 0;
        s_info.rx_len_err = 0;
    }

    build_reply(s_rx, n, flags);
}

static void spi_slave_task(void *arg)
{
    (void)arg;

    spi_bus_config_t bus = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = STP_MAX_FRAME,
    };
    spi_slave_interface_config_t slv = {
        .spics_io_num = PIN_CS,
        .flags = 0,
        .queue_size = 1,
        .mode = CONFIG_STP_SPI_MODE,
    };

    /* The SPI ISR is registered on the core that calls initialize, so this
     * task (pinned to core 1) and its ISR share a core. */
    ESP_ERROR_CHECK(spi_slave_initialize(SLAVE_HOST, &bus, &slv, SPI_DMA_CH_AUTO));

    /* No internal pulls on the shared bus nets. The master drives CS/SCLK/MOSI
     * push-pull, and its pin test looks for nets that are "held" by something,
     * so four transceivers each adding a weak pull would hide real faults. */
    const int bus_pins[] = { PIN_CS, PIN_SCLK, PIN_MOSI, PIN_MISO };
    for (size_t i = 0; i < sizeof(bus_pins) / sizeof(bus_pins[0]); i++) {
        gpio_set_pull_mode(bus_pins[i], GPIO_FLOATING);
    }

    ESP_LOGI(TAG, "SPI slave ready on CS=%d MOSI=%d SCLK=%d MISO=%d, mode %d",
             PIN_CS, PIN_MOSI, PIN_SCLK, PIN_MISO, CONFIG_STP_SPI_MODE);

    /* Something valid to send before the first frame arrives. */
    build_reply(s_rx, 0, 0);

    spi_slave_transaction_t t;
    for (;;) {
        memset(&t, 0, sizeof(t));
        t.length = STP_MAX_FRAME * 8;
        t.tx_buffer = s_tx;
        t.rx_buffer = s_rx;
        esp_err_t err = spi_slave_transmit(SLAVE_HOST, &t, portMAX_DELAY);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "spi_slave_transmit: %s", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        handle_frame(t.trans_len / 8);
    }
}

static void led_task(void *arg)
{
    (void)arg;
    uint32_t last_log = 0;
    stp_slave_info_t last = {0};
    bool beat = false;
    uint32_t tick = 0;

    for (;;) {
        uint32_t t = now_ms();
        bool traffic = (t - s_last_good_ms) < 1000 && s_info.rx_good > 0;

        if (traffic) {
            beat = !beat;                       /* ~12 Hz flicker */
        } else if ((tick % 25) == 0) {
            beat = !beat;                       /* 1 Hz blink */
        }
        gpio_set_level(PIN_LED1, beat);
        gpio_set_level(PIN_LED2, (s_last_bad_ms != 0) && (t - s_last_bad_ms) < 250);

        if (t - last_log >= 5000) {
            last_log = t;
            stp_slave_info_t cur = s_info;  /* racy snapshot is fine for a log */
            if (memcmp(&cur.rx_frames, &last.rx_frames, 5 * sizeof(uint32_t)) != 0) {
                ESP_LOGI(TAG, "frames=%" PRIu32 " good=%" PRIu32 " crc_err=%" PRIu32
                         " bad_magic=%" PRIu32 " len_err=%" PRIu32,
                         cur.rx_frames, cur.rx_good, cur.rx_crc_err,
                         cur.rx_bad_magic, cur.rx_len_err);
                last = cur;
            }
        }
        tick++;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void app_main(void)
{
    gpio_config_t led = {
        .pin_bit_mask = (1ULL << PIN_LED1) | (1ULL << PIN_LED2),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&led));
    gpio_set_level(PIN_LED1, 1);
    gpio_set_level(PIN_LED2, 1);   /* both on briefly = firmware started */

    s_rx = heap_caps_aligned_calloc(4, 1, STP_MAX_FRAME, MALLOC_CAP_DMA);
    s_tx = heap_caps_aligned_calloc(4, 1, STP_MAX_FRAME, MALLOC_CAP_DMA);
    if (!s_rx || !s_tx) {
        ESP_LOGE(TAG, "DMA buffer allocation failed");
        abort();
    }

    memset(&s_info, 0, sizeof(s_info));
    ESP_ERROR_CHECK(esp_read_mac(s_info.mac, ESP_MAC_WIFI_STA));
    s_info.node_id = CONFIG_XCVR_NODE_ID;
    s_info.fw_version = STP_FW_VERSION;

    ESP_LOGI(TAG, "Multi_Ant transceiver SPI test firmware v%u", STP_FW_VERSION);
    ESP_LOGI(TAG, "MAC %02x:%02x:%02x:%02x:%02x:%02x  node id %d%s",
             s_info.mac[0], s_info.mac[1], s_info.mac[2],
             s_info.mac[3], s_info.mac[4], s_info.mac[5],
             CONFIG_XCVR_NODE_ID, CONFIG_XCVR_NODE_ID ? "" : " (not set)");

    vTaskDelay(pdMS_TO_TICKS(300));
    gpio_set_level(PIN_LED2, 0);

    xTaskCreatePinnedToCore(spi_slave_task, "spi_slave", 4096, NULL,
                            configMAX_PRIORITIES - 2, NULL, 1);
    xTaskCreatePinnedToCore(led_task, "led", 3072, NULL, 2, NULL, 0);
}
