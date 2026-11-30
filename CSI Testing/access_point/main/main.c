/*
 * CSI test access point - runs on a separate ESP32-S3 dev board.
 *
 * Written with AI assistance (Claude). Review before relying on it.
 *
 * - Runs an open SoftAP (SSID CONFIG_CSIT_AP_SSID) on CONFIG_CSIT_CHANNEL so
 *   it is a normal, visible access point.
 * - Broadcasts CONFIG_CSIT_RATE_HZ numbered test packets per second over
 *   ESP-NOW from the STA interface, which is given the fixed MAC
 *   CSIT_SENDER_MAC. Using the STA interface (which never beacons or
 *   connects) means the 802.11 sequence numbers of these frames also count
 *   up by exactly one per test packet.
 * - Packets go out at HT20 MCS0 (6.5 Mb/s, OFDM). 802.11b frames such as the
 *   SoftAP's 1 Mb/s beacons do not produce CSI on the ESP32-S3.
 *
 * Prints how many packets went out once per second.
 */
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "sdkconfig.h"
#include "csi_test_protocol.h"

static const uint8_t SENDER_MAC[6] = CSIT_SENDER_MAC_INIT;
static const uint8_t BCAST[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };

static TaskHandle_t s_tx_task;
static volatile uint32_t s_sent_ok, s_sent_fail, s_queue_fail;

static void send_cb(const esp_now_send_info_t *tx_info, esp_now_send_status_t status)
{
    (void)tx_info;
    if (status == ESP_NOW_SEND_SUCCESS) {
        s_sent_ok++;
    } else {
        s_sent_fail++;
    }
}

static void tick_cb(void *arg)
{
    (void)arg;
    xTaskNotifyGive(s_tx_task);
}

static void tx_task(void *arg)
{
    (void)arg;
    csit_packet_t p = {
        .magic = CSIT_MAGIC,
        .version = CSIT_VERSION,
        .channel = CONFIG_CSIT_CHANNEL,
        .rate_hz = CONFIG_CSIT_RATE_HZ,
        .seq = 0,
    };
    memset(p.pad, 0xA5, sizeof(p.pad));

    for (;;) {
        ulTaskNotifyTake(pdFALSE, portMAX_DELAY);   /* one packet per timer tick */
        p.tx_time_us = (uint64_t)esp_timer_get_time();
        if (esp_now_send(BCAST, (const uint8_t *)&p, sizeof(p)) != ESP_OK) {
            s_queue_fail++;     /* ESP-NOW tx queue full: packet not sent */
        }
        p.seq++;                /* advance even on failure so receivers see the gap */
    }
}

static void wifi_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
#if CONFIG_CSIT_AP_SOFTAP
    esp_netif_create_default_wifi_ap();
#endif

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
#if CONFIG_CSIT_AP_SOFTAP
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    wifi_config_t ap = {
        .ap = {
            .ssid = CONFIG_CSIT_AP_SSID,
            .ssid_len = strlen(CONFIG_CSIT_AP_SSID),
            .channel = CONFIG_CSIT_CHANNEL,
            .authmode = WIFI_AUTH_OPEN,
            .max_connection = 4,
            .beacon_interval = 100,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW20));
#else
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
#endif
    /* The MAC can only be changed while the interface is stopped. */
    ESP_ERROR_CHECK(esp_wifi_set_mac(WIFI_IF_STA, SENDER_MAC));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_channel(CONFIG_CSIT_CHANNEL, WIFI_SECOND_CHAN_NONE));
}

static void espnow_init(void)
{
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(send_cb));
    esp_now_peer_info_t peer = {
        .channel = CONFIG_CSIT_CHANNEL,
        .ifidx = WIFI_IF_STA,
        .encrypt = false,
    };
    memcpy(peer.peer_addr, BCAST, 6);
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));

    esp_now_rate_config_t rate = {
        .phymode = WIFI_PHY_MODE_HT20,
        .rate = WIFI_PHY_RATE_MCS0_LGI,
        .ersu = false,
        .dcm = false,
    };
    ESP_ERROR_CHECK(esp_now_set_peer_rate_config(BCAST, &rate));
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    wifi_init();
    espnow_init();

    printf("\n=== Multi_Ant CSI test access point v%u ===\n", CSIT_FW_VERSION);
    printf("Channel %d (HT20), %d test packets/s at MCS0, sender MAC "
           "%02x:%02x:%02x:%02x:%02x:%02x\n",
           CONFIG_CSIT_CHANNEL, CONFIG_CSIT_RATE_HZ,
           SENDER_MAC[0], SENDER_MAC[1], SENDER_MAC[2],
           SENDER_MAC[3], SENDER_MAC[4], SENDER_MAC[5]);
#if CONFIG_CSIT_AP_SOFTAP
    printf("SoftAP \"%s\" (open) is up on the same channel\n", CONFIG_CSIT_AP_SSID);
#endif

    xTaskCreatePinnedToCore(tx_task, "csi_tx", 4096, NULL, configMAX_PRIORITIES - 3,
                            &s_tx_task, 1);
    const esp_timer_create_args_t targs = { .callback = tick_cb, .name = "csi_tick" };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&targs, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, 1000000ULL / CONFIG_CSIT_RATE_HZ));

    uint32_t last_ok = 0;
    for (uint32_t sec = 1;; sec++) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        uint32_t ok = s_sent_ok;
        printf("[%5" PRIu32 " s] sent %4" PRIu32 " pkt/s   total %" PRIu32
               "   tx-fail %" PRIu32 "   queue-full %" PRIu32 "\n",
               sec, ok - last_ok, ok, s_sent_fail, s_queue_fail);
        last_ok = ok;
    }
}
