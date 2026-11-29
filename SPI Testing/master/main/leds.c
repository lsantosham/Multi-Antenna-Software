/*
 * leds.c - DEBUG1/DEBUG2 status LEDs on the master.
 * Written with AI assistance (Claude).
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "board.h"
#include "leds.h"

static volatile bool s_running;
static volatile led_result_t s_result = LED_RESULT_NONE;

static void led_task(void *arg)
{
    (void)arg;
    uint32_t tick = 0;   /* 20 ms per tick */
    for (;;) {
        bool d1 = s_running ? ((tick / 2) & 1) : ((tick / 25) & 1);
        bool d2;
        switch (s_result) {
        case LED_RESULT_PASS: d2 = true; break;
        case LED_RESULT_WARN: d2 = (tick / 25) & 1; break;
        case LED_RESULT_FAIL: d2 = (tick / 5) & 1; break;
        default:              d2 = false; break;
        }
        gpio_set_level(PIN_LED_DEBUG1, d1);
        gpio_set_level(PIN_LED_DEBUG2, d2);
        tick++;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void leds_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_LED_DEBUG1) | (1ULL << PIN_LED_DEBUG2),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    xTaskCreate(led_task, "leds", 2048, NULL, 2, NULL);
}

void leds_set_running(bool running)
{
    s_running = running;
}

void leds_set_result(led_result_t r)
{
    s_result = r;
}
