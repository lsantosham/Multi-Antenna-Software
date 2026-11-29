/*
 * leds.h - DEBUG1/DEBUG2 status LEDs on the master.
 * Written with AI assistance (Claude).
 *
 * DEBUG1 (GPIO1): 1 Hz blink = idle, fast flicker = test running
 * DEBUG2 (GPIO2): off = no result yet
 *                 solid on = last full test passed with all 4 transceivers
 *                 slow 1 Hz blink = passed, but with warnings (e.g. < 4 transceivers)
 *                 fast 5 Hz blink = last full test failed
 */
#pragma once

#include <stdbool.h>

typedef enum {
    LED_RESULT_NONE,
    LED_RESULT_PASS,
    LED_RESULT_WARN,
    LED_RESULT_FAIL,
} led_result_t;

void leds_init(void);
void leds_set_running(bool running);
void leds_set_result(led_result_t r);
