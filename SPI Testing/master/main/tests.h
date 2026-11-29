/*
 * tests.h - main SPI bus tests run from the master.
 * Written with AI assistance (Claude).
 */
#pragma once

#include <stdint.h>
#include <stddef.h>

typedef enum {
    RES_SKIP = 0,
    RES_PASS,
    RES_WARN,
    RES_FAIL,
} test_result_t;

const char *test_result_str(test_result_t r);

/* 1. Static check of the bus nets with the SPI peripheral released:
 *    idle level of each net and pin-to-pin shorts. */
test_result_t test_pins(void);

/* 2. Which transceivers answer on CS1..CS4 (1 MHz, 64-byte frames). */
test_result_t test_scan(void);

/* 3. Traffic on CSn must only reach transceiver n. Needs a scan first. */
test_result_t test_isolation(void);

/* 4. Clock sweep: error counts per transceiver per frequency.
 *    mask selects transceivers (bit0 = CS1); 0 = all that answered the scan. */
test_result_t test_sweep(uint32_t mask, uint32_t frames, uint32_t max_hz, size_t len);

/* 5. Shortest gap between frames the transceiver keeps up with. */
test_result_t test_gap(int x, uint32_t hz, size_t len);

/* 6. Continuous traffic to one transceiver, printing once per second. */
test_result_t test_stress(int x, uint32_t hz, uint32_t seconds, size_t len);

/* Everything above (except gap/stress) in order, with a summary. */
test_result_t test_all(void);

void tests_print_info(void);
