/*
 * bus.h - low-level access to the main SPI bus for the test firmware.
 * Written with AI assistance (Claude).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "spi_test_protocol.h"

#define PATTERN_ROTATE  (-1)
#define NUM_PATTERNS    7

/* Result of one burst of frames to one transceiver. */
typedef struct {
    uint32_t frames;        /* replies checked (= frames requested) */
    uint32_t ok;            /* reply valid and echo identical */
    uint32_t no_resp;       /* reply header all 0x00 or all 0xFF: nobody drove MISO */
    uint32_t miso_err;      /* reply corrupted (CRC/magic/length) -> MISO direction */
    uint32_t seq_err;       /* reply valid but echoes the wrong frame -> slave missed one */
    uint32_t mosi_err;      /* reply valid, but what the slave received differs -> MOSI direction */
    uint64_t bit_errs;      /* differing bits found in echoes */
    uint64_t bits_checked;
    uint32_t slave_crc_err; /* increase in the slave's own CRC error counter */
    uint8_t  first_hdr_byte;/* first MISO byte of the last reply (for diagnosis) */
    bool     info_valid;
    stp_slave_info_t first_info;
    stp_slave_info_t last_info;
    int64_t  elapsed_us;
    int      actual_khz;
} burst_stats_t;

esp_err_t bus_init(void);
void      bus_deinit(void);
bool      bus_is_init(void);

/* Send nframes+1 frames of `len` bytes to transceiver `x` (0..3) at `hz`,
 * waiting gap_us between frames, and check the nframes replies that echo them.
 * first_cmd is put in the first frame (STP_CMD_DATA or STP_CMD_RESET_STATS). */
esp_err_t bus_burst(int x, uint32_t hz, size_t len, uint32_t nframes,
                    uint32_t gap_us, int pattern, uint8_t first_cmd,
                    burst_stats_t *st);

/* Gap that comfortably covers the transceiver's turnaround for a frame size. */
uint32_t  bus_default_gap_us(size_t len);

const char *bus_pattern_name(int pattern);
