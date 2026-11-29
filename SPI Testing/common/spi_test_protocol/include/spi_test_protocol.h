/*
 * spi_test_protocol.h - frame format shared by the Multi_Ant master and the
 * four transceiver ESP32-S3s for the main-SPI-bus bring-up test.
 *
 * Written with AI assistance (Claude). Review before relying on it.
 *
 * Every transaction is full duplex and a multiple of 4 bytes long
 * (required by the ESP32-S3 SPI slave when DMA is used).
 *
 *   Master -> transceiver (MOSI), length L:
 *     [ stp_header_t (16 B) | test pattern (L-16 B) ]
 *
 *   Transceiver -> master (MISO), same transaction, length L:
 *     [ stp_header_t (16 B) | stp_slave_info_t (32 B) | echo (L-48 B) ]
 *
 * The slave can only prepare its reply *before* the master clocks it, so the
 * reply to transaction k describes transaction k-1:
 *   - header.seq  = seq of the master frame it is echoing
 *   - echo        = bytes [16 .. L-32) of that master frame, exactly as the
 *                   slave received them (even if they were corrupted)
 *
 * That lets the master tell the two data directions apart:
 *   - reply CRC bad                -> MISO problem (transceiver -> master)
 *   - reply CRC good, echo differs -> MOSI problem (master -> transceiver)
 *   - reply CRC good, wrong seq    -> the slave missed a frame (gap too short)
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "esp_rom_crc.h"

#ifdef __cplusplus
extern "C" {
#endif

#define STP_VERSION         1u
#define STP_FW_VERSION      1u

#define STP_MAGIC_MASTER    0xA55Au
#define STP_MAGIC_SLAVE     0x5AA5u

#define STP_MIN_FRAME       64u     /* bytes */
#define STP_MAX_FRAME       4096u   /* bytes, must be a multiple of 4 */

/* master -> slave commands (header.cmd) */
#define STP_CMD_DATA        0x01u
#define STP_CMD_RESET_STATS 0x02u

/* slave -> master status flags (header.cmd in a reply) */
#define STP_FLAG_PREV_CRC_OK    0x01u  /* echoed frame passed the slave's CRC check */
#define STP_FLAG_ECHO_VALID     0x02u  /* reply contains an echo of a real frame */

typedef struct __attribute__((packed)) {
    uint16_t magic;     /* STP_MAGIC_MASTER or STP_MAGIC_SLAVE */
    uint8_t  version;   /* STP_VERSION */
    uint8_t  cmd;       /* master: command; slave: STP_FLAG_* */
    uint32_t seq;       /* master: frame sequence; slave: seq being echoed */
    uint16_t len;       /* total frame length in bytes */
    uint16_t reserved;
    uint32_t crc;       /* CRC-32 over the whole frame with this field = 0 */
} stp_header_t;

typedef struct __attribute__((packed)) {
    uint8_t  mac[6];        /* transceiver Wi-Fi STA MAC (unique per chip) */
    uint8_t  node_id;       /* CONFIG_XCVR_NODE_ID, 0 = not set */
    uint8_t  fw_version;    /* STP_FW_VERSION */
    uint32_t rx_frames;     /* every CS-low transaction seen */
    uint32_t rx_good;       /* frames with valid magic, length and CRC */
    uint32_t rx_crc_err;    /* frames whose CRC failed */
    uint32_t rx_bad_magic;  /* frames with wrong magic/version */
    uint32_t rx_len_err;    /* length not a multiple of 4 / disagrees with header */
    uint32_t uptime_ms;
} stp_slave_info_t;

_Static_assert(sizeof(stp_header_t) == 16, "header must be 16 bytes");
_Static_assert(sizeof(stp_slave_info_t) == 32, "slave info must be 32 bytes");
_Static_assert(STP_MAX_FRAME % 4 == 0, "frame size must be a multiple of 4");

#define STP_HDR_SIZE         (sizeof(stp_header_t))
#define STP_REPLY_ECHO_OFF   (sizeof(stp_header_t) + sizeof(stp_slave_info_t))  /* 48 */
#define STP_ECHO_LEN(L)      ((L) - STP_REPLY_ECHO_OFF)

/* CRC-32 of a frame, computed with header.crc treated as zero. */
static inline uint32_t stp_frame_crc(const uint8_t *frame, size_t len)
{
    stp_header_t h;
    memcpy(&h, frame, sizeof(h));
    h.crc = 0;
    uint32_t crc = esp_rom_crc32_le(0, (const uint8_t *)&h, sizeof(h));
    if (len > sizeof(h)) {
        crc = esp_rom_crc32_le(crc, frame + sizeof(h), len - sizeof(h));
    }
    return crc;
}

#ifdef __cplusplus
}
#endif
