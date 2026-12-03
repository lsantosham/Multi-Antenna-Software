/*
 * csi_link_protocol.h - how CSI records travel from a transceiver to the
 * master over the main SPI bus (Multi_Ant V1.1).
 *
 * Written with AI assistance (Claude). Review before relying on it.
 *
 * The master polls each transceiver in turn with one full-duplex transaction
 * of CSIL_FRAME_LEN bytes (no data-ready line on V1.1, so polling it is).
 *
 *   MOSI (master -> transceiver): csil_poll_t, rest of the frame zero.
 *   MISO (transceiver -> master): csil_reply_hdr_t | csil_status_t | records
 *
 * Every CSI capture a transceiver makes gets a record index (0, 1, 2, ...).
 * Each reply carries a run of consecutive records starting at `first_idx`.
 * Each poll carries `ack` = the next record index the master needs, i.e. it
 * confirms everything before it. A transceiver keeps records until they are
 * confirmed and resends from `ack` if the master missed a reply (go-back-N),
 * so a corrupted SPI frame costs a resend, not lost CSI. Records are only
 * lost if the master stops polling long enough for the transceiver's buffer
 * to fill; that is counted (ring_drops).
 *
 * Since v3 the master may put a csil_settings_t right after the poll (MOSI
 * offset 16) to change a transceiver's settings - for now its CSI scaling.
 * It has its own magic and CRC, so older transceivers simply ignore it.
 */
#pragma once

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CSIL_VERSION        1u      /* frame format: unchanged since v1 */
#define CSIL_FW_VERSION     3u      /* 2 = binary USB stream (master), 3 = CSI scale control */
#define CSIL_MAGIC_POLL     0xC51Au
#define CSIL_MAGIC_REPLY    0xC51Bu
#define CSIL_MAGIC_SETTINGS 0xC51Cu

/* CSI scaling, as one byte (settings block, status, and record flags).
 * The ESP32-S3 scales each packet's CSI by a power of two before handing it
 * over (wifi_csi_config_t.manu_scale = false). Near a boundary it flips
 * between two scales, so |H| jumps by exactly 2x from packet to packet.
 * manu_scale = true with a fixed `shift` stops that. */
#define CSIL_SCALE_KEEP     0x00u   /* settings: no request; status: unknown (older firmware) */
#define CSIL_SCALE_AUTO     0x40u   /* chip picks the scale per packet (ESP-IDF default) */
#define CSIL_SCALE_MANUAL   0x80u   /* | shift: fixed left shift of 0-15 bits */
#define CSIL_SCALE_SHIFT_MASK 0x0Fu

#define CSIL_POLL_ACK_VALID 0x01u   /* master is in sync; `ack` is meaningful */

typedef struct __attribute__((packed)) {
    uint16_t magic;         /* CSIL_MAGIC_POLL */
    uint8_t  version;
    uint8_t  flags;         /* CSIL_POLL_* */
    uint32_t poll_seq;      /* increments per poll (diagnostics only) */
    uint32_t ack;           /* next record index the master needs */
    uint32_t crc;           /* CRC-32 of these 16 bytes with crc = 0 */
} csil_poll_t;

typedef struct __attribute__((packed)) {
    uint16_t magic;         /* CSIL_MAGIC_REPLY */
    uint8_t  version;
    uint8_t  n_rec;         /* records in this reply */
    uint32_t boot_id;       /* random per transceiver boot: detects resets */
    uint32_t first_idx;     /* record index of the first record */
    uint16_t payload_len;   /* bytes of records after the status block */
    uint16_t reserved;
    uint32_t crc;           /* CRC-32 of header+status+payload with crc = 0 */
} csil_reply_hdr_t;

/* Optional, right after csil_poll_t in the MOSI frame (v3). */
typedef struct __attribute__((packed)) {
    uint16_t magic;         /* CSIL_MAGIC_SETTINGS */
    uint8_t  version;       /* 1 */
    uint8_t  csi_scale;     /* CSIL_SCALE_* the master wants; KEEP = leave as is */
    uint32_t reserved;
    uint32_t crc;           /* CRC-32 of these 12 bytes with crc = 0 */
} csil_settings_t;

/* The transceiver's own once-a-second CSI checks (same as CSI Testing),
 * plus its side of the link counters. Fixed-point to keep it compact. */
typedef struct __attribute__((packed)) {
    uint8_t  mac[6];
    uint8_t  node_id;       /* CONFIG_XCVR_NODE_ID, 0 = not set */
    uint8_t  fw_version;
    uint8_t  channel;
    uint8_t  verdict;       /* 0 PASS, 1 WARN, 2 FAIL (csi_verdict_t) */
    uint16_t ap_rate_hz;
    uint32_t window_id;     /* increments each time the checks below update */
    uint32_t expected;      /* AP packets in the last window */
    uint32_t received;      /* ... that gave CSI */
    int16_t  rssi_x10;
    int16_t  nf_x10;
    int16_t  null_db_x10;   /* INT16_MIN = not measured */
    int16_t  agree_db_x10;  /* INT16_MIN = not measured */
    uint16_t amp_cv_x10;    /* % x10 */
    uint16_t sat_x100;      /* % x100 */
    uint8_t  fmt_pct;
    uint8_t  csi_scale;     /* CSIL_SCALE_* in use (v3; 0 = unknown, older firmware) */
    uint32_t ring_drops;    /* captures lost because the buffer was full */
    uint32_t q_drops;       /* captures lost before processing */
    uint32_t polls_ok;      /* polls received intact */
    uint32_t polls_bad;     /* polls with bad magic/CRC */
    uint32_t resends;       /* times it went back and resent */
    uint32_t uptime_ms;
    char     reason[18];    /* short text for WARN/FAIL, NUL-padded */
} csil_status_t;

/* One CSI capture. Followed by `len` bytes of raw CSI (as the ESP-IDF
 * callback gives it: imag, real per sub-carrier). */
typedef struct __attribute__((packed)) {
    uint32_t ap_seq;        /* test AP packet number */
    uint32_t timestamp;     /* transceiver's local us timestamp */
    int8_t   rssi;
    int8_t   noise_floor;
    uint8_t  sig_mode;
    uint8_t  mcs;
    uint8_t  cwb;
    uint8_t  stbc;
    uint8_t  channel;
    uint8_t  flags;         /* CSIL_REC_* */
    uint16_t len;
} csil_rec_hdr_t;

#define CSIL_REC_FWI        0x01u   /* first_word_invalid */
#define CSIL_REC_SEQ_PAYLOAD 0x02u  /* ap_seq read from the packet payload */
#define CSIL_REC_MANUAL     0x04u   /* captured with a fixed scale (v3)... */
#define CSIL_REC_SHIFT(f)   (((f) >> 4) & 0x0Fu)   /* ...of this many bits */
#define CSIL_REC_SHIFT_BITS(sh) ((uint8_t)(((sh) & 0x0Fu) << 4))
/* Neither bit set: automatic scaling (or older firmware, which only used automatic). */

_Static_assert(sizeof(csil_poll_t) == 16, "poll header size");
_Static_assert(sizeof(csil_reply_hdr_t) == 20, "reply header size");
_Static_assert(sizeof(csil_settings_t) == 12, "settings size");
_Static_assert(sizeof(csil_status_t) == 80, "status size");
_Static_assert(sizeof(csil_rec_hdr_t) == 18, "record header size");

#define CSIL_REPLY_FIXED    (sizeof(csil_reply_hdr_t) + sizeof(csil_status_t))  /* 100 */

#ifdef __cplusplus
}
#endif
