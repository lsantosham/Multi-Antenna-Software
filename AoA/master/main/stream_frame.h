/*
 * stream_frame.h - binary frames the master sends to the PC (stream format 2).
 *
 * Written with AI assistance (Claude). Review before relying on it.
 *
 * On the wire every frame is   0x00 | COBS( type | x | payload | crc32 ) | 0x00
 *
 *  - COBS (Consistent Overhead Byte Stuffing) removes every 0x00 from the
 *    frame, so 0x00 only ever appears as a delimiter. Console text never
 *    contains 0x00 either, so text and frames can share the USB port and the
 *    PC can always find the start of the next frame after an error.
 *  - crc32 is the standard CRC-32 (zlib.crc32 in Python) of type..payload.
 *  - Multi-byte fields are little-endian.
 *
 * Frame types (x = transceiver 0..3, i.e. T1..T4):
 *   'R'  one CSI record:   layout u8 | csil_rec_hdr_t | CSI bytes
 *        layout 1 (SF_LAYOUT_HT):   only the HT-LTF part (128 bytes, CSI[128..255]);
 *                                   hdr.len still gives the original length (256)
 *        layout 0 (SF_LAYOUT_FULL): the whole CSI buffer as the ESP-IDF gave it
 *   'S'  a transceiver's once-a-second checks: csil_status_t (80 bytes)
 *   'L'  SPI link counters for one transceiver, once a second: sf_link_t
 *   'M'  the master's own once-a-second numbers (x = 0): sf_master_t
 *   'E'  (format 3, AoA) a calibration event: sf_event_t, x = transceiver
 *        it concerns (the transmitter of a pass), 0 for sequence events
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include "csil_link.h"          /* CSIL_MAX_CSI, csil_rec_hdr_t, csil_status_t */

#ifdef __cplusplus
extern "C" {
#endif

#define SF_FORMAT_VERSION   3u      /* 3 = adds 'E' calibration events (AoA) */

#define SF_TYPE_REC     'R'
#define SF_TYPE_STAT    'S'
#define SF_TYPE_LINK    'L'
#define SF_TYPE_MASTER  'M'
#define SF_TYPE_EVENT   'E'

/* Calibration events (sf_event_t.kind) */
#define SF_EV_SEQ_START     1u      /* two-pass calibration starting (why: sf_event_t.result = SF_WHY_*) */
#define SF_EV_PASS_START    2u      /* transceiver x told to send `frames` frames, `session` */
#define SF_EV_PASS_DONE     3u      /* transceiver x finished; result = CSIL_RES_* */
#define SF_EV_PASS_TIMEOUT  4u      /* transceiver x didn't report back in time: sequence abandoned */
#define SF_EV_PASS_SKIPPED  5u      /* transceiver x not linked: sequence abandoned */
#define SF_EV_SEQ_DONE      6u      /* both passes done: the PC can solve the calibration */

/* Why a sequence started (sf_event_t.result for SF_EV_SEQ_START) */
#define SF_WHY_COMMAND      0u      /* `cal` typed / sent by the PC */
#define SF_WHY_BOOT         1u      /* all four linked after the master booted */
#define SF_WHY_RESET        2u      /* a transceiver restarted (its PLL re-locked) */
#define SF_WHY_PERIODIC     3u      /* routine repeat against slow drift */

#define SF_LAYOUT_FULL  0u
#define SF_LAYOUT_HT    1u
#define SF_HT_OFFSET    128u    /* HT-LTF starts here in a 256-byte HT20 buffer */
#define SF_HT_LEN       128u

#define SF_LINK_COUNTERS 13

typedef struct __attribute__((packed)) {
    uint8_t  linked;
    /* polls, replies_ok, replies_bad, no_reply, stale, out_of_order, resyncs,
     * records, xcvr_polls_bad, xcvr_resends, xcvr_buffer_drops,
     * xcvr_queue_drops, master_usb_drops - same order as the LINK text line */
    uint32_t c[SF_LINK_COUNTERS];
} sf_link_t;

typedef struct __attribute__((packed)) {
    uint8_t  fmt_version;   /* SF_FORMAT_VERSION */
    uint8_t  layout;        /* SF_LAYOUT_* in use */
    uint8_t  n_xcvr;
    uint8_t  reserved;
    uint32_t uptime_ms;
    uint32_t spi_hz;
    uint32_t poll_hz;
    uint32_t usb_bytes_1s;  /* bytes handed to the USB driver in the last second */
    uint32_t usb_frames_1s; /* frames handed to the USB driver in the last second */
    uint32_t usb_fail_total;/* frames the USB driver had no room for, since boot */
    uint16_t q_peak;        /* most records waiting for USB at once, last second */
    uint16_t q_len;         /* size of that queue */
} sf_master_t;

typedef struct __attribute__((packed)) {
    uint8_t  kind;          /* SF_EV_* */
    uint8_t  pass;          /* 0 = pass A, 1 = pass B (sequence events: 0) */
    uint8_t  session;       /* calibration session of the pass (records carry it) */
    uint8_t  result;        /* CSIL_RES_* for PASS_DONE, SF_WHY_* for SEQ_START */
    uint16_t frames;        /* frames requested */
    uint16_t seq_no;        /* calibration sequence number since boot */
    uint32_t uptime_ms;
} sf_event_t;

_Static_assert(sizeof(sf_event_t) == 12, "event frame size");
_Static_assert(sizeof(sf_link_t) == 53, "link frame size");
_Static_assert(sizeof(sf_master_t) == 32, "master frame size");

/* Largest raw frame (a full-layout record) and its encoded size. */
#define SF_MAX_RAW  (3u + sizeof(csil_rec_hdr_t) + CSIL_MAX_CSI + 4u)
#define SF_MAX_ENC  (SF_MAX_RAW + SF_MAX_RAW / 254u + 4u)

/* Builders write type..payload into raw (which must hold SF_MAX_RAW bytes)
 * and return its length. */
size_t sf_build_rec(uint8_t *raw, uint8_t x, uint8_t layout, const csil_rec_hdr_t *h, const uint8_t *csi);
size_t sf_build_stat(uint8_t *raw, uint8_t x, const csil_status_t *s);
size_t sf_build_link(uint8_t *raw, uint8_t x, const sf_link_t *l);
size_t sf_build_master(uint8_t *raw, const sf_master_t *m);
size_t sf_build_event(uint8_t *raw, uint8_t x, const sf_event_t *e);

/* Appends the CRC to raw[0..n) and writes 0x00 | COBS | 0x00 into enc
 * (SF_MAX_ENC bytes). Returns the number of bytes to send. */
size_t sf_finish(uint8_t *raw, size_t n, uint8_t *enc);

/* Plain COBS encoder (no delimiters). out needs n + n/254 + 1 bytes. */
size_t sf_cobs_encode(const uint8_t *in, size_t n, uint8_t *out);

#ifdef __cplusplus
}
#endif
