/*
 * csil_link.h - both ends of the CSI-over-SPI link, as plain C so the
 * resend logic can be tested on a PC. The SPI driver calls live in the
 * master and transceiver firmware; these functions only build and check
 * frames.
 *
 * Written with AI assistance (Claude). Review before relying on it.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "csi_link_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CSIL_MAX_CSI    384     /* bytes of CSI per record, ESP32-S3 20 MHz max */
#ifndef CSIL_RING
#define CSIL_RING       64      /* records a transceiver can hold unconfirmed (~0.6 s at 100/s) */
#endif

typedef struct {
    csil_rec_hdr_t h;
    uint8_t csi[CSIL_MAX_CSI];
} csil_record_t;

/* ---------------- transceiver side ---------------- */

typedef struct {
    csil_record_t ring[CSIL_RING];
    volatile uint32_t head;     /* next record index to be written */
    volatile uint32_t acked;    /* everything before this is confirmed */
    uint32_t next_send;         /* first record index for the next reply */
    uint32_t cur_end;           /* end of the reply currently being clocked out */
    uint32_t prev_end;          /* end of the reply before that */
    uint32_t boot_id;
    csil_status_t status;       /* latest checks, set by csil_slave_set_status */
    volatile uint32_t ring_drops;
    uint32_t polls_ok, polls_bad, resends;
    volatile uint8_t req_scale; /* CSIL_SCALE_* last requested by the master (KEEP = none) */
    /* v4 command from the master. req_cmd_id is written last (release), so
     * read it first (csil_slave_get_cmd) and the rest is consistent. */
    volatile uint8_t  req_cmd;
    volatile uint16_t req_cmd_arg;
    volatile uint8_t  req_cmd_id;   /* 0 = no command seen yet */
    volatile uint16_t cmd_done;     /* CSIL_DONE(id, result) of the last finished command */
} csil_slave_t;

void   csil_slave_init(csil_slave_t *s, uint32_t boot_id);
/* Producer (CSI processing task). Returns false and counts a drop if full. */
bool   csil_slave_push(csil_slave_t *s, const csil_record_t *r);
void   csil_slave_set_status(csil_slave_t *s, const csil_status_t *st);
/* SPI task, after each transaction: digest the poll that just arrived... */
void   csil_slave_on_poll(csil_slave_t *s, const uint8_t *rx, size_t rx_len);
/* ...then build the reply for the next transaction. Returns bytes used. */
size_t csil_slave_build_reply(csil_slave_t *s, uint8_t *tx, size_t frame_len);
/* v4: the latest command from the master (cmd/arg/id); returns its id, 0 = none. */
uint8_t csil_slave_get_cmd(csil_slave_t *s, uint8_t *cmd, uint16_t *arg);
/* v4: report a command as finished; goes out in every reply from now on. */
void   csil_slave_cmd_done(csil_slave_t *s, uint8_t cmd_id, uint8_t result);

/* ---------------- master side ---------------- */

typedef struct {
    bool     synced;
    uint32_t boot_id;
    uint32_t expect;            /* next record index wanted */
    uint32_t poll_seq;
    /* counters */
    uint32_t polls;
    uint32_t replies_ok;
    uint32_t replies_bad;       /* CRC/magic/format error (MISO corruption) */
    uint32_t no_reply;          /* MISO idle: nobody answered */
    uint32_t stale_replies;     /* only records we already had (after a resend) */
    uint32_t resyncs;           /* transceiver rebooted / first contact */
    uint32_t out_of_order;      /* replies past a gap, discarded while waiting for the resend */
    uint32_t records;           /* delivered */
    bool     have_status;
    csil_status_t status;
    uint8_t  csi_scale_req;     /* CSIL_SCALE_* to request in every poll; KEEP = none */
    /* v4: command to send in every poll until cmd_done reports cmd_id finished */
    uint8_t  cmd;               /* CSIL_CMD_*; NONE = nothing to send */
    uint8_t  cmd_id;
    uint16_t cmd_arg;
    uint16_t cmd_done;          /* from the latest valid reply */
} csil_peer_t;

typedef void (*csil_rec_cb_t)(void *ctx, const csil_rec_hdr_t *h, const uint8_t *csi);

void csil_peer_init(csil_peer_t *p);
/* Fill the 16-byte poll header at the start of `tx`, followed by a
 * csil_settings_t if p->csi_scale_req isn't KEEP or p->cmd isn't NONE
 * (tx needs 28 bytes). */
void csil_master_build_poll(csil_peer_t *p, uint8_t *tx);
/* Check a reply; deliver each new record (in order, once) through cb.
 * Returns records delivered, or -1 if the reply was unusable. */
int  csil_master_on_reply(csil_peer_t *p, const uint8_t *rx, size_t len,
                          csil_rec_cb_t cb, void *ctx);

uint32_t csil_crc32(const void *buf, size_t len);
uint32_t csil_crc32_update(uint32_t crc, const void *buf, size_t len);

#ifdef __cplusplus
}
#endif
