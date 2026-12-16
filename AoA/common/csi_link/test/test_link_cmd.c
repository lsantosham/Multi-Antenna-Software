/*
 * test_link_cmd.c - PC test of the v4 link additions (commands, cmd_done,
 * calibration records). Build and run:
 *   gcc -std=c11 -Wall -Wextra -I../include -o test_link_cmd test_link_cmd.c ../csil_link.c && ./test_link_cmd
 *
 * Written with AI assistance (Claude).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "csil_link.h"

#define FRAME 1024
static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static csil_slave_t slave;      /* big: keep off the stack */
static uint8_t mosi[FRAME], miso[FRAME];
static int delivered, cal_delivered;

static void on_rec(void *ctx, const csil_rec_hdr_t *h, const uint8_t *csi)
{
    (void)ctx; (void)csi;
    delivered++;
    if (h->flags & CSIL_REC_CAL) {
        cal_delivered++;
    }
}

/* One full-duplex transaction: master's poll in, slave's reply out. */
static void transact(csil_peer_t *p)
{
    memset(mosi, 0, sizeof(mosi));
    csil_master_build_poll(p, mosi);
    csil_slave_build_reply(&slave, miso, FRAME);   /* reply was prepared before this poll */
    csil_slave_on_poll(&slave, mosi, FRAME);
    csil_master_on_reply(p, miso, FRAME, on_rec, NULL);
}

int main(void)
{
    csil_peer_t p;
    csil_peer_init(&p);
    csil_slave_init(&slave, 0x1234);
    uint8_t cmd;
    uint16_t arg;

    /* no command yet */
    transact(&p);
    CHECK(csil_slave_get_cmd(&slave, &cmd, &arg) == 0);
    CHECK(p.cmd_done == 0);

    /* master asks for a calibration burst */
    p.cmd = CSIL_CMD_CAL_TX;
    p.cmd_id = 7;
    p.cmd_arg = CSIL_CAL_ARG(20, 3);
    p.csi_scale_req = CSIL_SCALE_MANUAL | 4;
    transact(&p);
    CHECK(csil_slave_get_cmd(&slave, &cmd, &arg) == 7);
    CHECK(cmd == CSIL_CMD_CAL_TX);
    CHECK(CSIL_CAL_FRAMES(arg) == 20 && CSIL_CAL_SESSION(arg) == 3);
    CHECK(slave.req_scale == (CSIL_SCALE_MANUAL | 4));   /* scale still travels with it */

    /* transceiver records a calibration capture and finishes */
    csil_record_t r;
    memset(&r, 0, sizeof(r));
    r.h.flags = CSIL_REC_CAL;
    r.h.ap_seq = (3u << 16) | 5u;
    r.h.len = 256;
    CHECK(csil_slave_push(&slave, &r));
    csil_slave_cmd_done(&slave, 7, CSIL_RES_PARTIAL);
    transact(&p);           /* reply built before the push+done went out? build happens first: */
    transact(&p);           /* ...so the next one carries both */
    CHECK((p.cmd_done & 0xFF) == 7);
    CHECK((p.cmd_done >> 8) == CSIL_RES_PARTIAL);
    CHECK(cal_delivered == 1);

    /* the same id repeated must not look like a new command */
    uint8_t id_before = csil_slave_get_cmd(&slave, &cmd, &arg);
    slave.req_cmd = 99;                     /* would be overwritten if re-published */
    transact(&p);
    CHECK(csil_slave_get_cmd(&slave, &cmd, &arg) == id_before);
    CHECK(cmd == 99);

    /* a settings block with a bad CRC is ignored */
    p.cmd_id = 8;
    memset(mosi, 0, sizeof(mosi));
    csil_master_build_poll(&p, mosi);
    mosi[sizeof(csil_poll_t) + 5] ^= 0x40;  /* corrupt cmd_id */
    csil_slave_on_poll(&slave, mosi, FRAME);
    CHECK(csil_slave_get_cmd(&slave, &cmd, &arg) == 7);

    /* a v3 (version 1) settings block still sets the scale, carries no command */
    csil_settings_t st = { .magic = CSIL_MAGIC_SETTINGS, .version = 1, .csi_scale = CSIL_SCALE_AUTO };
    st.crc = csil_crc32(&st, sizeof(st));
    memset(mosi, 0, sizeof(mosi));
    csil_peer_t q;
    csil_peer_init(&q);
    csil_master_build_poll(&q, mosi);       /* plain poll, no settings */
    memcpy(mosi + sizeof(csil_poll_t), &st, sizeof(st));
    csil_slave_on_poll(&slave, mosi, FRAME);
    CHECK(slave.req_scale == CSIL_SCALE_AUTO);
    CHECK(csil_slave_get_cmd(&slave, &cmd, &arg) == 7);

    /* with no scale request and no command, no settings block is sent */
    csil_peer_init(&q);
    memset(mosi, 0xAA, sizeof(mosi));
    csil_master_build_poll(&q, mosi);
    csil_settings_t z;
    memcpy(&z, mosi + sizeof(csil_poll_t), sizeof(z));
    CHECK(z.magic == 0 && z.crc == 0);

    printf("%s (%d failure%s, %d records delivered)\n", fails ? "FAILED" : "all link command tests passed",
           fails, fails == 1 ? "" : "s", delivered);
    return fails ? 1 : 0;
}
