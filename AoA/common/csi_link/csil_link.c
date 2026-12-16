/*
 * csil_link.c - both ends of the CSI-over-SPI link (see csi_link_protocol.h).
 *
 * Written with AI assistance (Claude). Review before relying on it.
 */
#include <string.h>
#include "csil_link.h"

#ifdef ESP_PLATFORM
#include "esp_rom_crc.h"
#include "freertos/FreeRTOS.h"
static portMUX_TYPE s_status_mux = portMUX_INITIALIZER_UNLOCKED;
#define STATUS_LOCK()   portENTER_CRITICAL(&s_status_mux)
#define STATUS_UNLOCK() portEXIT_CRITICAL(&s_status_mux)
uint32_t csil_crc32_update(uint32_t crc, const void *buf, size_t len)
{
    return esp_rom_crc32_le(crc, buf, len);
}
#else
#define STATUS_LOCK()
#define STATUS_UNLOCK()
/* Same CRC and chaining behaviour as the ESP32-S3 ROM's esp_rom_crc32_le() */
uint32_t csil_crc32_update(uint32_t crc, const void *buf, size_t len)
{
    const uint8_t *b = buf;
    crc = ~crc;
    for (size_t i = 0; i < len; i++) {
        crc ^= b[i];
        for (int k = 0; k < 8; k++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}
#endif

uint32_t csil_crc32(const void *buf, size_t len)
{
    return csil_crc32_update(0, buf, len);
}

#define LOAD(x)      __atomic_load_n(&(x), __ATOMIC_ACQUIRE)
#define STORE(x, v)  __atomic_store_n(&(x), (v), __ATOMIC_RELEASE)

/* a <= b in wrapping 32-bit index space */
static inline bool idx_le(uint32_t a, uint32_t b)
{
    return (int32_t)(b - a) >= 0;
}

/* ======================================================================== */
/* transceiver side                                                         */

void csil_slave_init(csil_slave_t *s, uint32_t boot_id)
{
    memset(s, 0, sizeof(*s));
    s->boot_id = boot_id;
}

bool csil_slave_push(csil_slave_t *s, const csil_record_t *r)
{
    uint32_t head = s->head;                 /* only this function writes head */
    if (head - LOAD(s->acked) >= CSIL_RING) {
        s->ring_drops++;
        return false;
    }
    csil_record_t *slot = &s->ring[head % CSIL_RING];
    slot->h = r->h;
    uint16_t n = r->h.len > CSIL_MAX_CSI ? CSIL_MAX_CSI : r->h.len;
    slot->h.len = n;
    memcpy(slot->csi, r->csi, n);
    STORE(s->head, head + 1);                /* publish after the data is in place */
    return true;
}

void csil_slave_set_status(csil_slave_t *s, const csil_status_t *st)
{
    STATUS_LOCK();
    s->status = *st;
    STATUS_UNLOCK();
}

void csil_slave_on_poll(csil_slave_t *s, const uint8_t *rx, size_t rx_len)
{
    csil_poll_t p;
    bool valid = false;
    if (rx_len >= sizeof(p)) {
        memcpy(&p, rx, sizeof(p));
        uint32_t crc = p.crc;
        p.crc = 0;
        valid = p.magic == CSIL_MAGIC_POLL && p.version == CSIL_VERSION &&
                csil_crc32(&p, sizeof(p)) == crc;
    }

    uint32_t next = s->cur_end;              /* default: carry on after this reply */
    if (!valid) {
        s->polls_bad++;
    } else {
        s->polls_ok++;
        uint32_t acked = s->acked;
        /* The ack can only confirm records already sent: acked..cur_end */
        if ((p.flags & CSIL_POLL_ACK_VALID) && idx_le(acked, p.ack) && idx_le(p.ack, s->cur_end)) {
            STORE(s->acked, p.ack);
            /* The master builds each poll after reading our previous reply.
             * If it hasn't confirmed up to that reply's end, it missed it and
             * will discard the reply in flight too: go back. */
            if (!idx_le(s->prev_end, p.ack)) {
                next = p.ack;
                s->resends++;
            }
        }
        /* v3: optional settings block right after the poll */
        csil_settings_t st;
        if (rx_len >= sizeof(p) + sizeof(st)) {
            memcpy(&st, rx + sizeof(p), sizeof(st));
            uint32_t scrc = st.crc;
            st.crc = 0;
            if (st.magic == CSIL_MAGIC_SETTINGS &&
                (st.version == 1 || st.version == CSIL_SETTINGS_VERSION) &&
                csil_crc32(&st, sizeof(st)) == scrc) {
                s->req_scale = st.csi_scale;
                if (st.version >= 2 && st.cmd != CSIL_CMD_NONE && st.cmd_id != 0 &&
                    st.cmd_id != LOAD(s->req_cmd_id)) {
                    s->req_cmd = st.cmd;
                    s->req_cmd_arg = st.cmd_arg;
                    STORE(s->req_cmd_id, st.cmd_id);     /* publish last */
                }
            }
        }
    }
    s->prev_end = s->cur_end;
    s->next_send = next;
}

size_t csil_slave_build_reply(csil_slave_t *s, uint8_t *tx, size_t frame_len)
{
    uint32_t head = LOAD(s->head);
    uint32_t idx = s->next_send;
    if (!idx_le(LOAD(s->acked), idx)) {
        idx = s->acked;
    }

    size_t off = CSIL_REPLY_FIXED;
    uint8_t n = 0;
    while (idx != head && n < 255) {
        const csil_record_t *r = &s->ring[idx % CSIL_RING];
        size_t sz = sizeof(r->h) + r->h.len;
        if (off + sz > frame_len) {
            break;
        }
        memcpy(tx + off, &r->h, sizeof(r->h));
        memcpy(tx + off + sizeof(r->h), r->csi, r->h.len);
        off += sz;
        idx++;
        n++;
    }
    s->cur_end = idx;

    csil_status_t st;
    STATUS_LOCK();
    st = s->status;
    STATUS_UNLOCK();
    st.ring_drops = s->ring_drops;
    st.polls_ok = s->polls_ok;
    st.polls_bad = s->polls_bad;
    st.resends = s->resends;
    memcpy(tx + sizeof(csil_reply_hdr_t), &st, sizeof(st));

    csil_reply_hdr_t h = {
        .magic = CSIL_MAGIC_REPLY,
        .version = CSIL_VERSION,
        .n_rec = n,
        .boot_id = s->boot_id,
        .first_idx = idx - n,
        .payload_len = (uint16_t)(off - CSIL_REPLY_FIXED),
        .cmd_done = LOAD(s->cmd_done),
        .crc = 0,
    };
    memcpy(tx, &h, sizeof(h));
    h.crc = csil_crc32(tx, off);
    memcpy(tx + offsetof(csil_reply_hdr_t, crc), &h.crc, sizeof(h.crc));
    return off;
}

uint8_t csil_slave_get_cmd(csil_slave_t *s, uint8_t *cmd, uint16_t *arg)
{
    uint8_t id = LOAD(s->req_cmd_id);       /* acquire: cmd and arg are in place */
    *cmd = s->req_cmd;
    *arg = s->req_cmd_arg;
    return id;
}

void csil_slave_cmd_done(csil_slave_t *s, uint8_t cmd_id, uint8_t result)
{
    STORE(s->cmd_done, CSIL_DONE(cmd_id, result));
}

/* ======================================================================== */
/* master side                                                              */

void csil_peer_init(csil_peer_t *p)
{
    memset(p, 0, sizeof(*p));
}

void csil_master_build_poll(csil_peer_t *p, uint8_t *tx)
{
    csil_poll_t q = {
        .magic = CSIL_MAGIC_POLL,
        .version = CSIL_VERSION,
        .flags = p->synced ? CSIL_POLL_ACK_VALID : 0,
        .poll_seq = p->poll_seq++,
        .ack = p->expect,
        .crc = 0,
    };
    q.crc = csil_crc32(&q, sizeof(q));
    memcpy(tx, &q, sizeof(q));
    csil_settings_t st = { 0 };
    if (p->csi_scale_req != CSIL_SCALE_KEEP || p->cmd != CSIL_CMD_NONE) {
        st.magic = CSIL_MAGIC_SETTINGS;
        st.version = CSIL_SETTINGS_VERSION;
        st.csi_scale = p->csi_scale_req;
        st.cmd = p->cmd;
        st.cmd_id = p->cmd_id;
        st.cmd_arg = p->cmd_arg;
        st.crc = csil_crc32(&st, sizeof(st));
    }
    memcpy(tx + sizeof(q), &st, sizeof(st));  /* zeros when there's no request */
    p->polls++;
}

int csil_master_on_reply(csil_peer_t *p, const uint8_t *rx, size_t len,
                         csil_rec_cb_t cb, void *ctx)
{
    bool all00 = true, allff = true;
    for (size_t i = 0; i < 16 && i < len; i++) {
        all00 &= rx[i] == 0x00;
        allff &= rx[i] == 0xFF;
    }
    if (all00 || allff) {
        p->no_reply++;
        return -1;
    }

    csil_reply_hdr_t h;
    if (len < CSIL_REPLY_FIXED) {
        p->replies_bad++;
        return -1;
    }
    memcpy(&h, rx, sizeof(h));
    size_t total = CSIL_REPLY_FIXED + h.payload_len;
    if (h.magic != CSIL_MAGIC_REPLY || h.version != CSIL_VERSION || total > len) {
        p->replies_bad++;
        return -1;
    }
    /* CRC over the reply with the crc field taken as zero, without
     * modifying rx: header copy first, then the rest chained on. */
    uint32_t crc = h.crc;
    csil_reply_hdr_t z = h;
    z.crc = 0;
    uint32_t c = csil_crc32_update(0, &z, sizeof(z));
    c = csil_crc32_update(c, rx + sizeof(z), total - sizeof(z));
    if (c != crc) {
        p->replies_bad++;
        return -1;
    }

    /* Walk the records once to check they fit exactly before using any. */
    size_t off = CSIL_REPLY_FIXED;
    for (int i = 0; i < h.n_rec; i++) {
        csil_rec_hdr_t rh;
        if (off + sizeof(rh) > total) {
            p->replies_bad++;
            return -1;
        }
        memcpy(&rh, rx + off, sizeof(rh));
        if (rh.len > CSIL_MAX_CSI || off + sizeof(rh) + rh.len > total) {
            p->replies_bad++;
            return -1;
        }
        off += sizeof(rh) + rh.len;
    }

    p->replies_ok++;
    p->cmd_done = h.cmd_done;
    memcpy(&p->status, rx + sizeof(csil_reply_hdr_t), sizeof(p->status));
    p->have_status = true;

    if (!p->synced || h.boot_id != p->boot_id) {
        p->synced = true;
        p->boot_id = h.boot_id;
        p->expect = h.first_idx;
        p->resyncs++;
    }

    uint32_t end = h.first_idx + h.n_rec;
    if (!idx_le(h.first_idx, p->expect)) {
        /* Starts after what we need: we missed an earlier reply and the
         * transceiver hasn't heard about it yet (e.g. that poll was also
         * corrupted). Never skip ahead - discard it and keep acking
         * `expect`; the transceiver resends from there on the next poll. */
        p->out_of_order++;
        return 0;
    }
    if (h.n_rec && idx_le(end, p->expect)) {
        p->stale_replies++;
        return 0;
    }

    int delivered = 0;
    uint32_t idx = h.first_idx;
    off = CSIL_REPLY_FIXED;
    for (int i = 0; i < h.n_rec; i++, idx++) {
        csil_rec_hdr_t rh;
        memcpy(&rh, rx + off, sizeof(rh));
        if (idx_le(p->expect, idx)) {
            if (cb) {
                cb(ctx, &rh, rx + off + sizeof(rh));
            }
            delivered++;
        }
        off += sizeof(rh) + rh.len;
    }
    if (idx_le(p->expect, end)) {
        p->expect = end;
    }
    p->records += delivered;
    return delivered;
}
