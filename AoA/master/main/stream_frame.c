/*
 * stream_frame.c - build and encode the master's binary frames. See
 * stream_frame.h. Plain C with no ESP-IDF calls, so it can be tested on a PC.
 *
 * Written with AI assistance (Claude). Review before relying on it.
 */
#include <string.h>
#include "stream_frame.h"
#include "csil_link.h"

size_t sf_cobs_encode(const uint8_t *in, size_t n, uint8_t *out)
{
    size_t code_at = 0;     /* where the current block's length byte goes */
    size_t o = 1;
    uint8_t code = 1;
    for (size_t i = 0; i < n; i++) {
        if (in[i] == 0) {
            out[code_at] = code;
            code_at = o++;
            code = 1;
        } else {
            out[o++] = in[i];
            if (++code == 0xFF) {       /* 254 data bytes: close the block */
                out[code_at] = code;
                code_at = o++;
                code = 1;
            }
        }
    }
    out[code_at] = code;
    return o;
}

static size_t head(uint8_t *raw, char type, uint8_t x)
{
    raw[0] = (uint8_t)type;
    raw[1] = x;
    return 2;
}

size_t sf_build_rec(uint8_t *raw, uint8_t x, uint8_t layout, const csil_rec_hdr_t *h, const uint8_t *csi)
{
    size_t n = head(raw, SF_TYPE_REC, x);
    const uint8_t *src = csi;
    size_t len = h->len > CSIL_MAX_CSI ? CSIL_MAX_CSI : h->len;
    if (layout == SF_LAYOUT_HT && h->len >= SF_HT_OFFSET + SF_HT_LEN) {
        src = csi + SF_HT_OFFSET;
        len = SF_HT_LEN;
    } else {
        layout = SF_LAYOUT_FULL;        /* not an HT20 capture: send it all */
    }
    raw[n++] = layout;
    memcpy(raw + n, h, sizeof(*h));     /* h->len stays the original length */
    n += sizeof(*h);
    memcpy(raw + n, src, len);
    return n + len;
}

size_t sf_build_stat(uint8_t *raw, uint8_t x, const csil_status_t *s)
{
    size_t n = head(raw, SF_TYPE_STAT, x);
    memcpy(raw + n, s, sizeof(*s));
    return n + sizeof(*s);
}

size_t sf_build_link(uint8_t *raw, uint8_t x, const sf_link_t *l)
{
    size_t n = head(raw, SF_TYPE_LINK, x);
    memcpy(raw + n, l, sizeof(*l));
    return n + sizeof(*l);
}

size_t sf_build_master(uint8_t *raw, const sf_master_t *m)
{
    size_t n = head(raw, SF_TYPE_MASTER, 0);
    memcpy(raw + n, m, sizeof(*m));
    return n + sizeof(*m);
}

size_t sf_build_event(uint8_t *raw, uint8_t x, const sf_event_t *e)
{
    size_t n = head(raw, SF_TYPE_EVENT, x);
    memcpy(raw + n, e, sizeof(*e));
    return n + sizeof(*e);
}

size_t sf_finish(uint8_t *raw, size_t n, uint8_t *enc)
{
    uint32_t crc = csil_crc32(raw, n);
    raw[n++] = (uint8_t)crc;
    raw[n++] = (uint8_t)(crc >> 8);
    raw[n++] = (uint8_t)(crc >> 16);
    raw[n++] = (uint8_t)(crc >> 24);
    enc[0] = 0;
    size_t m = 1 + sf_cobs_encode(raw, n, enc + 1);
    enc[m++] = 0;
    return m;
}
