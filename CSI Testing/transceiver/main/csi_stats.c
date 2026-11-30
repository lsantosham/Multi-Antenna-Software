/*
 * csi_stats.c - quality checks on CSI captured from the test access point.
 *
 * Written with AI assistance (Claude). Review before relying on it.
 *
 * ESP32-S3 CSI layout for a 20 MHz HT packet with no secondary channel
 * (ESP-IDF Wi-Fi guide, "Wi-Fi Channel State Information"):
 *   bytes   0..127  LLTF   sub-carriers 0..31, -32..-1
 *   bytes 128..255  HT-LTF sub-carriers 0..31, -32..-1
 *   each sub-carrier = 2 signed bytes: imaginary, then real.
 * In use: LLTF -26..26 and HT-LTF -28..28, minus DC (0). The rest are null
 * (DC + guard band) and should carry ~no energy. With first_word_invalid set,
 * the first 4 bytes (LLTF sub-carriers 0 and 1) are not valid.
 *
 * Checks that do not depend on the room or the antenna:
 *   - null/used power: a real channel estimate has a deep null on DC and
 *     the guard band. Noise or a broken receiver doesn't.
 *   - LLTF vs HT-LTF agreement: both are estimates of the same channel from
 *     the same packet, so their amplitude shapes should match closely.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "csi_stats.h"

#define LLTF_BASE   0
#define HT_BASE     128
#define LLTF_EDGE   26
#define HT_EDGE     28

/* Starting-point thresholds. Tune once you have data from your board. */
#define RX_PASS_PCT         95.0f
#define RX_FAIL_PCT         80.0f
#define CSI_PER_FRAME_PCT   95.0f
#define FMT_PCT             99.0f
#define NULL_WARN_DB        (-10.0f)
#define NULL_FAIL_DB        (-5.0f)     /* pure noise measures ~0 dB */
#define AGREE_WARN_DB       (-10.0f)
#define AGREE_FAIL_DB       (-5.0f)
#define SAT_WARN_PCT        1.0f
#define RSSI_STRONG_DBM     (-25)
#define RSSI_WEAK_DBM       (-80)

static inline int sc_slot(int k)            /* sub-carrier -> slot 0..63 */
{
    return k >= 0 ? k : k + 64;
}

static inline float sc_pow(const int8_t *buf, int base, int k)
{
    int i = base + 2 * sc_slot(k);
    float im = buf[i], re = buf[i + 1];
    return re * re + im * im;
}

int csi_ht_used_subcarrier(int i)
{
    /* slots 0..27 -> -28..-1, slots 28..55 -> 1..28 */
    return i < HT_EDGE ? i - HT_EDGE : i - HT_EDGE + 1;
}

const char *csi_verdict_str(csi_verdict_t v)
{
    switch (v) {
    case CSI_PASS: return "PASS";
    case CSI_WARN: return "WARN";
    default:       return "FAIL";
    }
}

void csi_window_start(csi_window_t *w, const csi_window_t *prev)
{
    memset(w, 0, sizeof(*w));
    w->rssi_min = 127;
    w->rssi_max = -128;
    if (prev) {
        if (prev->have_seq) {
            w->have_prev = true;
            w->prev_last_seq = prev->last_seq;
        } else if (prev->have_prev) {
            w->have_prev = true;
            w->prev_last_seq = prev->prev_last_seq;
        }
    }
}

void csi_window_add_frame(csi_window_t *w)
{
    w->frames++;
}

/* null/used power ratio for one LTF (linear). Returns <0 if not measurable. */
static float null_ratio(const int8_t *buf, int base, int edge, bool skip_k01)
{
    float used = 0, null = 0;
    int nu = 0, nn = 0;
    for (int k = -32; k <= 31; k++) {
        if (skip_k01 && (k == 0 || k == 1)) {
            continue;
        }
        float p = sc_pow(buf, base, k);
        if (k == 0 || k > edge || k < -edge) {
            null += p;
            nn++;
        } else {
            used += p;
            nu++;
        }
    }
    if (nu == 0 || nn == 0 || used <= 0) {
        return -1;
    }
    return (null / nn) / (used / nu);
}

void csi_window_add(csi_window_t *w, const csi_rec_t *r)
{
    w->csi++;
    if (r->seq_src == 'p') {
        w->seq_from_payload++;
    }

    /* packet accounting */
    bool newer;
    if (w->have_seq) {
        newer = r->seq > w->last_seq;
    } else if (w->have_prev) {
        newer = r->seq > w->prev_last_seq;
    } else {
        newer = true;
    }
    if (newer) {
        w->csi_unique++;
        if (!w->have_seq) {
            w->first_seq = r->seq;
            w->have_seq = true;
        }
        w->last_seq = r->seq;
    } else {
        w->csi_repeat++;
    }

    /* radio */
    w->rssi_sum += r->rssi;
    w->nf_sum += r->noise_floor;
    if (r->rssi < w->rssi_min) w->rssi_min = r->rssi;
    if (r->rssi > w->rssi_max) w->rssi_max = r->rssi;

    /* format */
    bool ht20 = r->sig_mode == 1 && r->cwb == 0 && r->stbc == 0 && r->len == CSI_HT20_LEN;
    if (ht20) {
        w->fmt_ok++;
    }
    if (r->first_word_invalid) {
        w->fwi++;
    }

    /* saturation */
    int start = r->first_word_invalid ? 4 : 0;
    int n = r->len > CSI_MAX_LEN ? CSI_MAX_LEN : r->len;
    for (int i = start; i < n; i++) {
        w->samples++;
        if (r->buf[i] >= 127 || r->buf[i] <= -128) {
            w->saturated++;
        }
    }

    if (r->len < 128) {
        return;
    }

    /* null / used power */
    float nr = null_ratio(r->buf, LLTF_BASE, LLTF_EDGE, r->first_word_invalid);
    if (nr >= 0) {
        w->null_ratio_lltf_sum += nr;
        w->null_n_lltf++;
    }
    if (!ht20) {
        return;
    }
    nr = null_ratio(r->buf, HT_BASE, HT_EDGE, false);
    if (nr >= 0) {
        w->null_ratio_ht_sum += nr;
        w->null_n_ht++;
    }

    /* HT-LTF normalised amplitude per used sub-carrier */
    float amp[CSI_HT_USED];
    float mean = 0;
    for (int i = 0; i < CSI_HT_USED; i++) {
        amp[i] = sqrtf(sc_pow(r->buf, HT_BASE, csi_ht_used_subcarrier(i)));
        mean += amp[i];
    }
    mean /= CSI_HT_USED;
    if (mean <= 0) {
        return;
    }
    for (int i = 0; i < CSI_HT_USED; i++) {
        float a = amp[i] / mean;
        w->amp_sum[i] += a;
        w->amp_sq[i] += a * a;
    }
    w->amp_n++;

    /* LLTF vs HT-LTF on the sub-carriers both carry (-26..26 minus 0) */
    float al[2 * LLTF_EDGE], ah[2 * LLTF_EDGE];
    float ml = 0, mh = 0;
    int m = 0;
    for (int k = -LLTF_EDGE; k <= LLTF_EDGE; k++) {
        if (k == 0 || (r->first_word_invalid && k == 1)) {
            continue;
        }
        al[m] = sqrtf(sc_pow(r->buf, LLTF_BASE, k));
        ah[m] = sqrtf(sc_pow(r->buf, HT_BASE, k));
        ml += al[m];
        mh += ah[m];
        m++;
    }
    if (m > 0 && ml > 0 && mh > 0) {
        ml /= m;
        mh /= m;
        double err = 0;
        for (int i = 0; i < m; i++) {
            float d = al[i] / ml - ah[i] / mh;
            err += d * d;
        }
        w->agree_sum += err / m;     /* both normalised to mean 1 */
        w->agree_n++;
    }
}

static float to_db(double lin)
{
    return lin > 0 ? 10.0f * log10f((float)lin) : -99.0f;
}

void csi_window_summarize(const csi_window_t *w, csi_summary_t *s)
{
    memset(s, 0, sizeof(*s));
    s->null_db_lltf = s->null_db_ht = s->agree_db = NAN;
    s->csi_per_frame_pct = -1;

    if (w->have_seq) {
        uint32_t base = w->have_prev ? w->prev_last_seq : w->first_seq - 1;
        s->expected = w->last_seq - base;
    }
    s->received = w->csi_unique;
    s->rx_pct = s->expected ? 100.0f * s->received / s->expected : 0;
    if (w->frames) {
        s->csi_per_frame_pct = 100.0f * w->csi / w->frames;
    }
    if (w->csi) {
        s->fmt_pct = 100.0f * w->fmt_ok / w->csi;
        s->rssi_avg = (float)w->rssi_sum / w->csi;
        s->nf_avg = (float)w->nf_sum / w->csi;
        s->rssi_min = w->rssi_min;
        s->rssi_max = w->rssi_max;
        s->payload_id_pct = 100.0f * w->seq_from_payload / w->csi;
    }
    if (w->null_n_lltf) s->null_db_lltf = to_db(w->null_ratio_lltf_sum / w->null_n_lltf);
    if (w->null_n_ht)   s->null_db_ht = to_db(w->null_ratio_ht_sum / w->null_n_ht);
    if (w->agree_n)     s->agree_db = to_db(w->agree_sum / w->agree_n);
    if (w->samples)     s->sat_pct = 100.0f * (float)w->saturated / (float)w->samples;
    if (w->amp_n > 1) {
        float cv = 0;
        for (int i = 0; i < CSI_HT_USED; i++) {
            float mean = w->amp_sum[i] / w->amp_n;
            float var = w->amp_sq[i] / w->amp_n - mean * mean;
            cv += (mean > 0 && var > 0) ? sqrtf(var) / mean : 0;
        }
        s->amp_cv_pct = 100.0f * cv / CSI_HT_USED;
    }

    /* verdict: worst problem wins, first reason recorded */
    s->verdict = CSI_PASS;
#define FLAG(level, ...) do { \
        if ((level) > s->verdict) { s->verdict = (level); snprintf(s->reason, sizeof(s->reason), __VA_ARGS__); } \
    } while (0)

    if (w->csi == 0) {
        FLAG(CSI_FAIL, w->frames ? "AP heard but no CSI produced" : "no CSI from the test AP");
        return;
    }
    if (s->rx_pct < RX_FAIL_PCT)       FLAG(CSI_FAIL, "only %.0f%% of AP packets gave CSI", s->rx_pct);
    else if (s->rx_pct < RX_PASS_PCT)  FLAG(CSI_WARN, "%.0f%% of AP packets gave CSI", s->rx_pct);
    if (s->fmt_pct < FMT_PCT)          FLAG(CSI_WARN, "%.0f%% of CSI in the expected HT20 format", s->fmt_pct);
    if (s->csi_per_frame_pct >= 0 && s->csi_per_frame_pct < CSI_PER_FRAME_PCT)
                                       FLAG(CSI_WARN, "packets heard without CSI (%.0f%%)", s->csi_per_frame_pct);
    if (!isnan(s->null_db_ht) && s->null_db_ht > NULL_FAIL_DB)
                                       FLAG(CSI_FAIL, "CSI looks like noise: no DC/guard null (%.1f dB)", s->null_db_ht);
    else if (!isnan(s->null_db_ht) && s->null_db_ht > NULL_WARN_DB)
                                       FLAG(CSI_WARN, "weak DC/guard null (%.1f dB)", s->null_db_ht);
    if (!isnan(s->agree_db) && s->agree_db > AGREE_FAIL_DB)
                                       FLAG(CSI_FAIL, "LLTF and HT-LTF don't match (%.1f dB)", s->agree_db);
    else if (!isnan(s->agree_db) && s->agree_db > AGREE_WARN_DB)
                                       FLAG(CSI_WARN, "LLTF and HT-LTF disagree (%.1f dB)", s->agree_db);
    if (s->sat_pct > SAT_WARN_PCT)     FLAG(CSI_WARN, "%.1f%% of CSI values clipped", s->sat_pct);
    if (s->rssi_avg > RSSI_STRONG_DBM) FLAG(CSI_WARN, "signal very strong (%.0f dBm), move the AP away", s->rssi_avg);
    if (s->rssi_avg < RSSI_WEAK_DBM)   FLAG(CSI_WARN, "signal weak (%.0f dBm)", s->rssi_avg);
    if (w->queue_drops)                FLAG(CSI_WARN, "%u captures dropped before processing", (unsigned)w->queue_drops);
#undef FLAG
}
