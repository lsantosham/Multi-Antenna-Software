/*
 * csi_stats.h - quality checks on CSI captured from the test access point.
 * Plain C (no ESP-IDF calls) so it can be unit-tested on a PC.
 *
 * Written with AI assistance (Claude). Review before relying on it.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define CSI_MAX_LEN        384     /* bytes; HT20 + STBC is the largest the S3 gives on 20 MHz */
#define CSI_HT20_LEN       256     /* LLTF (64 sc) + HT-LTF (64 sc), 2 bytes each */
#define CSI_HT_USED        56      /* HT-LTF used sub-carriers: -28..-1, 1..28 */

/* One CSI capture from a test packet (filled in the Wi-Fi callback). */
typedef struct {
    uint32_t seq;           /* AP packet number */
    uint8_t  seq_src;       /* 'p' = read from packet payload, 's' = derived from 802.11 seq */
    int8_t   rssi;
    int8_t   noise_floor;
    uint8_t  sig_mode;      /* 0 non-HT, 1 HT */
    uint8_t  mcs;
    uint8_t  cwb;           /* 0 = 20 MHz */
    uint8_t  stbc;
    uint8_t  channel;
    uint32_t timestamp;     /* receiver's local us timestamp */
    uint16_t len;
    bool     first_word_invalid;
    int8_t   buf[CSI_MAX_LEN];
} csi_rec_t;

typedef struct {
    /* packet accounting */
    uint32_t frames;            /* test frames heard (sniffer), any CSI or not */
    uint32_t csi;               /* CSI records from the AP */
    uint32_t csi_unique;        /* with a new, increasing packet number */
    uint32_t csi_repeat;        /* packet number not newer than the last one */
    uint32_t seq_from_payload;
    bool     have_prev;         /* a packet number from before this window exists */
    uint32_t prev_last_seq;
    bool     have_seq;
    uint32_t first_seq, last_seq;

    /* radio */
    int32_t  rssi_sum;
    int8_t   rssi_min, rssi_max;
    int32_t  nf_sum;

    /* format */
    uint32_t fmt_ok;            /* HT, 20 MHz, non-STBC, 256 bytes */
    uint32_t fwi;               /* first_word_invalid set */

    /* content */
    uint64_t samples, saturated;
    double   null_ratio_lltf_sum, null_ratio_ht_sum;   /* linear null/used power */
    uint32_t null_n_lltf, null_n_ht;
    double   agree_sum;         /* linear NMSE LLTF vs HT-LTF amplitude */
    uint32_t agree_n;
    float    amp_sum[CSI_HT_USED], amp_sq[CSI_HT_USED];
    uint32_t amp_n;

    uint32_t queue_drops;       /* set by the caller: captures lost before processing */
} csi_window_t;

typedef enum { CSI_PASS = 0, CSI_WARN, CSI_FAIL } csi_verdict_t;

typedef struct {
    uint32_t expected;          /* packets the AP sent during the window */
    uint32_t received;          /* distinct packets with CSI */
    float    rx_pct;            /* received / expected */
    float    csi_per_frame_pct; /* CSI captures / frames heard (-1 = unknown) */
    float    fmt_pct;
    float    rssi_avg, nf_avg;
    int      rssi_min, rssi_max;
    float    null_db_lltf, null_db_ht;   /* NAN if not measured */
    float    agree_db;
    float    amp_cv_pct;
    float    sat_pct;
    float    payload_id_pct;
    csi_verdict_t verdict;
    char     reason[96];
} csi_summary_t;

/* Start a new window. Keeps the packet-number continuity from `prev`
 * (pass NULL for the very first window). */
void csi_window_start(csi_window_t *w, const csi_window_t *prev);

void csi_window_add_frame(csi_window_t *w);
void csi_window_add(csi_window_t *w, const csi_rec_t *r);
void csi_window_summarize(const csi_window_t *w, csi_summary_t *s);

const char *csi_verdict_str(csi_verdict_t v);

/* HT-LTF sub-carrier index (-28..28, no 0) for slot i of CSI_HT_USED. */
int csi_ht_used_subcarrier(int i);
