/*
 * Detection and classification of signals in the spectrum.
 *
 * Per block (one short-time spectrum, ~26 us of signal):
 *   1. bins above noise floor + THRESH_DB are "occupied";
 *   2. occupied bins are joined into runs (small gaps are bridged);
 *   3. a short, isolated run is a narrowband signal; a long run is a wideband one.
 *
 * Per window (WINDOW_S of signal):
 *   - narrowband: if it is present most of the time and its frequency keeps jumping,
 *     it is a frequency-hopping (FHSS) link, typical of drone remote control;
 *     if it is present but does not jump, it is a fixed carrier;
 *   - wideband: per-bin occupancy over the window separates continuous signals
 *     (video-like) from bursty ones (Wi-Fi-like).
 *   - verdict "drone": an FHSS control link together with a continuous wideband link.
 *
 * State changes are debounced (DEBOUNCE windows in a row) before an event is raised,
 * so a weak signal near the threshold does not flood the log.
 */
#include "rf.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define THRESH_DB    8.0f  /* occupied if this far above the noise floor */
#define MERGE_GAP    2     /* bridge gaps of up to this many bins inside a run */
#define NARROW_MIN   2     /* single hot bins are noise */
#define NARROW_MAX   20    /* 1.56 MHz */
#define WIDE_MIN     48    /* 3.75 MHz */
#define ISOLATION    8     /* a narrowband run needs this many free bins on each side */
#define HOP_MIN_BINS 10    /* a jump larger than this (780 kHz) counts as a hop; smaller
                              shifts are the FSK modulation inside one channel */
#define MAX_GAP_S    0.4e-3 /* sightings further apart than this are not compared */
#define WINDOW_S     0.25
#define FHSS_PRESENCE 0.3  /* narrowband seen in at least 30% of the blocks */
#define FHSS_MIN_RATE 50.0 /* hops per second */
#define FHSS_MIN_DWELLS 5  /* complete dwells needed in a window to call it hopping */
#define CONT_OCC     0.5   /* wideband bins occupied at least half the time: continuous */
#define BURST_OCC    0.02
#define DEBOUNCE     2
#define MAX_RUNS     256
#define EVENTS       16

typedef struct { int start, end; float peak; } run_t;

static struct {
    /* accumulators of the current window */
    double t_start;
    int buffers, blocks, narrow_blocks, hops;
    int lo_bin, hi_bin;
    double narrow_snr_sum;
    unsigned wide_occ[FFT_N];
    double wide_ratio_sum[FFT_N];
    /* carried across windows */
    int prev_center;     /* last narrowband sighting: center bin, -1 = none */
    double prev_t;       /* ... and its time */
    double last_hop_t;   /* time of the last hop seen with no break in observation since */
    int last_hop_valid;
    double dwell_sum;    /* total length of complete dwells (hop to hop) in the window */
    int dwells;
    det_report_t report;
    /* debounced states: fhss, carrier, continuous wideband, bursty wideband, drone */
    int state[5], pending[5];
    /* event ring */
    char events[EVENTS][160];
    int ev_head, ev_tail;
} d;

static void push_event(double t, const char *sign, const char *text)
{
    snprintf(d.events[d.ev_head], sizeof(d.events[0]), "t=%6.2f s  %s %s", t, sign, text);
    d.ev_head = (d.ev_head + 1) % EVENTS;
    if (d.ev_head == d.ev_tail)
        d.ev_tail = (d.ev_tail + 1) % EVENTS; /* drop the oldest */
}

int det_poll_event(char *buf, size_t len)
{
    if (d.ev_tail == d.ev_head)
        return 0;
    snprintf(buf, len, "%s", d.events[d.ev_tail]);
    d.ev_tail = (d.ev_tail + 1) % EVENTS;
    return 1;
}

static void reset_window(double t)
{
    d.t_start = t;
    d.buffers = d.blocks = d.narrow_blocks = d.hops = 0;
    d.dwell_sum = 0;
    d.dwells = 0;
    d.lo_bin = FFT_N;
    d.hi_bin = -1;
    d.narrow_snr_sum = 0;
    memset(d.wide_occ, 0, sizeof(d.wide_occ));
    memset(d.wide_ratio_sum, 0, sizeof(d.wide_ratio_sum));
}

void det_init(void)
{
    memset(&d, 0, sizeof(d));
    d.prev_center = -1;
    reset_window(0);
}

const det_report_t *det_report(void)
{
    return &d.report;
}

static int find_runs(const float *p, float thr, run_t *runs)
{
    int n = 0, in = 0, gap = 0;
    for (int k = 0; k < FFT_N; k++) {
        if (p[k] > thr) {
            if (!in) {
                if (n == MAX_RUNS)
                    break;
                runs[n].start = k;
                runs[n].peak = 0;
                in = 1;
                n++;
            }
            runs[n - 1].end = k;
            if (p[k] > runs[n - 1].peak)
                runs[n - 1].peak = p[k];
            gap = 0;
        } else if (in && ++gap > MERGE_GAP) {
            in = 0;
        }
    }
    return n;
}

static void analyze_block(const float *p, float floor, float thr, double t)
{
    run_t runs[MAX_RUNS];
    int n = find_runs(p, thr, runs);
    int best = -1;

    for (int r = 0; r < n; r++) {
        int w = runs[r].end - runs[r].start + 1;
        if (w >= NARROW_MIN && w <= NARROW_MAX) {
            int left_free = r == 0 || runs[r].start - runs[r - 1].end > ISOLATION;
            int right_free = r == n - 1 || runs[r + 1].start - runs[r].end > ISOLATION;
            if (left_free && right_free && (best < 0 || runs[r].peak > runs[best].peak))
                best = r;
        } else if (w >= WIDE_MIN) {
            for (int k = runs[r].start; k <= runs[r].end; k++) {
                d.wide_occ[k]++;
                d.wide_ratio_sum[k] += p[k] / floor;
            }
        }
    }

    d.blocks++;
    if (best < 0)
        return;
    int c = (runs[best].start + runs[best].end) / 2;
    d.narrow_blocks++;
    d.narrow_snr_sum += 10.0 * log10(runs[best].peak / floor);
    if (c < d.lo_bin)
        d.lo_bin = c;
    if (c > d.hi_bin)
        d.hi_bin = c;
    /* Hop rate = 1 / average dwell time, using only complete dwells: from one hop to the
     * next with no break in observation. If the signal hops into a channel hidden under a
     * wideband signal, that dwell is simply not measured, so the estimate stays unbiased. */
    if (d.prev_center < 0 || t - d.prev_t > MAX_GAP_S) {
        d.last_hop_valid = 0; /* observation broken */
    } else if (abs(c - d.prev_center) > HOP_MIN_BINS) {
        d.hops++;
        if (d.last_hop_valid) {
            d.dwell_sum += t - d.last_hop_t;
            d.dwells++;
        }
        d.last_hop_t = t;
        d.last_hop_valid = 1;
    }
    d.prev_center = c;
    d.prev_t = t;
}

static void debounce(int i, int now, double t, const char *on_text, const char *off_text)
{
    if (now == d.state[i]) {
        d.pending[i] = 0;
        return;
    }
    if (++d.pending[i] < DEBOUNCE)
        return;
    d.state[i] = now;
    d.pending[i] = 0;
    push_event(t, now ? "+" : "-", now ? on_text : off_text);
}

static void finish_window(double t)
{
    det_report_t *r = &d.report;
    memset(r, 0, sizeof(*r));
    r->t = t;
    if (d.blocks == 0 || d.buffers == 0)
        return;

    /* narrowband */
    double presence = (double)d.narrow_blocks / d.blocks;
    r->narrow_presence = presence;
    r->dwells = d.dwells;
    r->hop_rate = d.dwells > 0 ? d.dwells / d.dwell_sum : 0;
    if (presence >= FHSS_PRESENCE) {
        r->fhss = d.dwells >= FHSS_MIN_DWELLS && r->hop_rate >= FHSS_MIN_RATE;
        r->carrier = !r->fhss;
        r->f_lo_hz = bin_to_hz(d.lo_bin);
        r->f_hi_hz = bin_to_hz(d.hi_bin);
        r->narrow_snr_db = (float)(d.narrow_snr_sum / d.narrow_blocks);
    }

    /* wideband: runs of bins with noticeable occupancy */
    int has_cont = 0, has_burst = 0;
    for (int k = 0; k < FFT_N && r->nbands < DET_MAX_BANDS;) {
        if ((double)d.wide_occ[k] / d.blocks < BURST_OCC) {
            k++;
            continue;
        }
        int s = k;
        double occ_sum = 0, ratio_sum = 0;
        unsigned hits = 0;
        while (k < FFT_N && (double)d.wide_occ[k] / d.blocks >= BURST_OCC) {
            occ_sum += (double)d.wide_occ[k] / d.blocks;
            ratio_sum += d.wide_ratio_sum[k];
            hits += d.wide_occ[k];
            k++;
        }
        int w = k - s;
        if (w < WIDE_MIN / 2)
            continue;
        det_band_t *b = &r->band[r->nbands++];
        b->center_hz = bin_to_hz((s + k - 1) / 2.0);
        b->width_hz = w * BIN_HZ;
        b->continuous = occ_sum / w >= CONT_OCC;
        b->snr_db = (float)(10.0 * log10(ratio_sum / hits));
        if (b->continuous)
            has_cont = 1;
        else
            has_burst = 1;
    }
    r->drone = r->fhss && has_cont;

    /* events */
    char text[128];
    snprintf(text, sizeof(text), "FHSS control link: ~%.0f hops/s over %+.1f..%+.1f MHz, SNR %.0f dB",
             r->hop_rate, r->f_lo_hz / 1e6, r->f_hi_hz / 1e6, r->narrow_snr_db);
    debounce(0, r->fhss, t, text, "FHSS control link lost");
    debounce(1, r->carrier, t, "fixed narrowband carrier", "fixed narrowband carrier lost");
    text[0] = 0;
    for (int i = 0; i < r->nbands; i++)
        if (r->band[i].continuous) {
            snprintf(text, sizeof(text), "continuous wideband %.1f MHz @ %+.1f MHz (video-like), SNR %.0f dB",
                     r->band[i].width_hz / 1e6, r->band[i].center_hz / 1e6, r->band[i].snr_db);
            break;
        }
    debounce(2, has_cont, t, text, "continuous wideband signal lost");
    for (int i = 0; i < r->nbands; i++)
        if (!r->band[i].continuous) {
            snprintf(text, sizeof(text), "bursty wideband %.1f MHz @ %+.1f MHz (Wi-Fi-like)",
                     r->band[i].width_hz / 1e6, r->band[i].center_hz / 1e6);
            break;
        }
    debounce(3, has_burst, t, text, "bursty wideband signal gone");
    debounce(4, r->drone, t, "DRONE DETECTED: control link + video link", "drone signals gone");
}

void det_buffer(const float *blocks, int nblocks, float floor, double t_end)
{
    /* Time of each block: dropped buffers leave a time gap, so no jump is counted across it. */
    double t0 = t_end - BUF_SECONDS, frame_s = FFT_N / SAMPLE_RATE;

    float thr = floor * powf(10.0f, THRESH_DB / 10.0f);
    for (int b = 0; b < nblocks; b++)
        analyze_block(blocks + (size_t)b * FFT_N, floor, thr, t0 + dsp_block_frame(b, nblocks) * frame_s);
    d.buffers++;

    if (t_end - d.t_start >= WINDOW_S) {
        finish_window(t_end);
        reset_window(t_end);
    }
}
