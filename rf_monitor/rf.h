#ifndef RF_H
#define RF_H

/*
 * RF monitor demo: a simulated 80 MHz receiver ("virtual ADC") streams I/Q samples
 * through 1 MB slots (the test task's double buffer, or ring_buffer.h with N slots)
 * to a DSP thread that computes spectra and detects drone-like
 * signals, and a display thread draws a waterfall in the terminal.
 */
#include <stddef.h>
#include <stdint.h>

#include "ring_buffer.h"

/* ---- stream format ---- */
#define SAMPLE_RATE     80e6                     /* complex samples per second (80 MHz band) */
#define FFT_N           1024                     /* FFT size: 78.125 kHz per bin */
#define FRAMES_PER_BUF  255                      /* FFT frames that fit into one 1 MB buffer */
#define SAMPLES_PER_BUF (FFT_N * FRAMES_PER_BUF) /* 261120 samples = 3.264 ms of signal */
#define BUF_SECONDS     (SAMPLES_PER_BUF / SAMPLE_RATE)
#define BIN_HZ          (SAMPLE_RATE / FFT_N)
#define ADC_MAX         8191                     /* 14-bit signed ADC, stored in int16 */

typedef struct { float re, im; } cf_t;
typedef struct { int16_t i, q; } iq16_t;

/* Packet = header + SAMPLES_PER_BUF I/Q samples. */
typedef struct {
    uint64_t seq;          /* buffer number; gaps mean dropped buffers */
    uint64_t sample_index; /* index of the first sample since the start of the stream */
    uint64_t t_write_ns;   /* CLOCK_MONOTONIC when the buffer was handed to the reader */
    uint64_t reserved;
} rf_hdr_t;

_Static_assert(sizeof(rf_hdr_t) + SAMPLES_PER_BUF * sizeof(iq16_t) <= RB_SLOT_SIZE,
               "a packet must fit into one buffer");

/* Bin index (0..FFT_N-1, DC in the middle) -> frequency offset in Hz. */
static inline double bin_to_hz(double bin) { return (bin - FFT_N / 2) * BIN_HZ; }

/* ---- signal_gen.c: the simulated radio scene ---- */
typedef struct {
    int drone_on;    /* control link (FHSS) transmitting */
    int video_on;    /* video link transmitting */
    double approach; /* 0 = far, 1 = closest */
    const char *phase;
} scenario_t;

int  gen_init(uint64_t seed);
void gen_fill(iq16_t *out, uint64_t sample_index); /* writes SAMPLES_PER_BUF samples */
void gen_scenario(uint64_t sample_index, scenario_t *s);
#define SCENARIO_SECONDS 16.0

/* ---- dsp.c: FFT and spectra ---- */
typedef struct {
    int n;
    cf_t *tw;      /* twiddle factors, n/2 */
    unsigned *rev; /* bit-reversal permutation, n */
} fft_plan_t;

int   fft_init(fft_plan_t *p, int n); /* n must be a power of two */
void  fft_free(fft_plan_t *p);
void  fft_run(const fft_plan_t *p, cf_t *x, int inverse);
int   dsp_init(void);
void  dsp_free(void);
/* Power spectra of nblocks evenly spaced blocks (2 averaged FFT frames each),
 * DC-centered, written to out[nblocks][FFT_N]. */
void  dsp_block_spectra(const iq16_t *samples, int nblocks, float *out);
void  dsp_block_spectra_range(const iq16_t *samples, int b0, int b1, int nblocks, float *out);

/* ---- dsp_pool.c: spectra on several cores ---- */

#define POOL_MAX_THREADS 4
/* Starts nthreads - 1 helper threads (the caller is the first one). on_start(i) runs in
 * helper i (1..nthreads-1) before it starts, e.g. to pin it. 0 on success. */
int  pool_start(int nthreads, void (*on_start)(int helper));
/* Same result as dsp_block_spectra, with the blocks split between the threads. */
void pool_spectra(const iq16_t *samples, int nblocks, float *out);
void pool_stop(void);
float dsp_median(const float *x, int n);
#define DSP_MAX_BLOCKS (FRAMES_PER_BUF / 2)
/* First frame of block b: blocks are spread evenly over the whole buffer. */
static inline int dsp_block_frame(int b, int nblocks) { return b * (FRAMES_PER_BUF - 1) / nblocks; }

/* ---- detect.c: signal detection and classification ---- */
#define DET_MAX_BANDS 8

typedef struct {
    double center_hz, width_hz;
    int continuous; /* 1 = always on (video-like), 0 = bursty (Wi-Fi-like) */
    float snr_db;
} det_band_t;

typedef struct {
    double t;                  /* simulated time at the end of the window */
    int fhss;                  /* frequency-hopping narrowband signal present */
    int carrier;               /* narrowband signal that does not hop */
    double hop_rate;           /* hops per second */
    double f_lo_hz, f_hi_hz;   /* range covered by the hops */
    float narrow_snr_db;
    double narrow_presence;    /* share of blocks with a narrowband sighting */
    int dwells;                /* complete dwells (hop to hop) measured in the window */
    int nbands;
    det_band_t band[DET_MAX_BANDS];
    int drone;                 /* verdict: control link + continuous wideband link */
} det_report_t;

void det_init(void);
/* Feed one buffer of block spectra; t_end = simulated time at the end of the buffer. */
void det_buffer(const float *blocks, int nblocks, float floor, double t_end);
const det_report_t *det_report(void);          /* last finished window */
int  det_poll_event(char *buf, size_t len);     /* 1 if an event was returned */

/* ---- display.c: terminal waterfall ---- */
int  disp_init(void);  /* 0 on success */
int  disp_cols(void);
void disp_row(const float *spectrum, float floor);
void disp_status(const char *const *lines, int n);
void disp_close(void);
#define DISP_STATUS_LINES 5

#endif /* RF_H */
