/*
 * FFT and power spectra.
 *
 * A plain iterative radix-2 FFT with precomputed twiddles and bit-reversal table:
 * no external libraries, easy to read. FFTW or a vendor DSP library (or the FPGA,
 * in a real sensor) would be several times faster.
 */
#include "rf.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

int fft_init(fft_plan_t *p, int n)
{
    if (n < 2 || (n & (n - 1)))
        return -1;
    p->n = n;
    p->tw = malloc((size_t)n / 2 * sizeof(*p->tw));
    p->rev = malloc((size_t)n * sizeof(*p->rev));
    if (!p->tw || !p->rev) {
        fft_free(p);
        return -1;
    }
    for (int k = 0; k < n / 2; k++) {
        p->tw[k].re = (float)cos(-2 * M_PI * k / n);
        p->tw[k].im = (float)sin(-2 * M_PI * k / n);
    }
    int bits = 0;
    while ((1 << bits) < n)
        bits++;
    for (int i = 0; i < n; i++) {
        unsigned r = 0;
        for (int b = 0; b < bits; b++)
            if (i & (1 << b))
                r |= 1u << (bits - 1 - b);
        p->rev[i] = r;
    }
    return 0;
}

void fft_free(fft_plan_t *p)
{
    free(p->tw);
    free(p->rev);
    p->tw = NULL;
    p->rev = NULL;
}

/* In place. inverse = 1 gives the unnormalized inverse transform. */
void fft_run(const fft_plan_t *p, cf_t *x, int inverse)
{
    int n = p->n;
    for (int i = 0; i < n; i++) {
        unsigned j = p->rev[i];
        if ((unsigned)i < j) {
            cf_t t = x[i];
            x[i] = x[j];
            x[j] = t;
        }
    }
    for (int len = 2; len <= n; len <<= 1) {
        int half = len / 2, step = n / len;
        for (int i = 0; i < n; i += len) {
            for (int k = 0; k < half; k++) {
                cf_t w = p->tw[k * step];
                if (inverse)
                    w.im = -w.im;
                cf_t u = x[i + k], v = x[i + k + half];
                cf_t t = { v.re * w.re - v.im * w.im, v.re * w.im + v.im * w.re };
                x[i + k].re = u.re + t.re;
                x[i + k].im = u.im + t.im;
                x[i + k + half].re = u.re - t.re;
                x[i + k + half].im = u.im - t.im;
            }
        }
    }
}

/* ---- spectra for the reader thread ---- */

static fft_plan_t plan; /* read-only after dsp_init: shared by all DSP threads */
static float window[FFT_N]; /* Hann: lower sidelobes, so a strong signal does not smear */

int dsp_init(void)
{
    for (int k = 0; k < FFT_N; k++)
        window[k] = (float)(0.5 - 0.5 * cos(2 * M_PI * k / FFT_N));
    return fft_init(&plan, FFT_N);
}

void dsp_free(void)
{
    fft_free(&plan);
}

/*
 * The buffer holds FRAMES_PER_BUF frames (12.8 us each). Computing all 255 FFTs per
 * 3.3 ms buffer would load a core almost fully, so only nblocks evenly spaced blocks
 * are analyzed; each block averages 2 adjacent frames to reduce noise variance.
 * With the default 64 blocks one starts every ~51 us (~102 us with -k 32), so every
 * 2 ms hop is seen many times.
 */
void dsp_block_spectra(const iq16_t *samples, int nblocks, float *out)
{
    dsp_block_spectra_range(samples, 0, nblocks, nblocks, out);
}

/* Blocks b0..b1-1 only. Blocks are independent, so threads can share the work (dsp_pool.c). */
void dsp_block_spectra_range(const iq16_t *samples, int b0, int b1, int nblocks, float *out)
{
    cf_t frame[FFT_N]; /* per call: several threads may run this at once */
    for (int b = b0; b < b1; b++) {
        float *pw = out + (size_t)b * FFT_N;
        memset(pw, 0, FFT_N * sizeof(*pw));
        for (int f = 0; f < 2; f++) {
            const iq16_t *s = samples + (size_t)(dsp_block_frame(b, nblocks) + f) * FFT_N;
            for (int k = 0; k < FFT_N; k++) {
                frame[k].re = s[k].i * window[k];
                frame[k].im = s[k].q * window[k];
            }
            fft_run(&plan, frame, 0);
            for (int k = 0; k < FFT_N; k++) { /* fftshift: DC to the middle */
                float p2 = frame[k].re * frame[k].re + frame[k].im * frame[k].im;
                pw[(k + FFT_N / 2) % FFT_N] += 0.5f * p2;
            }
        }
    }
}

static int cmp_float(const void *a, const void *b)
{
    float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

/* The median of the spectrum is a robust noise floor: signals occupy a minority of bins. */
float dsp_median(const float *x, int n)
{
    float tmp[FFT_N];
    if (n > FFT_N)
        n = FFT_N;
    memcpy(tmp, x, (size_t)n * sizeof(*tmp));
    qsort(tmp, (size_t)n, sizeof(*tmp), cmp_float);
    return tmp[n / 2];
}
