/*
 * Simulated radio scene, as a 14-bit ADC behind an 80 MHz receiver would see it.
 *
 * Contents of the band (offsets from the center frequency):
 *   - thermal noise everywhere;
 *   - drone control link: narrowband FSK that hops between 60 channels every 2 ms
 *     (500 hops/s), the typical FHSS pattern of RC links;
 *   - drone video link: continuous 10 MHz wideband signal at +15 MHz;
 *   - Wi-Fi-like interferer: 18 MHz bursts at -25 MHz, on about 15% of the time.
 *
 * A 16-second scenario loops: no drone -> drone powers on far away -> approaches
 * (signals grow by ~18 dB) -> stays close -> leaves -> no drone.
 *
 * These are models of "drone-like" signals, not any real vendor protocol.
 *
 * Cost matters: the generator must produce 80 M samples/s. Gaussian noise, the wideband
 * signals and one symbol of every FSK tone are therefore precomputed into tables; the hot
 * loop only reads them, adds them up and rounds. Tables are padded so the loop never wraps
 * an index, which lets the compiler vectorize it.
 */
#include "rf.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define NOISE_LEN   (1u << 20)
#define BAND_LEN    (1u << 16)
#define NOISE_SCALE 60.0f       /* ADC counts per unit of noise sigma */

#define HOP_SAMPLES  160000     /* 2 ms dwell -> 500 hops/s */
#define SYM_SAMPLES  160        /* 500 ksymbols/s FSK */
#define HOP_CHANNELS 60
#define HOP_FIRST_HZ (-37.5e6)
#define HOP_STEP_HZ  1.25e6
#define FSK_DEV_HZ   200e3

#define VIDEO_HZ     15e6
#define VIDEO_BW_HZ  10e6
#define WIFI_HZ      (-25e6)
#define WIFI_BW_HZ   18e6
#define WIFI_SLOT    80000      /* 1 ms slots; a slot is a burst with WIFI_DUTY_PCT chance */
#define WIFI_DUTY_PCT 15
#define WIFI_AMP     6.0f

_Static_assert(SAMPLES_PER_BUF % SYM_SAMPLES == 0, "buffers must start on a symbol boundary");
_Static_assert(HOP_SAMPLES % SYM_SAMPLES == 0 && WIFI_SLOT % SYM_SAMPLES == 0,
               "hops and Wi-Fi slots must change on symbol boundaries");

#define TONES (HOP_CHANNELS * 2) /* every channel with both FSK frequencies */

static cf_t *noise, *video, *wifi;
static cf_t tone[TONES][SYM_SAMPLES]; /* e^(j*2*pi*f*n/fs), n = 0..SYM_SAMPLES-1 */
static cf_t tone_step[TONES];         /* phase advance over one whole symbol */
static uint64_t seed;
static cf_t phasor = { 1.0f, 0.0f };  /* FSK carrier phase, writer thread only */

/* splitmix64: a stateless hash, so every decision depends only on time and seed. */
static uint64_t hash64(uint64_t x)
{
    x += 0x9E3779B97F4A7C15ull;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
    return x ^ (x >> 31);
}

static double urand(uint64_t *state) /* uniform in (0, 1) */
{
    *state = hash64(*state);
    return ((double)(*state >> 11) + 0.5) / 9007199254740992.0;
}

/* Fills t with a band-limited signal of unit power: random phases on the FFT bins
 * inside [center - bw/2, center + bw/2], then an inverse FFT. */
static int make_band(cf_t *t, double center, double bw, uint64_t *rng)
{
    fft_plan_t p;
    if (fft_init(&p, BAND_LEN))
        return -1;
    memset(t, 0, BAND_LEN * sizeof(*t));
    for (unsigned k = 0; k < BAND_LEN; k++) {
        double f = (k < BAND_LEN / 2 ? (double)k : (double)k - BAND_LEN) * SAMPLE_RATE / BAND_LEN;
        if (fabs(f - center) <= bw / 2) {
            double ph = 2 * M_PI * urand(rng);
            t[k].re = (float)cos(ph);
            t[k].im = (float)sin(ph);
        }
    }
    fft_run(&p, t, 1);
    fft_free(&p);

    double pw = 0;
    for (unsigned k = 0; k < BAND_LEN; k++)
        pw += (double)t[k].re * t[k].re + (double)t[k].im * t[k].im;
    float g = (float)(1.0 / sqrt(pw / BAND_LEN));
    for (unsigned k = 0; k < BAND_LEN; k++) {
        t[k].re *= g;
        t[k].im *= g;
    }
    memcpy(t + BAND_LEN, t, SYM_SAMPLES * sizeof(*t)); /* padding: reads past the end wrap */
    return 0;
}

static double tone_hz(int idx)
{
    return HOP_FIRST_HZ + (idx / 2) * HOP_STEP_HZ + ((idx & 1) ? FSK_DEV_HZ : -FSK_DEV_HZ);
}

int gen_init(uint64_t s)
{
    seed = s;
    noise = malloc(NOISE_LEN * sizeof(*noise));
    video = malloc((BAND_LEN + SYM_SAMPLES) * sizeof(*video));
    wifi = malloc((BAND_LEN + SYM_SAMPLES) * sizeof(*wifi));
    if (!noise || !video || !wifi)
        return -1;

    uint64_t rng = seed;
    for (unsigned k = 0; k < NOISE_LEN; k++) { /* Box-Muller: sigma 1 per component */
        double r = sqrt(-2.0 * log(urand(&rng)));
        double ph = 2 * M_PI * urand(&rng);
        noise[k].re = (float)(r * cos(ph));
        noise[k].im = (float)(r * sin(ph));
    }
    if (make_band(video, VIDEO_HZ, VIDEO_BW_HZ, &rng) || make_band(wifi, WIFI_HZ, WIFI_BW_HZ, &rng))
        return -1;
    for (int t = 0; t < TONES; t++) {
        double w = 2 * M_PI * tone_hz(t) / SAMPLE_RATE;
        for (int n = 0; n < SYM_SAMPLES; n++) {
            tone[t][n].re = (float)cos(w * n);
            tone[t][n].im = (float)sin(w * n);
        }
        tone_step[t].re = (float)cos(w * SYM_SAMPLES);
        tone_step[t].im = (float)sin(w * SYM_SAMPLES);
    }
    return 0;
}

void gen_scenario(uint64_t sample_index, scenario_t *s)
{
    double t = fmod((double)sample_index / SAMPLE_RATE, SCENARIO_SECONDS);
    s->drone_on = t >= 2.0 && t < 14.0;
    s->video_on = t >= 3.0 && t < 13.0;
    if (t < 2.0) {
        s->approach = 0;
        s->phase = "no drone, Wi-Fi only";
    } else if (t < 9.0) {
        s->approach = (t - 2.0) / 7.0;
        s->phase = "drone approaching";
    } else if (t < 11.0) {
        s->approach = 1;
        s->phase = "drone close";
    } else if (t < 14.0) {
        s->approach = (14.0 - t) / 3.0;
        s->phase = "drone leaving";
    } else {
        s->approach = 0;
        s->phase = "no drone, Wi-Fi only";
    }
}

/* Scale, round and clip to 14 bits. Rounding by an offset and clipping on integers keep
 * the loop free of float branches, so the compiler can vectorize it. Valid for |v*scale|
 * below 32768, far above anything the scene produces. */
static inline int16_t to_adc(float v)
{
    int x = (int)(v * NOISE_SCALE + 32768.5f) - 32768;
    x = x > ADC_MAX ? ADC_MAX : x;
    x = x < -ADC_MAX ? -ADC_MAX : x;
    return (int16_t)x;
}

void gen_fill(iq16_t *out, uint64_t sample_index)
{
    scenario_t sc;
    gen_scenario(sample_index, &sc); /* constant within one 3.3 ms buffer */
    float a_ctl = sc.drone_on ? 0.12f * powf(10.0f, (float)sc.approach * 0.9f) : 0.0f;
    float a_vid = sc.video_on ? 2.0f * powf(10.0f, (float)sc.approach * 0.6f) : 0.0f;
    /* a random but contiguous slice of the noise table: no wrap inside the buffer */
    const cf_t *nz = noise + hash64(sample_index ^ seed) % (NOISE_LEN - SAMPLES_PER_BUF);

    for (size_t i = 0; i < SAMPLES_PER_BUF; i += SYM_SAMPLES) {
        uint64_t s = sample_index + i;
        /* Hop channel, FSK bit and Wi-Fi burst are pure functions of time. */
        int t = (int)(hash64((s / HOP_SAMPLES) ^ seed) % HOP_CHANNELS) * 2 +
                (int)(hash64((s / SYM_SAMPLES) ^ seed ^ 0x5A5A) & 1);
        float a_wifi = (hash64((s / WIFI_SLOT) ^ seed ^ 0xC0FFEE) % 100) < WIFI_DUTY_PCT ? WIFI_AMP : 0;

        /* carrier = amplitude * starting phase * precomputed tone */
        float cr = a_ctl * phasor.re, ci = a_ctl * phasor.im;
        const cf_t *tn = tone[t];
        const cf_t *vd = video + (s & (BAND_LEN - 1));
        const cf_t *wf = wifi + (s & (BAND_LEN - 1));
        for (size_t j = 0; j < SYM_SAMPLES; j++) {
            float re = nz[i + j].re + cr * tn[j].re - ci * tn[j].im + a_vid * vd[j].re + a_wifi * wf[j].re;
            float im = nz[i + j].im + cr * tn[j].im + ci * tn[j].re + a_vid * vd[j].im + a_wifi * wf[j].im;
            out[i + j].i = to_adc(re);
            out[i + j].q = to_adc(im);
        }
        /* continuous phase into the next symbol */
        cf_t st = tone_step[t];
        float r2 = phasor.re * st.re - phasor.im * st.im;
        float i2 = phasor.re * st.im + phasor.im * st.re;
        float mag = sqrtf(r2 * r2 + i2 * i2); /* stop rounding drift */
        phasor.re = r2 / mag;
        phasor.im = i2 / mag;
    }
}
