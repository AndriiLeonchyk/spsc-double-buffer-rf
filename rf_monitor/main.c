/*
 * RF monitor: threads connected by 1 MB slots, in one of two ways (-n):
 *   -n 2      the double buffer of the test task itself (../shared_buffers);
 *   -n 3..16  a ring of N slots (ring_buffer.h): the same acquire/release protocol with
 *             more slack for short stalls, and a reader that sleeps on a futex.
 *
 *   "adc" (writer)  produces one buffer of I/Q samples every 3.264 ms of simulated time,
 *                   straight into a free slot (zero-copy). Like a real ADC it cannot wait:
 *                   if every slot is still busy at its deadline, the buffer is dropped
 *                   and counted as an overrun.
 *   "dsp" (reader)  waits for a committed slot, takes it in place (zero-copy),
 *                   computes spectra (shared with helper threads, -j), releases the
 *                   slot, then runs detection and prepares waterfall rows.
 *   "display"       draws those rows in the terminal. A terminal can be slow to take
 *                   output; in its own thread that slows only the picture, never the DSP.
 *                   The DSP thread hands rows over with a try-lock: if the display is
 *                   still busy, the DSP keeps adding to the same row (max-hold) and offers
 *                   it again on the next buffer, so it never waits for the terminal.
 *
 * Options:
 *   -s SPEED  time scale: 1 = real time (80 MS/s, default), 0.1 = slow motion,
 *             0 = as fast as possible (lossless benchmark: the writer waits instead of dropping)
 *   -t SEC    stop after SEC seconds of simulated signal (default: run until Ctrl+C)
 *   -o SEC    start the 16 s scenario at this second (e.g. -o 8: the drone is already close)
 *   -q        no waterfall: print detection events and a summary (for logs and CI)
 *   -k N      analyzed blocks per buffer, 1..127 (default 64)
 *   -n N      slots, 2..16 (default 4; 2 = the test task's double buffer)
 *   -j N      threads computing spectra, 1..4 (default 2): "dsp" and helpers "dsp1".. (dsp_pool.c)
 *   -c        check mode: compare detections with the scenario's ground truth and exit
 *             with status 1 if they disagree (used by make test and CI)
 *   -r        real-time setup: pin "adc", "dsp" and the dsp helpers to separate physical
 *             cores, keep "display" off them at a lower priority, and ask for SCHED_FIFO
 *             for all but "display" when pacing in real time. SCHED_FIFO needs permission (root,
 *             CAP_SYS_NICE or an rtprio limit); without it the run goes on without it.
 */
#define _GNU_SOURCE /* pthread_setname_np, CPU_SET, gettid */
#include "rf.h"

#include <pthread.h>
#include <sched.h>
#include <math.h>
#include <signal.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "shared_buffers.h"

#include <sys/resource.h>
#include <unistd.h>

static double speed = 1.0, limit_s, offset_s;
static int headless, nblocks = 64, check, rt, nslots = 4, njobs = 2;

static atomic_int stop, writer_done, resized;
static unsigned long written;                   /* writer only */
static atomic_ulong drops;                      /* written by the writer, shown by the reader */
static unsigned long processed, gaps;           /* reader only */
static uint64_t t_start_ns, t_end_ns;

/*
 * Per-buffer DSP time and latency for the summary, as histograms with 1 us bins: fixed
 * size, allocated before the threads start, so the DSP thread never allocates memory and
 * a run of any length uses the same 1.6 MB. The last bin collects everything >= 100 ms.
 */
#define HIST_US 100000
static unsigned long proc_hist[HIST_US + 1], lat_hist[HIST_US + 1]; /* reader only */
static double proc_sum_us, lat_sum_us;
/* One waterfall row and its status text, passed from the DSP thread to the display thread. */
typedef struct {
    float row[FFT_N];
    float floor;
    char status[DISP_STATUS_LINES][320];
} frame_t;

static struct {
    pthread_mutex_t lock;
    pthread_cond_t ready;
    frame_t frame;
    int fresh; /* a frame is waiting to be drawn */
    int quit;  /* the DSP thread has finished */
} mbox = { .lock = PTHREAD_MUTEX_INITIALIZER, .ready = PTHREAD_COND_INITIALIZER };

/* ---- the buffer between adc and dsp: the test task's double buffer or the ring ---- */

_Static_assert(BUFF_SIZE == RB_SLOT_SIZE, "both buffers carry the same 1 MB packets");

static int use_ring(void)
{
    return nslots > 2;
}

static void *buf_acquire_write(void)
{
    return use_ring() ? rb_acquire_write() : acquire_write();
}

static void buf_commit_write(void)
{
    if (use_ring())
        rb_commit_write();
    else
        commit_write();
}

static const void *buf_acquire_read(void)
{
    return use_ring() ? rb_acquire_read() : acquire_read();
}

static void buf_release_read(void)
{
    if (use_ring())
        rb_release_read();
    else
        release_read();
}

/* Reader idle: the ring sleeps on a futex until a commit; the double buffer of the test
 * task has a non-blocking API only, so it polls with short sleeps, as the task intends. */
static void buf_wait_readable(void)
{
    if (use_ring()) {
        rb_wait_readable(50000000L); /* the timeout only bounds a missed final wake-up */
    } else {
        struct timespec ts = { 0, 100000 };
        nanosleep(&ts, NULL);
    }
}

/* ---- -r: CPU pinning and priorities ---- */

/* adc, dsp, the dsp helpers 1..POOL_MAX_THREADS-1 (dsp_pool.c), then display */
enum { ROLE_ADC, ROLE_DSP, ROLE_DISPLAY = 1 + POOL_MAX_THREADS, NROLES };
static int cpu_of[NROLES] = { -1, -1, -1, -1, -1, -1 }; /* -1 = not pinned */
static atomic_int fifo_asked, fifo_granted;              /* SCHED_FIFO requests / successes */
static atomic_int fifo_errno;                            /* why SCHED_FIFO was denied */

/*
 * Gives adc, dsp and each dsp helper a physical core of its own. Intel and AMD on Linux
 * usually number the hyperthread siblings i and i + N/2 (check: /sys/devices/system/cpu/
 * cpu0/topology/thread_siblings_list), so the cores are taken from the top of the first
 * half, and their siblings are kept free of our other threads. Core 0 stays for the rest
 * of the system; a thread that does not get a core runs unpinned.
 */
static void choose_cpus(void)
{
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    if (n < 4)
        return; /* too few cores to set any aside */
    int next = (int)(n / 2) - 1;
    cpu_of[ROLE_DSP] = next--;
    cpu_of[ROLE_ADC] = next--;
    for (int h = 1; h < njobs && next >= 1; h++)
        cpu_of[ROLE_DSP + h] = next--;
}

static void setup_thread(int role)
{
    if (!rt)
        return;
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    cpu_set_t set;
    CPU_ZERO(&set);
    if (role == ROLE_DISPLAY) {
        /* everything except the reserved cores and their hyperthread siblings */
        for (int c = 0; c < n && c < CPU_SETSIZE; c++)
            CPU_SET(c, &set);
        for (int r = 0; r < ROLE_DISPLAY; r++)
            if (cpu_of[r] >= 0) {
                CPU_CLR(cpu_of[r], &set);
                CPU_CLR(cpu_of[r] + (int)(n / 2), &set);
            }
        setpriority(PRIO_PROCESS, (id_t)gettid(), 10); /* lower priority needs no permission */
    } else if (cpu_of[role] >= 0) {
        CPU_SET(cpu_of[role], &set);
    }
    if (CPU_COUNT(&set))
        pthread_setaffinity_np(pthread_self(), sizeof(set), &set);

    if (role != ROLE_DISPLAY && speed > 0) { /* never SCHED_FIFO for a busy-waiting -s 0 */
        /* adc above the dsp threads: it is short and must meet its 3.264 ms deadlines */
        struct sched_param sp = { .sched_priority = role == ROLE_ADC ? 60 : 50 };
        atomic_fetch_add(&fifo_asked, 1);
        int err = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
        if (err)
            atomic_store(&fifo_errno, err);
        else
            atomic_fetch_add(&fifo_granted, 1);
    }
}

static void setup_helper(int helper)
{
    setup_thread(ROLE_DSP + helper);
}

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void sleep_until(uint64_t t)
{
    struct timespec ts = { (time_t)(t / 1000000000ull), (long)(t % 1000000000ull) };
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) != 0 && !stop)
        ;
}

static void on_signal(int sig)
{
    if (sig == SIGWINCH)
        resized = 1; /* the terminal changed size: redraw the layout */
    else
        stop = 1;
}

/* Appends to a fixed-size buffer and never writes past its end, even if the text is cut. */
static void append(char *buf, size_t size, const char *fmt, ...)
{
    size_t len = strlen(buf);
    if (len + 1 >= size)
        return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf + len, size - len, fmt, ap);
    va_end(ap);
}

/* ---- check mode: detections against the scenario's ground truth ---- */

static struct {
    int close, close_drone;     /* windows with the drone close; ... with the verdict "drone" */
    int empty, empty_drone;     /* windows with no drone at all; ... with a false verdict */
    int total, wifi;            /* all windows; ... with the Wi-Fi-like interferer found */
    double hop_sum, hop_err_sum; /* hop rate while close, and its error against 500 */
    int hop_n;
    double presence_sum;        /* narrowband sightings while close (share of blocks) */
    int dwell_sum;              /* complete dwells measured while close */
    int on, on_fhss;            /* windows with the drone on at any distance; ... FHSS found */
    int empty_narrow;           /* windows without a drone that still report FHSS or a carrier */
    double last_t;
} chk = { .last_t = -1 };

static void check_window(const det_report_t *r)
{
    if (r->t == chk.last_t || r->t < 0.3)
        return; /* same window as before, or the short first window */
    chk.last_t = r->t;
    double ts = fmod(r->t, SCENARIO_SECONDS); /* end of the 0.25 s window */
    scenario_t sc;
    gen_scenario((uint64_t)((r->t - 0.125) * SAMPLE_RATE), &sc);

    chk.total++;
    for (int i = 0; i < r->nbands; i++)
        if (!r->band[i].continuous) {
            chk.wifi++;
            break;
        }
    if (sc.drone_on) {
        chk.on++;
        chk.on_fhss += r->fhss;
    }
    if (sc.drone_on && sc.video_on && sc.approach >= 0.6) {
        chk.close++;
        chk.close_drone += r->drone;
        chk.presence_sum += r->narrow_presence;
        chk.dwell_sum += r->dwells;
        if (r->fhss) {
            chk.hop_sum += r->hop_rate;
            chk.hop_err_sum += fabs(r->hop_rate - 500.0);
            chk.hop_n++;
        }
    } else if ((ts >= 14.5 || ts < 2.0) && !sc.drone_on) { /* whole window without the drone */
        chk.empty++;
        chk.empty_drone += r->drone;
        chk.empty_narrow += r->fhss || r->carrier;
    }
}

static int check_report(void)
{
    int ok = 1;
    double hop = chk.hop_n ? chk.hop_sum / chk.hop_n : 0;
#define CHECK(cond, ...)                                     \
    do {                                                     \
        int pass_ = (cond);                                  \
        ok &= pass_;                                         \
        printf("  [%s] ", pass_ ? "PASS" : "FAIL");          \
        printf(__VA_ARGS__);                                 \
        printf("\n");                                        \
    } while (0)
    printf("\ncheck against ground truth (%d windows of 0.25 s):\n", chk.total);
    CHECK(chk.close > 0 && chk.close_drone >= 0.9 * chk.close,
          "drone close: verdict DRONE in %d of %d windows (need 90%%)", chk.close_drone, chk.close);
    CHECK(chk.empty > 0 && chk.empty_drone <= 0.05 * chk.empty,
          "no drone: false DRONE verdict in %d of %d windows (allow 5%%)", chk.empty_drone, chk.empty);
    CHECK(hop >= 400 && hop <= 600, "hop rate while close: %.0f hops/s (true 500, allow 400..600)", hop);
    CHECK(chk.empty > 0 && chk.empty_narrow <= 0.05 * chk.empty,
          "no drone: false FHSS or carrier in %d of %d windows (allow 5%%)", chk.empty_narrow,
          chk.empty);
    CHECK(chk.total > 0 && chk.wifi >= 0.8 * chk.total,
          "Wi-Fi-like interferer found in %d of %d windows (need 80%%)", chk.wifi, chk.total);
    if (speed == 0)
        CHECK(drops == 0 && gaps == 0, "lossless mode: %lu drops, %lu sequence gaps (need 0)",
              (unsigned long)drops, gaps);
#undef CHECK
    if (chk.close)
        printf("  info: while close, control link seen in %.0f%% of blocks, %.0f complete dwells"
               " per window, hop rate error %.0f hops/s on average\n",
               100 * chk.presence_sum / chk.close, (double)chk.dwell_sum / chk.close,
               chk.hop_n ? chk.hop_err_sum / chk.hop_n : 0.0);
    if (chk.on)
        printf("  info: drone on (any distance): FHSS found in %d of %d windows\n", chk.on_fhss,
               chk.on);
    if (chk.close == 0 || chk.empty == 0)
        printf("  note: run at least one full scenario (-t 16 or more)\n");
    printf("CHECK: %s\n", ok ? "PASS" : "FAIL");
    return ok;
}

static void *adc_thread(void *arg)
{
    (void)arg;
    pthread_setname_np(pthread_self(), "adc");
    setup_thread(ROLE_ADC);
    uint64_t limit = limit_s > 0 ? (uint64_t)(limit_s / BUF_SECONDS + 0.5) : UINT64_MAX;
    uint64_t first = (uint64_t)(offset_s / BUF_SECONDS + 0.5); /* scenario start offset */

    for (uint64_t seq = 0; seq < limit && !stop; seq++) {
        if (speed > 0) /* the buffer is "captured" at the end of its time slot */
            sleep_until(t_start_ns + (uint64_t)((seq + 1) * BUF_SECONDS / speed * 1e9));

        unsigned char *slot;
        while ((slot = buf_acquire_write()) == NULL && speed == 0 && !stop)
            sched_yield(); /* benchmark mode: lossless, wait for the reader */
        if (!slot) {
            /* overrun: the ADC cannot pause, this buffer is lost */
            atomic_fetch_add_explicit(&drops, 1, memory_order_relaxed);
            continue;
        }
        rf_hdr_t h = { .seq = seq, .sample_index = (first + seq) * SAMPLES_PER_BUF };
        gen_fill((iq16_t *)(slot + sizeof(h)), h.sample_index);
        h.t_write_ns = now_ns();
        memcpy(slot, &h, sizeof(h));
        buf_commit_write();
        written++;
    }
    atomic_store_explicit(&writer_done, 1, memory_order_release);
    if (use_ring())
        rb_wake_reader(); /* the reader may be asleep waiting for a slot that will not come */
    return NULL;
}

static int cmp_double(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

static double percentile(double *v, size_t n, double p)
{
    if (!n)
        return 0;
    qsort(v, n, sizeof(*v), cmp_double);
    size_t i = (size_t)(p * (double)(n - 1) + 0.5);
    return v[i];
}

static void hist_add(unsigned long *h, double us)
{
    long i = us > 0 ? (long)us : 0;
    h[i < HIST_US ? i : HIST_US]++;
}

/* Same rank as percentile() above: the value at position round(p * (n - 1)). */
static double hist_percentile(const unsigned long *h, unsigned long n, double p)
{
    if (!n)
        return 0;
    unsigned long rank = (unsigned long)(p * (double)(n - 1) + 0.5), seen = 0;
    for (long i = 0; i < HIST_US; i++) {
        seen += h[i];
        if (seen > rank)
            return (double)i;
    }
    return HIST_US;
}

static void record(double proc, double lat)
{
    hist_add(proc_hist, proc);
    hist_add(lat_hist, lat);
    proc_sum_us += proc;
    lat_sum_us += lat;
}

static void status_lines(char l[DISP_STATUS_LINES][320], const scenario_t *sc, double t_sim,
                         double load, double lat_p99_ms, const char *last_event)
{
    const det_report_t *r = det_report();

    snprintf(l[0], sizeof(l[0]), " t = %6.2f s   scenario (ground truth): %-22s  speed %.2gx",
             t_sim, sc->phase, speed);
    snprintf(l[1], sizeof(l[1]),
             " pipeline: %lu buffers, dropped %lu, DSP load %3.0f%%, latency p99 %.2f ms", processed,
             atomic_load_explicit(&drops, memory_order_relaxed), load * 100, lat_p99_ms);

    snprintf(l[2], sizeof(l[2]), " detected:");
    if (r->fhss)
        append(l[2], sizeof(l[2]), " FHSS %.0f hops/s, SNR %.0f dB |", r->hop_rate, r->narrow_snr_db);
    if (r->carrier)
        append(l[2], sizeof(l[2]), " fixed carrier |");
    for (int i = 0; i < r->nbands; i++)
        append(l[2], sizeof(l[2]), " %s %.0f MHz @ %+.0f MHz |",
               r->band[i].continuous ? "video-like" : "Wi-Fi-like", r->band[i].width_hz / 1e6,
               r->band[i].center_hz / 1e6);
    if (!r->fhss && !r->carrier && !r->nbands)
        append(l[2], sizeof(l[2]), " nothing above the noise floor");

    snprintf(l[3], sizeof(l[3]), "%s", r->drone ? " \x1b[1;97;41m VERDICT: DRONE (control + video link) "
                                               : " \x1b[1;30;42m VERDICT: no drone ");
    snprintf(l[4], sizeof(l[4]), " last event: %s", last_event);
}

/* Hands a frame to the display thread without ever waiting. 1 if it was taken. */
static int offer_frame(const frame_t *f)
{
    if (pthread_mutex_trylock(&mbox.lock) != 0)
        return 0;
    int taken = !mbox.fresh;
    if (taken) {
        mbox.frame = *f;
        mbox.fresh = 1;
        pthread_cond_signal(&mbox.ready);
    }
    pthread_mutex_unlock(&mbox.lock);
    return taken;
}

static void *display_thread(void *arg)
{
    (void)arg;
    pthread_setname_np(pthread_self(), "display");
    setup_thread(ROLE_DISPLAY);
    static frame_t f; /* static: keeps this thread's stack small */
    int draw = 1;     /* off while the terminal is too small after a resize */

    for (;;) {
        pthread_mutex_lock(&mbox.lock);
        while (!mbox.fresh && !mbox.quit) {
            struct timespec ts;
            clock_gettime(CLOCK_REALTIME, &ts);
            ts.tv_nsec += 100000000; /* wake up now and then to notice a resize */
            if (ts.tv_nsec >= 1000000000) {
                ts.tv_sec++;
                ts.tv_nsec -= 1000000000;
            }
            pthread_cond_timedwait(&mbox.ready, &mbox.lock, &ts);
            if (resized)
                break;
        }
        int have = mbox.fresh, quit = mbox.quit;
        if (have)
            f = mbox.frame;
        mbox.fresh = 0;
        pthread_mutex_unlock(&mbox.lock);

        /* slow terminal I/O happens here, with no lock held */
        if (resized) {
            resized = 0;
            disp_close();
            draw = disp_init() == 0;
        }
        if (have && draw) {
            const char *lines[DISP_STATUS_LINES];
            for (int i = 0; i < DISP_STATUS_LINES; i++)
                lines[i] = f.status[i];
            disp_row(f.row, f.floor);
            disp_status(lines, DISP_STATUS_LINES);
        }
        if (quit && !have)
            return NULL;
    }
}

static void *dsp_thread(void *arg)
{
    (void)arg;
    pthread_setname_np(pthread_self(), "dsp");
    setup_thread(ROLE_DSP);
    float *blocks = malloc((size_t)nblocks * FFT_N * sizeof(*blocks));
    float avg[FFT_N];
    static frame_t fr; /* the row being collected (static: 5 KB off the stack) */
    if (!blocks) {
        perror("malloc");
        exit(1);
    }
    char last_event[160] = "-", ev[160];
    uint64_t last_row_ns = 0, prev_seq = 0;
    float row_floor = 0;
    int row_buffers = 0;
    double busy_us = 0, slot_us = 0; /* for the DSP load over the last status period */
    double lat_recent[512];
    int lat_n = 0;

    for (;;) {
        int done = atomic_load_explicit(&writer_done, memory_order_acquire);
        const unsigned char *slot = buf_acquire_read();
        if (!slot) {
            if (done)
                break;
            buf_wait_readable();
            continue;
        }
        uint64_t t0 = now_ns();
        rf_hdr_t h;
        memcpy(&h, slot, sizeof(h));
        pool_spectra((const iq16_t *)(slot + sizeof(h)), nblocks, blocks);
        buf_release_read(); /* samples are no longer needed: free the slot for the ADC early */

        if (processed && h.seq != prev_seq + 1)
            gaps++;
        prev_seq = h.seq;
        for (int k = 0; k < FFT_N; k++) {
            float s = 0;
            for (int b = 0; b < nblocks; b++)
                s += blocks[(size_t)b * FFT_N + k];
            avg[k] = s / nblocks;
        }
        float floor = dsp_median(avg, FFT_N);
        double t_sim = (double)(h.sample_index + SAMPLES_PER_BUF) / SAMPLE_RATE;
        det_buffer(blocks, nblocks, floor, t_sim);

        if (check)
            check_window(det_report());
        while (det_poll_event(ev, sizeof(ev))) {
            if (headless)
                printf("%s\n", ev);
            snprintf(last_event, sizeof(last_event), "%s", ev);
        }

        uint64_t t1 = now_ns();
        double proc = (t1 - t0) / 1e3, lat = (t1 - h.t_write_ns) / 1e3;
        record(proc, lat);
        processed++;
        busy_us += proc;
        slot_us += BUF_SECONDS * 1e6 / (speed > 0 ? speed : 1);
        lat_recent[lat_n++ % 512] = lat;

        if (headless)
            continue;
        /* one waterfall row per ~40 ms of wall time: max-hold over the buffers in between */
        for (int k = 0; k < FFT_N; k++)
            if (avg[k] > fr.row[k])
                fr.row[k] = avg[k];
        row_floor += floor;
        row_buffers++;
        if (t1 - last_row_ns >= 40000000ull) {
            scenario_t sc;
            gen_scenario(h.sample_index, &sc);
            int n = lat_n < 512 ? lat_n : 512;
            double tmp[512];
            memcpy(tmp, lat_recent, (size_t)n * sizeof(*tmp));
            fr.floor = row_floor / row_buffers;
            status_lines(fr.status, &sc, t_sim, busy_us / slot_us,
                         percentile(tmp, (size_t)n, 0.99) / 1e3, last_event);
            if (offer_frame(&fr)) { /* else: display busy, keep collecting into this row */
                memset(fr.row, 0, sizeof(fr.row));
                row_floor = 0;
                row_buffers = 0;
                last_row_ns = t1;
            }
        }
    }
    free(blocks);
    pthread_mutex_lock(&mbox.lock);
    mbox.quit = 1;
    pthread_cond_signal(&mbox.ready);
    pthread_mutex_unlock(&mbox.lock);
    return NULL;
}

int main(int argc, char **argv)
{
    int opt;
    while ((opt = getopt(argc, argv, "s:t:o:qk:n:j:crh")) != -1) {
        switch (opt) {
        case 's': speed = atof(optarg); break;
        case 't': limit_s = atof(optarg); break;
        case 'o': offset_s = atof(optarg); break;
        case 'q': headless = 1; break;
        case 'k': nblocks = atoi(optarg); break;
        case 'n': nslots = atoi(optarg); break;
        case 'j': njobs = atoi(optarg); break;
        case 'c': check = 1; break;
        case 'r': rt = 1; break;
        default:
            fprintf(opt == 'h' ? stdout : stderr,
                    "usage: %s [-s speed] [-t seconds] [-o seconds] [-q] [-k blocks] [-n slots] [-j threads] [-c] [-r]\n"
                    "  -s  1 = real time (default), 0.1 = slow motion, 0 = as fast as possible\n"
                    "  -t  stop after this much simulated signal (default: until Ctrl+C)\n"
                    "  -o  start the 16 s scenario at this second (-o 8: drone already close)\n"
                    "  -q  no waterfall, print events and a summary\n"
                    "  -k  analyzed blocks per 3.3 ms buffer, 1..%d (default 64)\n"
                    "  -n  slots, 2..%d (default 4); 2 = the test task's double buffer, more = a ring\n"
                    "  -j  threads computing spectra, 1..%d (default 2)\n"

                    "  -c  check detections against the scenario's ground truth, exit 1 on mismatch\n"
                    "  -r  pin adc and dsp to their own cores, ask for SCHED_FIFO (needs permission)\n",
                    argv[0], DSP_MAX_BLOCKS, RB_MAX_SLOTS, POOL_MAX_THREADS);
            return opt == 'h' ? 0 : 2;
        }
    }
    if (speed < 0 || offset_s < 0 || nblocks < 1 || nblocks > DSP_MAX_BLOCKS ||
        nslots < 2 || nslots > RB_MAX_SLOTS || njobs < 1 || njobs > POOL_MAX_THREADS) {
        fprintf(stderr, "bad option value, see -h\n");
        return 2;
    }

    if (use_ring() ? rb_init(nslots) != 0 : (init_buffs(), 0)) {
        fprintf(stderr, "init failed (out of memory)\n");
        return 1;
    }
    /* touch every page of the histograms now, not on the first long latency at run time */
    memset(proc_hist, 0, sizeof(proc_hist));
    memset(lat_hist, 0, sizeof(lat_hist));
    if (gen_init(0x5EED) || dsp_init()) {
        fprintf(stderr, "init failed (out of memory)\n");
        return 1;
    }
    det_init();
    struct sigaction sa = { .sa_handler = on_signal, .sa_flags = SA_RESTART };
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGWINCH, &sa, NULL);

    if (!headless && disp_init() != 0) {
        fprintf(stderr, "terminal too small or not a terminal; running with -q\n");
        headless = 1;
    }
    if (headless)
        printf("RF monitor: %s, %d blocks/buffer%s\n",
               speed > 0 ? "paced" : "as fast as possible", nblocks,
               limit_s > 0 ? "" : ", Ctrl+C to stop");

    if (rt)
        choose_cpus();
    if (pool_start(njobs, setup_helper)) {
        fprintf(stderr, "pthread_create failed\n");
        return 1;
    }
    pthread_t adc, dsp, display;
    t_start_ns = now_ns();
    if ((!headless && pthread_create(&display, NULL, display_thread, NULL)) ||
        pthread_create(&dsp, NULL, dsp_thread, NULL) || pthread_create(&adc, NULL, adc_thread, NULL)) {
        fprintf(stderr, "pthread_create failed\n");
        return 1;
    }
    pthread_join(adc, NULL);
    pthread_join(dsp, NULL);
    if (!headless)
        pthread_join(display, NULL);
    t_end_ns = now_ns();
    pool_stop();
    if (!headless)
        disp_close();

    /* ---- summary ---- */
    double wall = (t_end_ns - t_start_ns) / 1e9;
    double sim = processed * BUF_SECONDS;
    double proc_avg = processed ? proc_sum_us / processed : 0;
    double lat_avg = processed ? lat_sum_us / processed : 0;
    printf("\nsummary: %.2f s of signal in %.2f s (%.2fx real time)\n", sim, wall, sim / wall);
    printf("  buffers: written %lu, processed %lu, dropped by ADC %lu, sequence gaps %lu\n",
           written, processed, (unsigned long)drops, gaps);
    if (use_ring())
        printf("  buffer: ring of %d slots of 1 MB, at most %d in use at once\n", nslots,
               rb_max_fill());
    else
        printf("  buffer: the test task's double buffer (2 x 1 MB)\n");
    printf("  throughput: %.0f MB/s of I/Q\n", processed * (double)RB_SLOT_SIZE / 1048576.0 / wall);
    printf("  DSP time per buffer: avg %.0f us, p99 %.0f us (budget %.0f us at real time)\n",
           proc_avg, hist_percentile(proc_hist, processed, 0.99), BUF_SECONDS * 1e6);
    printf("  latency ADC -> detection: avg %.0f us, p99 %.0f us\n", lat_avg,
           hist_percentile(lat_hist, processed, 0.99));
    if (rt) {
        if (cpu_of[ROLE_ADC] >= 0) {
            printf("  real-time setup: adc on CPU %d, dsp on CPU %d", cpu_of[ROLE_ADC],
                   cpu_of[ROLE_DSP]);
            for (int h = 1; h < njobs; h++)
                if (cpu_of[ROLE_DSP + h] >= 0)
                    printf(", dsp%d on CPU %d", h, cpu_of[ROLE_DSP + h]);
                else
                    printf(", dsp%d unpinned", h);
        } else {
            printf("  real-time setup: too few CPUs to pin");
        }
        if (speed <= 0)
            printf(", SCHED_FIFO not used with -s 0\n");
        else if (atomic_load(&fifo_granted) == atomic_load(&fifo_asked))
            printf(", SCHED_FIFO granted\n");
        else
            printf(", SCHED_FIFO denied (%s): see README, \"Real-time setup\"\n",
                   strerror(atomic_load(&fifo_errno)));
    }

    int ok = check ? check_report() : 1;
    dsp_free();
    if (use_ring())
        rb_free();
    return ok ? 0 : 1;
}
