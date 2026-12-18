/*
 * Spectra on several cores.
 *
 * The analyzed blocks of a buffer are independent, so the DSP thread splits them: it
 * computes the first share itself and helper threads compute the others at the same time.
 * pool_spectra returns when every share is done, so the caller can release the slot.
 *
 * Hand-off without locks, the same idea as the ring:
 *   caller:  done = 0; job = {...}; job_seq++ (release); futex_wake(job_seq)
 *   helper:  futex_wait(job_seq) until it changes; load job_seq (acquire); read job;
 *            compute; done++ (release)
 *   caller:  compute own share; wait until done == helpers (acquire)
 * The release/acquire pair on job_seq makes the job visible to the helpers; the pair on
 * done makes their spectra visible to the caller.
 */
#define _GNU_SOURCE /* syscall */
#include "rf.h"

#include <linux/futex.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <sys/syscall.h>
#include <unistd.h>

static int nthreads = 1;
static pthread_t helper[POOL_MAX_THREADS];
static void (*start_hook)(int);

static struct {
    const iq16_t *samples;
    int nblocks;
    float *out;
} job;
static atomic_uint job_seq; /* bumped by the caller for every job */
static atomic_int done;     /* helpers finished with the current job */
static atomic_int quit;

static void futex(atomic_uint *addr, int op, unsigned val)
{
    syscall(SYS_futex, (uint32_t *)addr, op, val, NULL, NULL, 0);
}

/* Share i of n: blocks [i * nblocks / n, (i + 1) * nblocks / n). */
static void share(int i)
{
    int b0 = i * job.nblocks / nthreads, b1 = (i + 1) * job.nblocks / nthreads;
    dsp_block_spectra_range(job.samples, b0, b1, job.nblocks, job.out);
}

static void *helper_main(void *arg)
{
    int id = (int)(intptr_t)arg;
    char name[16] = "dsp";
    name[3] = (char)('0' + id);
    name[4] = 0;
    pthread_setname_np(pthread_self(), name);
    if (start_hook)
        start_hook(id);

    unsigned seen = 0;
    for (;;) {
        unsigned s;
        while ((s = atomic_load_explicit(&job_seq, memory_order_acquire)) == seen)
            futex(&job_seq, FUTEX_WAIT_PRIVATE, seen); /* sleeps only while job_seq == seen */
        seen = s;
        if (atomic_load_explicit(&quit, memory_order_relaxed))
            return NULL;
        share(id);
        atomic_fetch_add_explicit(&done, 1, memory_order_release);
    }
}

int pool_start(int n, void (*on_start)(int))
{
    if (n < 1 || n > POOL_MAX_THREADS)
        return -1;
    nthreads = n;
    start_hook = on_start;
    for (int i = 1; i < n; i++)
        if (pthread_create(&helper[i], NULL, helper_main, (void *)(intptr_t)i)) {
            nthreads = i; /* stop the ones already started */
            pool_stop();
            return -1;
        }
    return 0;
}

void pool_spectra(const iq16_t *samples, int nblocks, float *out)
{
    if (nthreads == 1) {
        dsp_block_spectra(samples, nblocks, out);
        return;
    }
    atomic_store_explicit(&done, 0, memory_order_relaxed);
    job.samples = samples;
    job.nblocks = nblocks;
    job.out = out;
    atomic_fetch_add_explicit(&job_seq, 1, memory_order_release);
    futex(&job_seq, FUTEX_WAKE_PRIVATE, POOL_MAX_THREADS);

    share(0);
    /* the helpers started together with us and have similar shares: a short wait */
    while (atomic_load_explicit(&done, memory_order_acquire) != nthreads - 1)
        sched_yield();
}

void pool_stop(void)
{
    if (nthreads == 1)
        return;
    atomic_store_explicit(&quit, 1, memory_order_relaxed);
    atomic_fetch_add_explicit(&job_seq, 1, memory_order_release);
    futex(&job_seq, FUTEX_WAKE_PRIVATE, POOL_MAX_THREADS);
    for (int i = 1; i < nthreads; i++)
        pthread_join(helper[i], NULL);
    nthreads = 1;
}
