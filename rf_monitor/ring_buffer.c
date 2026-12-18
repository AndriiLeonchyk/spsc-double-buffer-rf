/*
 * SPSC ring of N slots with futex wake-up. See ring_buffer.h.
 *
 * Two counters, each changed by one thread only:
 *   head  slots committed by the writer (written by the writer, read by the reader)
 *   tail  slots released by the reader (written by the reader, read by the writer)
 * They only grow; slot i lives at index i % N. Unsigned 32-bit arithmetic keeps
 * head - tail correct across wrap-around, because it never exceeds N.
 *
 * Ordering is the same acquire/release pair as in the double buffer: the writer fills the
 * slot, then publishes head with release; the reader loads head with acquire, then reads
 * the slot. Symmetrically for tail, so the writer never overwrites a slot still being read.
 *
 * Sleeping reader (no lost wake-ups):
 *   reader: waiting = 1;  if head unchanged: futex_wait(&head, old head)
 *   writer: head++;       if waiting: futex_wake(&head)
 * Both sides use seq_cst for these two accesses, so at least one of them sees the other's
 * store: either the reader sees the new head and does not sleep, or the writer sees
 * waiting = 1 and wakes it. futex_wait itself also refuses to sleep if head has changed.
 * The waiting flag only saves the writer a system call when nobody sleeps.
 */
#define _GNU_SOURCE /* syscall */
#include "ring_buffer.h"

#include <linux/futex.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#define CACHE_LINE 64

static struct {
    unsigned char *mem; /* nslots * RB_SLOT_SIZE */
    unsigned n;
    _Alignas(CACHE_LINE) atomic_uint head; /* writer */
    unsigned tail_cache;                   /* writer's last view of tail */
    _Alignas(CACHE_LINE) atomic_uint tail; /* reader */
    unsigned head_cache;                   /* reader's last view of head */
    atomic_int waiting;                    /* the reader sleeps or is about to */
    _Alignas(CACHE_LINE) atomic_int max_fill;
} rb;

static long futex(atomic_uint *addr, int op, unsigned val, const struct timespec *ts)
{
    return syscall(SYS_futex, (uint32_t *)addr, op, val, ts, NULL, 0);
}

int rb_init(int nslots)
{
    if (nslots < 2 || nslots > RB_MAX_SLOTS)
        return -1;
    rb.n = (unsigned)nslots;
    rb.mem = aligned_alloc(4096, (size_t)nslots * RB_SLOT_SIZE);
    if (!rb.mem)
        return -1;
    memset(rb.mem, 0, (size_t)nslots * RB_SLOT_SIZE); /* prefault: no page faults later */
    atomic_init(&rb.head, 0);
    atomic_init(&rb.tail, 0);
    atomic_init(&rb.waiting, 0);
    atomic_init(&rb.max_fill, 0);
    rb.tail_cache = rb.head_cache = 0;
    return 0;
}

void rb_free(void)
{
    free(rb.mem);
    rb.mem = NULL;
}

void *rb_acquire_write(void)
{
    unsigned h = atomic_load_explicit(&rb.head, memory_order_relaxed); /* own counter */
    if (h - rb.tail_cache == rb.n) {
        /* looks full: refresh the view of tail (acquire: the reader is done with that slot) */
        rb.tail_cache = atomic_load_explicit(&rb.tail, memory_order_acquire);
        if (h - rb.tail_cache == rb.n)
            return NULL;
    }
    return rb.mem + (size_t)(h % rb.n) * RB_SLOT_SIZE;
}

void rb_commit_write(void)
{
    unsigned h = atomic_load_explicit(&rb.head, memory_order_relaxed) + 1;
    atomic_store_explicit(&rb.head, h, memory_order_seq_cst); /* release + the futex pairing */
    int fill = (int)(h - atomic_load_explicit(&rb.tail, memory_order_relaxed)); /* statistics */
    if (fill > atomic_load_explicit(&rb.max_fill, memory_order_relaxed))
        atomic_store_explicit(&rb.max_fill, fill, memory_order_relaxed);
    if (atomic_load_explicit(&rb.waiting, memory_order_seq_cst))
        futex(&rb.head, FUTEX_WAKE_PRIVATE, 1, NULL);
}

const void *rb_acquire_read(void)
{
    unsigned t = atomic_load_explicit(&rb.tail, memory_order_relaxed); /* own counter */
    if (t == rb.head_cache) {
        rb.head_cache = atomic_load_explicit(&rb.head, memory_order_acquire);
        if (t == rb.head_cache)
            return NULL;
    }
    return rb.mem + (size_t)(t % rb.n) * RB_SLOT_SIZE;
}

void rb_release_read(void)
{
    unsigned t = atomic_load_explicit(&rb.tail, memory_order_relaxed);
    atomic_store_explicit(&rb.tail, t + 1, memory_order_release);
}

int rb_wait_readable(long timeout_ns)
{
    unsigned t = atomic_load_explicit(&rb.tail, memory_order_relaxed);
    atomic_store_explicit(&rb.waiting, 1, memory_order_seq_cst);
    unsigned h = atomic_load_explicit(&rb.head, memory_order_seq_cst);
    if (h == t) {
        struct timespec ts = { timeout_ns / 1000000000L, timeout_ns % 1000000000L };
        futex(&rb.head, FUTEX_WAIT_PRIVATE, h, &ts); /* returns at once if head != h */
        h = atomic_load_explicit(&rb.head, memory_order_acquire);
    }
    atomic_store_explicit(&rb.waiting, 0, memory_order_relaxed);
    return h != t;
}

void rb_wake_reader(void)
{
    futex(&rb.head, FUTEX_WAKE_PRIVATE, 1, NULL);
}

int rb_fill(void)
{
    return (int)(atomic_load_explicit(&rb.head, memory_order_relaxed) -
                 atomic_load_explicit(&rb.tail, memory_order_relaxed));
}

int rb_max_fill(void)
{
    return atomic_load_explicit(&rb.max_fill, memory_order_relaxed);
}
