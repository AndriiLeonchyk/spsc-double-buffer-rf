/*
 * Lock-free double buffering (ping-pong), single producer / single consumer.
 *
 * Each state transition is done by exactly one side:
 *   FREE  -> READY  only by the writer (after memcpy into the slot);
 *   READY -> FREE   only by the reader (after memcpy out of the slot).
 * Both sides walk the slots strictly in turn 0,1,0,1..., so FIFO order is kept.
 *
 * No mutex is needed - an atomic state with acquire/release is enough:
 *   - store(release) makes sure the memcpy is complete before the other side
 *     can observe the new state;
 *   - load(acquire) makes sure we see the data the other side wrote before its release.
 * The writer also loads with acquire: otherwise it could start overwriting a slot
 * while the reader is still copying out of it.
 * `volatile` would not work here: it gives no memory ordering between cores.
 *
 * The structure holds no pointers (only arrays and indices), so it can be placed
 * as-is into shm_open() + mmap() to exchange data between processes, not only threads.
 */
#include "shared_buffers.h"

#include <stdatomic.h>
#include <string.h>

#define NUM_SLOTS  2
#define CACHE_LINE 64

enum { SLOT_FREE = 0, SLOT_READY = 1 };

typedef struct {
    /* State and data on separate cache lines: polling the state does not touch data lines. */
    _Alignas(CACHE_LINE) atomic_int state;
    _Alignas(CACHE_LINE) unsigned char data[BUFF_SIZE];
} slot_t;

static struct {
    slot_t slot[NUM_SLOTS];
    /* Each index is modified by its own thread only; separate cache lines avoid false sharing. */
    _Alignas(CACHE_LINE) unsigned w_idx; /* writer only */
    _Alignas(CACHE_LINE) unsigned r_idx; /* reader only */
} sb;

void init_buffs(void)
{
    for (int i = 0; i < NUM_SLOTS; i++) {
        /* Also prefaults every page, so the first write in the hot loop
         * does not hit a page fault and cause a latency spike. */
        memset(sb.slot[i].data, 0, BUFF_SIZE);
        atomic_store_explicit(&sb.slot[i].state, SLOT_FREE, memory_order_relaxed);
    }
    sb.w_idx = 0;
    sb.r_idx = 0;
    /* Visibility to the worker threads is guaranteed by pthread_create called after this. */
}

/* ---- zero-copy API: the core state machine ---- */

void *acquire_write(void)
{
    slot_t *s = &sb.slot[sb.w_idx];
    if (atomic_load_explicit(&s->state, memory_order_acquire) != SLOT_FREE)
        return NULL; /* both buffers are still unread */
    return s->data;
}

void commit_write(void)
{
    atomic_store_explicit(&sb.slot[sb.w_idx].state, SLOT_READY, memory_order_release);
    sb.w_idx ^= 1;
}

const void *acquire_read(void)
{
    slot_t *s = &sb.slot[sb.r_idx];
    if (atomic_load_explicit(&s->state, memory_order_acquire) != SLOT_READY)
        return NULL; /* nothing new */
    return s->data;
}

void release_read(void)
{
    atomic_store_explicit(&sb.slot[sb.r_idx].state, SLOT_FREE, memory_order_release);
    sb.r_idx ^= 1;
}

/* ---- the API from the task: the same state machine plus one memcpy ---- */

int write_next(void *data)
{
    void *slot;
    if (data == NULL || (slot = acquire_write()) == NULL)
        return SB_BUSY;
    memcpy(slot, data, BUFF_SIZE);
    commit_write();
    return SB_OK;
}

int read_next(void *data)
{
    const void *slot;
    if (data == NULL || (slot = acquire_read()) == NULL)
        return SB_BUSY;
    memcpy(data, slot, BUFF_SIZE);
    release_read();
    return SB_OK;
}

/*
 * WHAT IS DONE TO MINIMIZE LATENCY
 *  - Lock-free SPSC: atomic state with acquire/release instead of mutex/condvar -
 *    no system calls and no kernel transitions on the hot path.
 *  - The functions never block (they return 2); the calling thread picks the wait strategy.
 *  - States and indices are 64-byte aligned - no false sharing between cores.
 *  - Buffers are static and their pages are prefaulted in init_buffs():
 *    no malloc and no page faults in the hot loop.
 *  - Zero-copy extension (implemented above, measured with test_throughput -z):
 *    acquire_write()/commit_write() and acquire_read()/release_read() let both sides
 *    work inside the slot, removing the 1 MB copies that dominate latency.
 *    Measured: average latency 153-180 us -> 66-72 us (see README).
 *    It also fits DMA naturally: the controller writes straight into the slot.
 *
 * WHAT ELSE CAN BE DONE
 *  - More slots: an N-slot ring (N a power of two, index & (N-1)) absorbs short
 *    bursts better when the reader is temporarily slower.
 *  - Pin threads to cores (pthread_setaffinity_np, shown by test_throughput -a), SCHED_FIFO,
 *    core isolation (isolcpus, nohz_full, rcu_nocbs) - less scheduler jitter.
 *  - mlock()/mlockall() and 2 MB huge pages (fewer TLB misses on a 1 MB buffer).
 *  - Waiting: busy-poll with the pause instruction gives the lowest latency but burns
 *    a core; futex/eventfd saves CPU at the cost of a few microseconds per wakeup.
 *  - Non-temporal stores (_mm_stream_*) for large copies, so they do not evict
 *    the reader's cache.
 *  - Between processes: the same structure in shm_open() + mmap().
 *  - A simpler but slower alternative: pthread_mutex + pthread_cond.
 */
