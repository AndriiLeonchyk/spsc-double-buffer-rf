/*
 * Throughput test: "writer" and "reader" threads.
 *
 * The writer sends N (default 1024) random packets of BUFF_SIZE bytes via write_next().
 * The reader receives them via read_next() and checks:
 *   - order: sequence numbers 0,1,2,... with no gaps or repeats;
 *   - integrity: the payload checksum matches the one in the header.
 *
 * Packet layout: header (seq, write timestamp, checksum) + random payload.
 * By default the payload is pre-generated (a pool of POOL_SIZE packets) so random
 * generation does not distort the measurement; only the header changes per packet.
 * With -g the writer generates a fresh random payload for every packet.
 *
 * Options:
 *   -n N    number of packets (default 1024)
 *   -w US   extra writer work per packet, microseconds (slow writer)
 *   -r US   extra reader work per packet, microseconds (slow reader)
 *   -d      drop mode: on 2 the writer drops the packet and counts an overrun
 *           (like an ADC that cannot be paused); the reader then allows gaps
 *   -V      skip checksum verification (pure transport throughput)
 *   -z      zero-copy API: the writer fills the slot in place (one memcpy from the pool
 *           stands in for the producer, e.g. DMA), the reader checks it in place (no copy)
 *   -a      pin the writer to CPU 2 and the reader to CPU 3
 *   -g      generate a fresh random payload for every packet (in zero-copy mode,
 *           straight into the slot); throughput is then bound by the generator
 *
 * The threads are named "writer" and "reader" (visible in top -H, htop, /proc).
 */
#define _GNU_SOURCE /* pthread_setaffinity_np, pthread_setname_np */
#include "shared_buffers.h"

#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define POOL_SIZE  8
#define WRITER_CPU 2
#define READER_CPU 3

typedef struct {
    uint64_t seq;
    uint64_t t_write_ns; /* CLOCK_MONOTONIC when the packet starts entering the slot */
    uint64_t checksum;   /* checksum of the payload, mixed with seq */
    uint64_t reserved;
} pkt_hdr_t;

#define PAYLOAD_SIZE (BUFF_SIZE - sizeof(pkt_hdr_t))

/* ---- settings ---- */
static unsigned n_packets = 1024;
static unsigned writer_work_us, reader_work_us;
static int drop_mode, verify = 1, zero_copy, pin, fresh;

/* ---- shared between threads ---- */
static pthread_barrier_t start_barrier;
static atomic_int writer_done;
static uint64_t t_start_ns, t_end_ns;

/* ---- writer results ---- */
static unsigned long w_busy, w_dropped, w_sent;
/* ---- reader results ---- */
static unsigned long r_busy, r_received, r_order_err, r_sum_err;
static uint64_t *latency_ns;

static unsigned char *pool[POOL_SIZE];
static uint64_t pool_sum[POOL_SIZE];

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

/* Busy-wait instead of nanosleep: precise to ~1 us, simulates real processing. */
static void work_us(unsigned us)
{
    if (!us)
        return;
    uint64_t end = now_ns() + (uint64_t)us * 1000;
    while (now_ns() < end)
        ;
}

static void pin_to_cpu(int cpu)
{
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);
    if (pthread_setaffinity_np(pthread_self(), sizeof(set), &set) != 0)
        fprintf(stderr, "warning: cannot pin thread to CPU %d\n", cpu);
}

static uint64_t xorshift64(uint64_t *s)
{
    uint64_t x = *s;
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    return *s = x;
}

/* Fletcher-style 64-bit checksum over 8-byte words: catches corruption and reordering. */
static uint64_t checksum(const unsigned char *p, size_t n)
{
    uint64_t a = 0, b = 0, w;
    for (size_t i = 0; i + 8 <= n; i += 8) {
        memcpy(&w, p + i, 8);
        a += w;
        b += a;
    }
    return a ^ (b << 1);
}

static uint64_t mix_seq(uint64_t sum, uint64_t seq)
{
    return sum ^ (seq * 0x9E3779B97F4A7C15ull);
}

/* Fills PAYLOAD_SIZE bytes with xorshift64 output seeded by `seed` and returns
 * their checksum (same formula as checksum(), computed in the same pass). */
static uint64_t generate_payload(unsigned char *p, uint64_t seed)
{
    uint64_t rng = (seed + 1) * 0x9E3779B97F4A7C15ull; /* never 0: xorshift needs a non-zero state */
    uint64_t a = 0, b = 0;
    for (size_t off = 0; off < PAYLOAD_SIZE; off += 8) {
        uint64_t v = xorshift64(&rng);
        memcpy(p + off, &v, 8);
        a += v;
        b += a;
    }
    return a ^ (b << 1);
}

/* Headers are copied with memcpy, not accessed through a cast pointer:
 * the buffers are byte arrays, and a cast would break strict aliasing rules. */

/* Copy API: prepares the packet in `pkt`, then retries write_next(). Returns 1 if sent. */
static int send_copy(uint64_t seq, unsigned char *pkt)
{
    pkt_hdr_t h = { .seq = seq };
    uint64_t sum = fresh ? generate_payload(pkt + sizeof(h), seq) : pool_sum[seq % POOL_SIZE];
    h.checksum = mix_seq(sum, seq);

    for (;;) {
        h.t_write_ns = now_ns();
        memcpy(pkt, &h, sizeof(h));
        if (write_next(pkt) == SB_OK)
            return 1;
        w_busy++;
        if (drop_mode)
            return 0;
        sched_yield();
    }
}

/* Zero-copy API: waits for a free slot, then produces the packet inside it. Returns 1 if sent. */
static int send_zero_copy(uint64_t seq)
{
    unsigned char *slot;
    while ((slot = acquire_write()) == NULL) {
        w_busy++;
        if (drop_mode)
            return 0;
        sched_yield();
    }
    pkt_hdr_t h = { .seq = seq, .t_write_ns = now_ns() };
    uint64_t sum;
    if (fresh) {
        sum = generate_payload(slot + sizeof(h), seq);
    } else {
        /* Stands in for the producer generating data in place (DMA, ADC driver). */
        memcpy(slot + sizeof(h), pool[seq % POOL_SIZE] + sizeof(h), PAYLOAD_SIZE);
        sum = pool_sum[seq % POOL_SIZE];
    }
    h.checksum = mix_seq(sum, seq);
    memcpy(slot, &h, sizeof(h));
    commit_write();
    return 1;
}

static void *writer_thread(void *arg)
{
    (void)arg;
    pthread_setname_np(pthread_self(), "writer");
    if (pin)
        pin_to_cpu(WRITER_CPU);

    /* With -g the copy API needs the writer's own packet buffer. */
    unsigned char *own = NULL;
    if (fresh && !zero_copy) {
        own = aligned_alloc(64, BUFF_SIZE);
        if (!own) {
            perror("aligned_alloc");
            exit(1);
        }
        memset(own, 0, BUFF_SIZE); /* prefault */
    }

    pthread_barrier_wait(&start_barrier);
    t_start_ns = now_ns();

    for (uint64_t seq = 0; seq < n_packets; seq++) {
        work_us(writer_work_us);

        int sent = zero_copy ? send_zero_copy(seq)
                             : send_copy(seq, own ? own : pool[seq % POOL_SIZE]);
        if (sent)
            w_sent++;
        else
            w_dropped++; /* overrun: the packet is lost, continue with the next one */
    }
    atomic_store_explicit(&writer_done, 1, memory_order_release);
    free(own);
    return NULL;
}

/* Receives one packet into *h and checks its payload. Returns 0 if nothing is ready. */
static int receive_packet(unsigned char *buf, pkt_hdr_t *h, int *sum_ok)
{
    const unsigned char *data;
    if (!zero_copy) {
        if (read_next(buf) != SB_OK)
            return 0;
        data = buf;
    } else if ((data = acquire_read()) == NULL) {
        return 0;
    }
    memcpy(h, data, sizeof(*h));
    uint64_t t = now_ns();
    latency_ns[r_received] = t - h->t_write_ns;

    *sum_ok = !verify ||
              mix_seq(checksum(data + sizeof(*h), PAYLOAD_SIZE), h->seq) == h->checksum;
    if (zero_copy)
        release_read(); /* the slot was checked in place; give it back */
    return 1;
}

static void *reader_thread(void *arg)
{
    (void)arg;
    pthread_setname_np(pthread_self(), "reader");
    if (pin)
        pin_to_cpu(READER_CPU);
    unsigned char *buf = aligned_alloc(64, BUFF_SIZE);
    if (!buf) {
        perror("aligned_alloc");
        exit(1);
    }
    memset(buf, 0, BUFF_SIZE); /* prefault */
    uint64_t expected = 0;
    int have_prev = 0;

    pthread_barrier_wait(&start_barrier);

    for (;;) {
        /* Read the flag BEFORE trying: if the writer was done and the read fails,
         * there is definitely nothing left. */
        int done = atomic_load_explicit(&writer_done, memory_order_acquire);
        pkt_hdr_t h;
        int sum_ok;

        if (r_received < n_packets && receive_packet(buf, &h, &sum_ok)) {
            r_received++;
            if (drop_mode) {
                if (have_prev && h.seq < expected)
                    r_order_err++;
            } else if (h.seq != expected) {
                r_order_err++;
            }
            expected = h.seq + 1;
            have_prev = 1;
            if (!sum_ok)
                r_sum_err++;

            work_us(reader_work_us);
            continue;
        }
        if (done)
            break;
        r_busy++;
        sched_yield();
    }
    t_end_ns = now_ns();
    free(buf);
    return NULL;
}

static int cmp_u64(const void *a, const void *b)
{
    uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b;
    return (x > y) - (x < y);
}

int main(int argc, char **argv)
{
    int opt;
    while ((opt = getopt(argc, argv, "n:w:r:dVzagh")) != -1) {
        switch (opt) {
        case 'n': n_packets = (unsigned)strtoul(optarg, NULL, 10); break;
        case 'w': writer_work_us = (unsigned)strtoul(optarg, NULL, 10); break;
        case 'r': reader_work_us = (unsigned)strtoul(optarg, NULL, 10); break;
        case 'd': drop_mode = 1; break;
        case 'V': verify = 0; break;
        case 'z': zero_copy = 1; break;
        case 'a': pin = 1; break;
        case 'g': fresh = 1; break;
        default:
            fprintf(opt == 'h' ? stdout : stderr,
                    "usage: %s [-n packets] [-w writer_us] [-r reader_us] [-d] [-V] [-z] [-a] [-g]\n",
                    argv[0]);
            return opt == 'h' ? 0 : 2;
        }
    }
    if (n_packets == 0) {
        fprintf(stderr, "-n must be > 0\n");
        return 2;
    }

    init_buffs();

    /* Pre-generate random payloads outside the measured section. */
    for (int i = 0; i < POOL_SIZE; i++) {
        pool[i] = aligned_alloc(64, BUFF_SIZE);
        if (!pool[i]) {
            perror("aligned_alloc");
            return 1;
        }
        memset(pool[i], 0, sizeof(pkt_hdr_t));
        pool_sum[i] = generate_payload(pool[i] + sizeof(pkt_hdr_t), 1000000 + (uint64_t)i);
    }
    latency_ns = calloc(n_packets, sizeof(*latency_ns));
    if (!latency_ns) {
        perror("calloc");
        return 1;
    }

    pthread_t wt, rt;
    pthread_barrier_init(&start_barrier, NULL, 2);
    if (pthread_create(&rt, NULL, reader_thread, NULL) ||
        pthread_create(&wt, NULL, writer_thread, NULL)) {
        fprintf(stderr, "pthread_create failed\n");
        return 1;
    }
    pthread_join(wt, NULL);
    pthread_join(rt, NULL);
    pthread_barrier_destroy(&start_barrier);

    /* ---- report ---- */
    double sec = (double)(t_end_ns - t_start_ns) / 1e9;
    double mb = (double)r_received * BUFF_SIZE / (1024.0 * 1024.0);

    printf("mode: %s, %s%s%s, writer work %u us, reader work %u us, verify %s\n",
           drop_mode ? "drop-on-overrun" : "lossless", zero_copy ? "zero-copy" : "copy",
           fresh ? ", fresh packets" : "", pin ? ", pinned" : "", writer_work_us, reader_work_us, verify ? "on" : "off");
    printf("packets: sent %lu, received %lu, dropped %lu (of %u)\n",
           w_sent, r_received, w_dropped, n_packets);
    printf("order: %s, checksum: %s\n",
           r_order_err ? "BROKEN" : "OK",
           !verify ? "skipped" : r_sum_err ? "BROKEN" : "OK");
    printf("time: %.3f ms, throughput: %.1f MB/s (%.2f GB/s)\n",
           sec * 1e3, mb / sec, mb / sec / 1024.0);

    if (r_received) {
        qsort(latency_ns, r_received, sizeof(*latency_ns), cmp_u64);
        uint64_t sum = 0;
        for (unsigned long i = 0; i < r_received; i++)
            sum += latency_ns[i];
        size_t p50 = r_received / 2, p99 = (size_t)(r_received * 0.99);
        if (p99 >= r_received)
            p99 = r_received - 1;
        printf("latency (write start -> read done), us: min %.1f, avg %.1f, p50 %.1f, "
               "p99 %.1f, max %.1f\n",
               latency_ns[0] / 1e3, (double)sum / r_received / 1e3, latency_ns[p50] / 1e3,
               latency_ns[p99] / 1e3, latency_ns[r_received - 1] / 1e3);
    }
    printf("returned 2: write_next %lu, read_next %lu\n", w_busy, r_busy);

    int ok = !r_order_err && !r_sum_err &&
             (drop_mode ? r_received + w_dropped == n_packets : r_received == n_packets);
    printf("RESULT: %s\n", ok ? "OK" : "FAIL");

    for (int i = 0; i < POOL_SIZE; i++)
        free(pool[i]);
    free(latency_ns);
    return ok ? 0 : 1;
}
