/*
 * Tests of ring_buffer.c.
 *   1. Single-threaded: empty / full, FIFO order, wrap-around of the counters, every N.
 *   2. Two threads: a writer and a sleeping (futex) reader pass numbered slots;
 *      the reader checks the order and the contents. Run it under ThreadSanitizer too.
 */
#define _GNU_SOURCE
#include "ring_buffer.h"

#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
            failures++;                                                      \
        }                                                                    \
    } while (0)

static void single_threaded(int n)
{
    CHECK(rb_init(n) == 0);
    CHECK(rb_acquire_read() == NULL); /* empty */
    CHECK(rb_wait_readable(1000000L) == 0); /* times out: nothing to read */

    uint32_t next_w = 0, next_r = 0;
    for (int round = 0; round < 3 * n + 5; round++) { /* several laps around the ring */
        /* fill completely */
        for (int i = 0; i < n; i++) {
            uint32_t *p = rb_acquire_write();
            CHECK(p != NULL);
            if (p)
                *p = next_w++;
            rb_commit_write();
        }
        CHECK(rb_acquire_write() == NULL); /* full */
        CHECK(rb_fill() == n);
        CHECK(rb_wait_readable(1000000L) == 1);
        /* drain half, then the rest: order must hold */
        for (int i = 0; i < n; i++) {
            const uint32_t *p = rb_acquire_read();
            CHECK(p != NULL);
            if (p)
                CHECK(*p == next_r);
            next_r++;
            rb_release_read();
            if (i == n / 2) { /* a writer can reuse the freed slots meanwhile */
                uint32_t *w = rb_acquire_write();
                CHECK(w != NULL);
                if (w)
                    *w = next_w++;
                rb_commit_write();
                const uint32_t *q;
                for (int k = i + 1; k < n + 1; k++) {
                    q = rb_acquire_read();
                    CHECK(q != NULL);
                    if (q)
                        CHECK(*q == next_r);
                    next_r++;
                    rb_release_read();
                }
                break;
            }
        }
        CHECK(rb_acquire_read() == NULL); /* empty again */
    }
    CHECK(rb_max_fill() == n);
    rb_free();
}

#define STRESS_SLOTS 50000

static void *writer(void *arg)
{
    (void)arg;
    for (uint32_t i = 0; i < STRESS_SLOTS; i++) {
        uint32_t *p;
        while ((p = rb_acquire_write()) == NULL)
            sched_yield();
        p[0] = i;
        p[1] = i * 2654435761u; /* contents depend on the number */
        p[RB_SLOT_SIZE / 4 - 1] = ~i; /* last word of the slot too */
        rb_commit_write();
    }
    rb_wake_reader();
    return NULL;
}

static void two_threads(int n)
{
    CHECK(rb_init(n) == 0);
    pthread_t w;
    pthread_create(&w, NULL, writer, NULL);
    uint32_t expect = 0;
    while (expect < STRESS_SLOTS) {
        const uint32_t *p = rb_acquire_read();
        if (!p) {
            rb_wait_readable(100000000L);
            continue;
        }
        if (p[0] != expect || p[1] != expect * 2654435761u || p[RB_SLOT_SIZE / 4 - 1] != ~expect) {
            fprintf(stderr, "slot %u: wrong contents (got %u)\n", expect, p[0]);
            failures++;
            break;
        }
        rb_release_read();
        expect++;
    }
    pthread_join(w, NULL);
    rb_free();
}

int main(int argc, char **argv)
{
    int stress_only = argc > 1 && strcmp(argv[1], "-s") == 0;
    if (!stress_only)
        for (int n = 2; n <= RB_MAX_SLOTS; n++)
            single_threaded(n);
    CHECK(rb_init(1) != 0 && rb_init(RB_MAX_SLOTS + 1) != 0); /* bad sizes are refused */
    two_threads(2);
    two_threads(4);
    if (failures) {
        printf("ring tests: %d FAILED\n", failures);
        return 1;
    }
    printf("ring tests: OK\n");
    return 0;
}
