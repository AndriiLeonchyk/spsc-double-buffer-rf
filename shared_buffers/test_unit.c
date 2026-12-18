/*
 * Single-threaded checks of the buffer contract: return codes, FIFO order,
 * full/empty states, NULL handling, and mixing the copy and zero-copy APIs.
 */
#include "shared_buffers.h"

#include <stdio.h>
#include <string.h>

static int failures;

#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond)) {                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            failures++;                                                 \
        }                                                               \
    } while (0)

static unsigned char a[BUFF_SIZE], b[BUFF_SIZE], c[BUFF_SIZE], out[BUFF_SIZE];

/* Every byte of the packet is set, so a check catches any partial copy. */
static void fill(unsigned char *p, unsigned char v)
{
    memset(p, v, BUFF_SIZE);
}

static int is_filled(const unsigned char *p, unsigned char v)
{
    for (size_t i = 0; i < BUFF_SIZE; i++)
        if (p[i] != v)
            return 0;
    return 1;
}

static void test_empty_and_full(void)
{
    init_buffs();
    CHECK(read_next(out) == SB_BUSY);         /* nothing written yet */
    CHECK(write_next(a) == SB_OK);
    CHECK(write_next(b) == SB_OK);
    CHECK(write_next(c) == SB_BUSY);          /* both buffers are taken */
    CHECK(read_next(out) == SB_OK && is_filled(out, 'A'));
    CHECK(write_next(c) == SB_OK);            /* one slot freed */
    CHECK(read_next(out) == SB_OK && is_filled(out, 'B'));
    CHECK(read_next(out) == SB_OK && is_filled(out, 'C'));
    CHECK(read_next(out) == SB_BUSY);         /* drained */
}

static void test_fifo_many_rounds(void)
{
    init_buffs();
    /* Alternating one write / one read for longer than two slots: order must hold. */
    for (int i = 0; i < 10; i++) {
        unsigned char v = (unsigned char)('0' + i);
        fill(a, v);
        CHECK(write_next(a) == SB_OK);
        CHECK(read_next(out) == SB_OK && is_filled(out, v));
    }
    fill(a, 'A');
}

static void test_null(void)
{
    init_buffs();
    CHECK(write_next(NULL) == SB_BUSY);
    CHECK(read_next(NULL) == SB_BUSY);
    /* A NULL call must not change the state. */
    CHECK(write_next(a) == SB_OK);
    CHECK(read_next(NULL) == SB_BUSY);
    CHECK(read_next(out) == SB_OK && is_filled(out, 'A'));
}

static void test_zero_copy(void)
{
    init_buffs();
    CHECK(acquire_read() == NULL);            /* empty */

    unsigned char *w = acquire_write();
    CHECK(w != NULL);
    fill(w, 'Z');
    commit_write();

    const unsigned char *r = acquire_read();
    CHECK(r == w);                            /* the reader sees the very same memory */
    CHECK(is_filled(r, 'Z'));
    release_read();
    CHECK(acquire_read() == NULL);

    /* Two acquire/commit pairs fill both slots; a third acquire must fail. */
    CHECK(acquire_write() != NULL);
    commit_write();
    CHECK(acquire_write() != NULL);
    commit_write();
    CHECK(acquire_write() == NULL);
    CHECK(write_next(a) == SB_BUSY);
}

static void test_mixed_apis(void)
{
    init_buffs();
    /* Copy write, zero-copy read. */
    CHECK(write_next(a) == SB_OK);
    const unsigned char *r = acquire_read();
    CHECK(r != NULL && is_filled(r, 'A'));
    release_read();

    /* Zero-copy write, copy read. */
    unsigned char *w = acquire_write();
    CHECK(w != NULL);
    fill(w, 'M');
    commit_write();
    CHECK(read_next(out) == SB_OK && is_filled(out, 'M'));
    CHECK(read_next(out) == SB_BUSY);
}

int main(void)
{
    fill(a, 'A');
    fill(b, 'B');
    fill(c, 'C');

    test_empty_and_full();
    test_fifo_many_rounds();
    test_null();
    test_zero_copy();
    test_mixed_apis();

    printf("unit tests: %s\n", failures ? "FAIL" : "OK");
    return failures ? 1 : 0;
}
