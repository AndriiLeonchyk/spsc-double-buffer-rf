#ifndef SHARED_BUFFERS_H
#define SHARED_BUFFERS_H

/*
 * Streaming data exchange between two threads through two buffers (ping-pong).
 * Model: SPSC - exactly one thread writes (write_next), exactly one reads (read_next).
 *
 * BUFF_SIZE is parenthesized. The task has `#define BUFF_SIZE 1024*1024` without
 * parentheses, so `x / BUFF_SIZE` would expand to `x / 1024 * 1024` - a silent bug.
 *
 * Packet size: `void *data` carries no length, so a packet is always exactly
 * BUFF_SIZE bytes. `data` must point to at least BUFF_SIZE bytes.
 */
#define BUFF_SIZE (1024 * 1024)

/* Return codes are literally as in the task (1 / 2), just named. */
enum {
    SB_OK   = 1, /* data written / read */
    SB_BUSY = 2  /* no free buffer (write) / no ready buffer (read) */
};

/* Call once before starting the threads. */
void init_buffs(void);

/* Copies the oldest "ready" buffer into data and marks it free. Non-blocking. */
int read_next(void *data);

/* Copies data into a free buffer and marks it "ready for reading". Non-blocking. */
int write_next(void *data);

/*
 * Extension (not part of the task): zero-copy access to the same two buffers.
 * Instead of copying 1 MB in and out, the caller works directly inside a slot,
 * like a DMA controller filling a buffer in place.
 *
 *   void *p = acquire_write();       // NULL = no free slot (same as write_next() == 2)
 *   ...fill p[0 .. BUFF_SIZE-1]...
 *   commit_write();                  // slot becomes "ready"
 *
 *   const void *q = acquire_read();  // NULL = nothing ready (same as read_next() == 2)
 *   ...use q[0 .. BUFF_SIZE-1]...
 *   release_read();                  // slot becomes free
 *
 * commit_write()/release_read() must follow a successful acquire_*() of the same side.
 * The pointer is valid only until that commit/release.
 * Both APIs share one state machine, so copy and zero-copy calls can be mixed.
 */
void *acquire_write(void);
void commit_write(void);
const void *acquire_read(void);
void release_read(void);

#endif /* SHARED_BUFFERS_H */
