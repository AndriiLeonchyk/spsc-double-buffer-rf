/*
 * Single-producer / single-consumer ring of N fixed-size slots, for the RF monitor.
 *
 * It generalizes the double buffer of ../shared_buffers (the test task, which must keep
 * exactly two buffers) in two ways:
 *   - N slots instead of 2: a short stall of the reader (the OS takes its core for a few
 *     milliseconds) fills spare slots instead of making the ADC drop data;
 *   - the reader can sleep until data arrives (futex) instead of polling with short sleeps:
 *     it wakes up the moment a slot is committed, and costs no CPU while idle.
 *
 * The API is the zero-copy half of the double buffer: acquire a slot, fill or read it in
 * place, then commit or release it. With rb_init(2) it behaves exactly like the double buffer.
 */
#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#define RB_SLOT_SIZE  (1024 * 1024)
#define RB_MAX_SLOTS  16

/* Allocates and prefaults nslots slots (2..RB_MAX_SLOTS). 0 on success. Call before the threads start. */
int  rb_init(int nslots);
void rb_free(void);

/* Writer. NULL if every slot is still unread. */
void *rb_acquire_write(void);
void  rb_commit_write(void);

/* Reader. NULL if nothing new. */
const void *rb_acquire_read(void);
void        rb_release_read(void);

/* Reader: sleeps until a slot is ready or timeout_ns passes. Returns 1 if a slot is ready. */
int rb_wait_readable(long timeout_ns);

/* Wakes a sleeping reader without new data (e.g. the writer has finished). */
void rb_wake_reader(void);

/* Slots in use right now, and the most that were ever in use (how much slack was needed). */
int rb_fill(void);
int rb_max_fill(void);

#endif
