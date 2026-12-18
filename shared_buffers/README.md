# Shared buffers: double-buffered SPSC exchange between two threads (C, Linux)

Two 1 MB buffers (ping-pong) shared by one writer thread and one reader thread.
`write_next()` copies a packet into a free buffer and marks it ready; `read_next()`
copies the ready buffer out and marks it free. Both return `1` on success and `2`
if there is nothing to do, and neither blocks. FIFO order is preserved.

As an extension, the same buffers can be used without copying (zero-copy API),
which roughly halves the latency.

## Files

| File | Contents |
|---|---|
| `shared_buffers.h` | The given interface (`BUFF_SIZE` is parenthesized, return codes are named) plus the zero-copy extension |
| `shared_buffers.c` | Lock-free implementation and the latency notes comment |
| `test_throughput.c` | Writer/reader threads, order and checksum checks, metrics |
| `test_unit.c` | Single-threaded contract checks: return codes, full/empty, FIFO, NULL, mixing both APIs |
| `Makefile` | `all`, `test`, `run`, `tsan`, `clean` |

## Build and run

Build:

```bash
make
```

Unit tests of the buffer contract:

```bash
make test
```

All throughput scenarios:

```bash
make run
```

The same scenarios under ThreadSanitizer (data race detector):

```bash
make tsan
```

Options of `./test_throughput` (`-h` prints them):

| Option | Meaning |
|---|---|
| `-n N` | number of packets, default 1024 |
| `-w US` / `-r US` | extra writer / reader work per packet, microseconds |
| `-d` | drop mode: when both buffers are full, the writer drops the packet |
| `-V` | skip the checksum (pure transport throughput) |
| `-z` | use the zero-copy API |
| `-a` | pin the writer to CPU 2 and the reader to CPU 3 |
| `-g` | generate a fresh random payload for every packet (default: reuse a pre-generated pool) |

The threads are named `writer` and `reader`, so they show up under these names in
`top -H`, `htop` and `/proc/<pid>/task/*/comm`.

## Design

- Each slot has an atomic state `FREE`/`READY`. Only the writer moves `FREE -> READY`,
  only the reader moves `READY -> FREE`, so no mutex is needed.
- Ordering uses C11 acquire/release: the release store publishes the finished write,
  the acquire load on the other side makes it visible. `volatile` is not used: it gives no
  ordering between cores.
- Each side walks the slots strictly 0,1,0,1..., which gives FIFO order.
- State and indices sit on separate 64-byte cache lines (no false sharing); buffers are
  static and prefaulted in `init_buffs()`; there is no `malloc` or syscall on the hot path.
- The struct has no pointers, so it can be moved into `shm_open()` + `mmap()` for
  inter-process use.

### Zero-copy extension

```c
void *p = acquire_write();        /* NULL if no free slot */
/* ...fill p... */
commit_write();

const void *q = acquire_read();   /* NULL if nothing ready */
/* ...use q... */
release_read();
```

`write_next()` and `read_next()` are built on these four functions (acquire, one `memcpy`,
commit/release), so there is a single state machine and the two APIs can be mixed.
This matches how DMA works: the controller fills a buffer in place, the CPU processes it
in place.

## Ambiguities in the task and how they are resolved

- `void *data` has no length, so a packet is always exactly `BUFF_SIZE` bytes.
- `#define BUFF_SIZE 1024*1024` has no parentheses (`x / BUFF_SIZE` would become
  `x / 1024 * 1024`); the header uses `(1024 * 1024)`.
- Return codes stay literally `1`/`2`, named `SB_OK`/`SB_BUSY`. A `NULL` argument returns `2`.
- `init_buffs()` is declared as `init_buffs(void)`; callers are unaffected.
- "Shared memory": threads share memory anyway; inter-process use is a possible extension.

## Test

- The packet header holds the sequence number, a `CLOCK_MONOTONIC` timestamp and a
  Fletcher-style checksum of the payload. The payload is random (xorshift64).
- Two ways to produce the 1024 random packets:
  - default: 8 random packets are generated before the measurement and reused in turn,
    with a new header each time. Generating 1 MB of random data is slower than copying
    it, so this way the test measures the buffers, not the generator;
  - `-g`: the writer generates a fresh random payload for every one of the 1024 packets,
    as the task literally describes. Throughput is then limited by the generator.
- The reader checks that sequence numbers go 0,1,2,... with no gaps and that each
  checksum matches.
- On `2` both threads call `sched_yield()` and count the failed attempts.
- Latency is measured from the moment the packet starts entering a slot to the moment the
  reader has it. In copy mode that is two 1 MB copies plus time waiting in the slot.
- In zero-copy mode (`-z`) the writer still does one `memcpy` from the pool into the slot
  (or, with `-g`, generates the data straight into it): this stands in for the producer
  (with real DMA this CPU work is gone). So in zero-copy mode the latency also includes
  producing the data. The reader checks the packet in place, without copying it out.

## Results

Machine: laptop, 4 cores / 8 threads, x86_64, Linux 6.8, gcc 11.4, `-O2`,
1024 packets of 1 MB. Each scenario was run 5 times; the table gives the range.
Numbers on a laptop vary with CPU frequency and background load.

| Scenario | Throughput, GB/s | Latency avg, us | Latency p99, us |
|---|---|---|---|
| Copy, checksum on | 8.1 – 8.6 | 227 – 242 | 287 – 350 |
| Copy, checksum off (`-V`) | 10.8 – 12.6 | 153 – 180 | 224 – 310 |
| Copy, checksum off, pinned (`-V -a`) | 10.8 – 12.0 | 162 – 180 | 242 – 280 |
| **Zero-copy**, checksum on (`-z`) | 9.1 – 9.5 | **103 – 107** | **144 – 171** |
| **Zero-copy**, checksum off (`-z -V`) | 13.7 – 14.9 | **66 – 72** | **102 – 115** |
| Zero-copy, checksum off, pinned (`-z -V -a`) | 12.9 – 14.7 | 67 – 76 | 95 – 119 |
| Fresh random packet every time (`-g`) | 2.6 – 2.8 | 76 – 94 | 99 – 166 |
| Fresh random packet, generated in the slot (`-g -z`) | 3.1 – 3.2 | 307 – 315 * | 335 – 346 * |
| Slow reader, 500 us/packet (`-r 500`) | 1.58 | 1231 – 1237 | 1308 – 1382 |
| Slow writer, 500 us/packet (`-w 500`) | 1.73 – 1.74 | 104 – 110 | 130 – 163 |
| Writer 300 us, reader 500 us, drop mode | 1.59 | 1073 – 1079 | 1255 – 1273 |

\* In `-g -z` the latency includes generating 1 MB of random data inside the slot
(about 300 us), so it is not comparable with the other rows.

Every run: order OK, checksum OK. In lossless mode all 1024 packets arrive; in drop mode
about half are dropped (the reader is slower than the writer) and the rest arrive in order.

Checks: `make test` passes; ThreadSanitizer (`make tsan`) and AddressSanitizer +
UndefinedBehaviorSanitizer report nothing; the build has no warnings with
`-Wall -Wextra` (and also with `-Wpedantic -Wshadow`).

Observations:

- **Zero-copy cuts latency by more than half** (avg 227–242 → 103–107 us with the checksum,
  153–180 → 66–72 us without). The 1 MB copies were the dominant cost, as expected.
- With a fresh random packet every time (`-g`), the generator (~3 GB/s) is the bottleneck:
  `write_next` never returns 2, while the reader waits most of the time. The buffers are
  not the limit, which is why the default mode reuses pre-generated packets.
- With a slow reader, a packet waits behind the one in the other slot, so latency is about
  two reader periods. More slots would absorb bursts but not a steady rate gap.
- With a slow writer, the reader takes each packet as soon as it lands: latency is close
  to the cost of the copies.
- Pinning threads to cores (`-a`) made no clear difference on an idle machine: the gap
  is within run-to-run noise. Its value is in cutting worst-case spikes when other load
  competes for the cores; for real guarantees it needs `SCHED_FIFO` and isolated cores.
- Drop mode models a source that cannot be paused (an ADC): when both slots are full, the
  packet is dropped and counted as an overrun; the delivered ones stay in order.

## What else would cut latency

Listed in detail at the end of `shared_buffers.c`. The main items: an N-slot ring,
`SCHED_FIFO` with isolated cores (`isolcpus`, `nohz_full`), `mlock` and huge pages, and
choosing busy-poll versus `futex`/`eventfd` waiting.
