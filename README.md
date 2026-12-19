# Streaming double buffer in C, and an RF monitor built on it

[![CI](https://github.com/AndriiLeonchyk/spsc-double-buffer-rf/actions/workflows/ci.yml/badge.svg)](https://github.com/AndriiLeonchyk/spsc-double-buffer-rf/actions/workflows/ci.yml)

Two related projects in C for Linux, with no dependencies beyond `gcc`, `make` and `pthread`.

| Folder | What it is |
|---|---|
| [`shared_buffers/`](shared_buffers) | **The test task:** a lock-free double buffer (two 1 MB buffers) for streaming data between a writer thread and a reader thread, with a throughput and latency test, unit tests and a zero-copy extension |
| [`rf_monitor/`](rf_monitor) | **A demo application** of that buffer: a simulated 80 MHz radio receiver streams I/Q samples through it to a DSP thread that detects drone-like signals, and a display thread draws a live waterfall in the terminal |

![RF monitor waterfall](rf_monitor/docs/waterfall_slow.png)

## The task (summary)

Two threads exchange streaming data through two shared buffers of `BUFF_SIZE` (1 MB):

- `write_next()` writes a packet into a free buffer and marks it "ready for reading";
  returns 1 if written, 2 if not;
- `read_next()` reads a "ready" buffer and marks it free; returns 1 if read, 2 if not;
- the order of packets must be kept; read and write speeds may differ a lot;
- a throughput test with "writer" and "reader" threads: the writer sends 1024 random
  packets, the reader reads all of them in order;
- a comment in the code on what was done, and what else could be done, to minimize latency.

## Quick start

```bash
make
```

```bash
make test
```

```bash
make run
```

```bash
make demo
```

| Target | What it does |
|---|---|
| `make` | builds both projects |
| `make test` | unit tests of the buffer, then the RF monitor checked against the scenario's ground truth |
| `make run` | throughput scenarios of the buffer |
| `make tsan` | both projects under ThreadSanitizer |
| `make monitor` | live RF waterfall in real time |
| `make demo` | the same in slow motion, frequency hops visible |
| `make clean` | removes build outputs |

## Highlights

- Lock-free single-producer / single-consumer exchange with C11 acquire/release atomics,
  FIFO order, non-blocking calls that return 1 / 2 exactly as specified.
- Zero-copy extension (`acquire_write` / `commit_write`, `acquire_read` / `release_read`):
  average latency for 1 MB packets drops from 153–180 µs to 66–72 µs.
- Verified with unit tests, ThreadSanitizer, AddressSanitizer and UBSan. CI on GitHub
  Actions runs all of them, plus the RF detector against ground truth, on every push, on
  both x86-64 and ARM64. ARM reorders memory operations far more than x86, so that is
  where a wrong acquire/release would show up.
- The RF monitor runs an 80 MHz, 14-bit I/Q stream in real time on a laptop (DSP load ~45%),
  detects a frequency-hopping control link and a video link, and estimates the hop rate
  (494 hops/s on average against 500 true, 456–578 per 0.25 s window).
- In the RF monitor the double buffer generalizes to a ring of N slots (`-n`, default 4)
  with a futex wake-up, and the spectra are split between two cores (`-j`). Under
  bursts of load 2 / 4 / 8 slots lost 74 / 4 / 0 buffers; `-n 2` still runs the test
  task's own code.
- Real-time behaviour is measured, not assumed: drawing runs in its own thread so a slow
  terminal never stalls the DSP, and `-r` pins the threads to cores and asks for
  `SCHED_FIFO`. With `-r -k 32`, no buffers are lost even with every core busy.

Details and measurements are in each project's README.

## License

[MIT](LICENSE)
