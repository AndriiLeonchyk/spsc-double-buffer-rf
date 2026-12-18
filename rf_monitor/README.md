# RF monitor: drone signal detection on top of the double buffer

A small, self-contained demo that puts the [double buffer](../shared_buffers) to work.
A simulated receiver ("virtual ADC") streams 80 MHz of I/Q samples through 1 MB buffers
to a DSP thread: either the double buffer of the test task itself (`-n 2`) or a ring of
N slots built on the same protocol (default, 4 slots). The DSP thread computes spectra and finds drone-like radio signals,
and a display thread draws a live waterfall in the terminal. No hardware and no libraries
are needed.

![Waterfall in slow motion: Wi-Fi bursts on the left, frequency hops of the control link as dots, continuous video link on the right](docs/waterfall_slow.png)

*Slow motion (`make slow`), time runs down. Left: Wi-Fi-like bursts at −25 MHz.
Dots across the band: the drone's control link hopping 500 times per second.
Right: the drone's continuous video link at +15 MHz.*

## Run

```bash
make
```

Live waterfall in real time (Ctrl+C to quit):

```bash
make run
```

Slow motion (10x slower, starting when the drone approaches), where individual hops are visible:

```bash
make slow
```

Two full scenarios as fast as possible, checked against the scenario's ground truth
(the command fails if the detector gets it wrong):

```bash
make test
```

One full 16 s scenario in real time, printing only detection events and a summary:

```bash
./rf_monitor -q -t 16
```

How fast the pipeline can go without real-time pacing:

```bash
make bench
```

Options of `./rf_monitor` (`-h` prints them):

| Option | Meaning |
|---|---|
| `-s SPEED` | 1 = real time (default), 0.1 = slow motion, 0 = as fast as possible |
| `-t SEC` | stop after this much simulated signal (default: until Ctrl+C) |
| `-o SEC` | start the scenario at this second (`-o 8`: the drone is already close) |
| `-q` | no waterfall: print detection events and a summary |
| `-k N` | analyzed blocks per buffer, 1..127 (default 64) |
| `-n N` | slots, 2..16 (default 4). `-n 2` runs on the test task's double buffer, more on the ring |
| `-j N` | threads computing spectra, 1..4 (default 2) |
| `-c` | check detections against the scenario's ground truth; exit status 1 on mismatch |
| `-r` | real-time setup: pin `adc` and `dsp` to their own cores and ask for `SCHED_FIFO` (see below) |

## What is on the screen

- **Waterfall:** each row is the spectrum of the latest signal, new rows enter at the bottom.
  Horizontal axis: −40 … +40 MHz around the receiver frequency. Color: dB above the noise
  floor, from black (noise) through blue, green and yellow to red (30 dB and more).
- **Status lines:** simulated time and the scenario's ground truth; pipeline health
  (buffers, drops, DSP load, latency); what the detector currently sees; the verdict; the
  last detection event.

## How it works

```
 [adc thread]                 shared_buffers                 [dsp thread]            [display thread]
  virtual ADC  ── zero-copy ──►  2 x 1 MB  ── zero-copy ──►  FFT → detection ── try-lock ──►  terminal
  80 MS/s, 14-bit I/Q          (ping-pong)                    drops counted     one row         waterfall
                                                              not waited for    per ~40 ms
```

- **Stream format.** One buffer = 32-byte header (sequence number, sample index, timestamp)
  + 261 120 complex samples (int16 I/Q, 14-bit range) = **3.264 ms of an 80 MHz band**.
- **The ADC never waits.** Every 3.264 ms the `adc` thread needs a free slot. If both slots
  are still busy, the buffer is dropped and counted as an overrun, the way a real ADC
  behaves. The `dsp` thread sees the gap through the sequence numbers.
- **Zero-copy on both sides.** The `adc` thread generates samples straight into the slot
  (`acquire_write` / `commit_write`). The `dsp` thread computes spectra straight from the
  slot (`acquire_read`), then releases it at once, before detection, to keep the slot
  busy for as short a time as possible.
- **A slow terminal never slows the DSP.** Drawing happens in its own `display` thread. The
  DSP thread offers each finished waterfall row with `pthread_mutex_trylock`. If the
  display is still busy with the previous row, the DSP does not wait: it keeps adding the
  next buffers to the same row (max-hold) and offers it again later. With a terminal
  slowed down to 8 KB/s, drawing in the DSP thread lost 507 of 2 451 buffers in 8 s. With
  the display thread it loses none.

### Simulated scene

| Signal | Model | Where |
|---|---|---|
| Noise | Gaussian, the reference level | whole band |
| Drone control link | narrowband FSK (±200 kHz), hops between 60 channels every 2 ms (500 hops/s) | −37.5 … +36.25 MHz |
| Drone video link | continuous 10 MHz wideband signal | +15 MHz |
| Wi-Fi-like interferer | 18 MHz bursts, on about 15% of the time | −25 MHz |

A 16 s scenario loops: no drone (0–2 s), the drone powers on far away and approaches,
its signals growing by about 18 dB (2–9 s), stays close (9–11 s), leaves (11–14 s),
no drone (14–16 s). The video link is on from 3 s to 13 s.

These are models of drone-like signals, not any real vendor's protocol.

### Detection

Per short-time spectrum (2 averaged 1024-point FFT frames, 25.6 µs of signal):

1. The noise floor is the median of the buffer's average spectrum (signals occupy a
   minority of bins, so the median is noise).
2. Bins more than 8 dB above the floor are occupied; occupied bins form runs.
3. A short, isolated run (2–20 bins, up to 1.6 MHz) is a narrowband signal; a long run
   (48+ bins, 3.75 MHz and more) is a wideband one.

Per 0.25 s window:

- **FHSS control link:** a narrowband signal is present most of the time and keeps
  changing frequency. The hop rate is 1 / average dwell time, measured only over dwells
  observed from hop to hop. A hop into a channel hidden under a wideband signal removes
  a measurement instead of biasing the rate.
- **Wideband:** per-bin occupancy separates continuous signals (video-like, occupied at
  least half the time) from bursty ones (Wi-Fi-like).
- **Verdict "drone":** an FHSS control link together with a continuous wideband link.
- State changes need 2 windows in a row, so a weak signal near the threshold does not
  flood the log.

## Results

Laptop, 4 cores / 8 threads, x86_64, Linux 6.8, gcc 11.4, `-O3`, 64 blocks per buffer.

Detection events over one scenario (`./rf_monitor -q -t 16`):

```
t=  0.50 s  + bursty wideband 18.2 MHz @ -25.0 MHz (Wi-Fi-like)
t=  3.52 s  + continuous wideband 10.2 MHz @ +15.0 MHz (video-like), SNR 14 dB
t=  4.52 s  + FHSS control link: ~532 hops/s over -37.7..+38.1 MHz, SNR 10 dB
t=  4.52 s  + DRONE DETECTED: control link + video link
t= 13.57 s  - continuous wideband signal lost
t= 13.57 s  - drone signals gone
t= 13.82 s  - FHSS control link lost
```

- The video link is found 0.5 s after it starts (two 0.25 s windows of debounce).
- The control link is found at 4.5 s, when it reaches about 10 dB above the noise:
  earlier the drone is too far. The loss is reported 0.3–0.6 s after the signals stop.
- Measured hop rate: 456–578 hops/s per window, against the true 500.

Check against the ground truth (`make test`, two scenarios):

```
check against ground truth (126 windows of 0.25 s):
  [PASS] drone close: verdict DRONE in 48 of 48 windows (need 90%)
  [PASS] no drone: false DRONE verdict in 0 of 26 windows (allow 5%)
  [PASS] hop rate while close: 494 hops/s (true 500, allow 400..600)
  [PASS] no drone: false FHSS or carrier in 0 of 26 windows (allow 5%)
  [PASS] Wi-Fi-like interferer found in 126 of 126 windows (need 80%)
  [PASS] lossless mode: 0 drops, 0 sequence gaps (need 0)
  info: while close, control link seen in 80% of blocks, 65 complete dwells per window, hop rate error 9 hops/s on average
  info: drone on (any distance): FHSS found in 73 of 95 windows
CHECK: PASS
```

The check does fail when it should: a short run without the drone, or a detector with a
deliberately broken threshold, both end with `CHECK: FAIL` and exit status 1.

Pipeline:

| Mode | Result |
|---|---|
| Real time (`./rf_monitor -q -t 16`) | 4 901–4 902 of 4 902 buffers processed (0–1 dropped), DSP load ~45%, DSP time per buffer avg 1.2–1.5 ms, p99 ~3 ms against a 3.264 ms budget |
| As fast as possible (`make bench`) | 2.6–2.7x real time, ~810 MB/s of I/Q, no drops |
| ThreadSanitizer (`make tsan`) | no warnings, both headless and with the waterfall drawn in a pseudo-terminal |
| AddressSanitizer + UBSan | no errors |

### From the double buffer to a ring (`-n`)

The monitor started on the test task's double buffer, and `-n 2` still runs on that very
code (`../shared_buffers`). Measurements showed the weak spot of two slots: when the OS
takes the DSP's core for a few milliseconds, the ADC finds both slots busy and loses data.
So [`ring_buffer.c`](ring_buffer.c) generalizes the same protocol:

- **N slots instead of 2.** Two counters that only grow, `head` (written by the ADC only)
  and `tail` (written by the DSP only); slot `i` is at `i % N`. The same acquire/release
  pairs as in the double buffer make sure the DSP never sees a half-written slot and the
  ADC never overwrites a slot that is still being read.
- **The reader sleeps on a futex.** The task's API is non-blocking, so with `-n 2` the
  idle DSP polls with 100 µs sleeps. The ring lets it sleep in the kernel until the ADC
  commits a slot, then wakes it at once: lower latency, and no CPU spent while idle.
  A `waiting` flag with sequentially consistent accesses on both sides rules out a lost
  wake-up (see the comment at the top of the file).
- **Tests:** [`test_ring.c`](test_ring.c) checks empty / full, FIFO order and counter
  wrap-around for every N, and passes 50 000 numbered slots between two threads. It also
  runs under ThreadSanitizer. With the reader's `acquire` deliberately weakened to
  `relaxed`, ThreadSanitizer reports 7 races, so the test does catch that mistake.

Measured over 20 s in real time (6 127 buffers), one run each:

| Conditions | `-n 2` (test task) | `-n 4` (ring) | `-n 8` (ring) |
|---|---|---|---|
| idle machine: latency ADC → detection, p99 | 3.15 ms | **2.65 ms** | |
| bursts: 16 processes busy for 15 ms every 100 ms | 74 dropped | 4 dropped | **0 dropped** |
| constant load: 3 busy processes | 141–247 dropped | 77–539 dropped | |

- **Short stalls are what extra slots fix.** Under bursts, 4 slots cut the losses
  roughly 20-fold and 8 slots removed them. The cost is that data can wait longer in
  the queue, so the worst-case latency grows.
- **More slots do not help a DSP that is too slow on average.** Under constant load the
  DSP time per buffer comes close to the 3.264 ms budget, so a queue of any length
  eventually fills up. That needs less work per buffer (`-k`), more cores, or `SCHED_FIFO` (below).

### Spectra on two cores (`-j`)

The analyzed blocks of a buffer are independent, so [`dsp_pool.c`](dsp_pool.c) splits them:
the `dsp` thread computes the first half and a helper thread `dsp1` the second half at
the same time. The hand-off uses the same tools as the ring: the job is published with a
release store and a futex wake-up, and each helper reports "done" with a release
increment that the `dsp` thread reads with acquire before it releases the slot.
Averaging, the noise floor and detection stay in the `dsp` thread.

Measured over 20 s in real time:

| Conditions | `-j 1` | `-j 2` (default) |
|---|---|---|
| idle: DSP time per buffer, avg / p99 | 1.37–1.43 / 2.25–2.40 ms | **1.02–1.08 / 1.69–1.72 ms** |
| 3 busy processes: DSP time per buffer, avg / p99 | 2.03–2.31 / 3.28–3.40 ms | **1.73–1.75 / 1.86–1.93 ms** |
| 8 busy processes (no `SCHED_FIFO`): dropped | 2 009 | 1 028 |
| as fast as possible (`-s 0`): speed | 2.95x real time | **4.34x real time** |

The gain is less than 2x because only the FFTs are split. With `-j 3` the pipeline is
slower than with 2 on this 4-core laptop: the signal generator needs a core too, and
the threads start to share hyperthreads.

### Real-time setup (`-r`)

With `-r`, the `adc` and `dsp` threads are pinned to two separate physical cores (CPU 2
and 3 on a 4-core / 8-thread laptop). The `display` thread is kept off those cores and their
hyperthread siblings and runs at a lower priority (nice 10). The `adc` and `dsp` threads
also ask for `SCHED_FIFO` (priorities 60 and 50), so that ordinary programs can no longer
push them off the CPU. Linux grants that only with permission. Without it, the run goes on
with pinning only, and the summary says so.

Measured over 20 s of real time (6 127 buffers) on a 4-core / 8-thread laptop. The load is
N busy-loop processes at normal priority.

| Load | Options | Dropped | DSP time per buffer, avg / p99 |
|---|---|---|---|
| none | default | 0 | 1.3 / 2.0 ms |
| none | `-r`, `SCHED_FIFO` granted | 0 | 1.3 / 2.2 ms |
| 3 processes | default | 0–468 (varies between runs) | 2.0–3.0 / 3.0–4.0 ms |
| 3 processes | `-r`, `SCHED_FIFO` granted | 0 | 1.9 / 3.0 ms |
| 8 processes (every core) | default | 2 717 | 5.8 / 12.2 ms |
| 8 processes | `-r`, `SCHED_FIFO` granted | 1 416 | 4.2 / 4.4 ms |
| 8 processes | `-k 32` | 1 309 | 3.2 / 8.0 ms |
| 8 processes | **`-r -k 32`, `SCHED_FIFO` granted** | **0** (two runs) | **2.0 / 2.1 ms** |
| 8 processes | `-r`, pinning only (`SCHED_FIFO` denied) | 3 540 | 7.6 / 17.2 ms |

What this shows:

- **`SCHED_FIFO` removes the spikes.** With it, p99 is almost equal to the average: nothing
  takes the core away from the DSP. Pinning without it does not help under load.
- **It does not make the core faster.** When every core is busy, the laptop lowers its clock
  and the hyperthread sibling of the DSP core is busy too, so even the average DSP time goes
  over the 3.264 ms budget with 64 blocks. Halving the work (`-k 32`) brings it back under.
- So a real-time pipeline needs both: priority, so that the deadline is not taken away, and
  headroom, so that the work fits the deadline on a slowed-down core.

To allow `SCHED_FIFO` for this binary only (the tool asks for your password):

```bash
sudo setcap cap_sys_nice+ep ./rf_monitor
```

`make` rebuilds the binary and drops this permission, so run it again after each build.

Where the time goes per buffer (measured separately): signal generation ~0.45 ms,
128 FFTs of 1024 points ~1.0 ms, averaging + median + detection ~0.1 ms.

Speeding up the generator was a lesson in itself: the first version took 1.45 ms per buffer.
The hot loop did not vectorize because of float branches in rounding; precomputed FSK
tones, padded tables and integer clipping brought it down to 0.45 ms.

## Limits and next steps

- **Tried and rejected: huge pages for the ring.** With `madvise(MADV_HUGEPAGE)` the
  kernel did back the 4 MB ring with 2 MB pages, but over 5 alternating runs of
  `-s 0 -t 32 -j 1` the median speed was 2.36x against 2.31x real time, and the median DSP
  time per buffer 1.38 ms against 1.41 ms: about 2%, within the spread between runs. The
  DSP reads only ~0.5 MB of each buffer, and the 4 KB pages that covers already fit in
  the TLB, so there is little to gain. Not kept.

- **Tried and rejected: CFAR for the control link.** A greatest-of CA-CFAR (each bin
  against the mean of 16 bins on each side, 6 guard bins) was compared with the global
  threshold over 64 s of the scenario. It found nothing more: the control link was seen in
  76–78% of blocks against 80%, the hop rate was off by 10–24 hops/s against 9. The
  first version even reported 3 144 hops/s, because its noisier local estimate let 2-bin
  noise spikes through, and each spike counted as two hops. In this scene the noise
  floor is flat, and a hop that lands under the video link is about 6 dB weaker than the
  video in the same bins, so no threshold can see it. CFAR pays off with an uneven floor
  (filter roll-off of a real front end) or strong interferers next to weak signals, so it
  belongs with real recorded I/Q, not with this simulation. The check mode now also counts
  false narrowband detections without a drone and prints the hop rate error, which is how
  the comparison was made.

- **One receive channel.** A direction finder needs several coherent channels. Next step:
  4 simulated antennas with a phase shift that depends on the drone's angle, and a bearing
  estimate from phase differences (the principle of a passive direction finder).
- **The FFT is a plain radix-2 in C.** FFTW, SIMD intrinsics (NEON on ARM) or, in a real
  sensor, the FPGA would be several times faster and allow analyzing every frame.
- **Synthetic signals.** The scene is a model. Recorded I/Q from an SDR (RTL-SDR, HackRF)
  could replace the generator without changing the rest of the pipeline.
- **The terminal is the UI.** In a product the detections would go out over the network
  (for example to a UTM system), not to a screen.
