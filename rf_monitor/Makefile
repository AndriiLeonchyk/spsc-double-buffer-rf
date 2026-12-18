CC     = gcc
CFLAGS = -O3 -Wall -Wextra -std=gnu11 -pthread -I../shared_buffers
LDLIBS = -lm
TSAN_FLAGS = -O1 -g -Wall -Wextra -std=gnu11 -pthread -I../shared_buffers -fsanitize=thread
NO_ASLR    = setarch $$(uname -m) -R

SRCS = main.c signal_gen.c dsp.c detect.c display.c ../shared_buffers/shared_buffers.c
HDRS = rf.h ../shared_buffers/shared_buffers.h

.PHONY: all run slow test bench tsan clean

all: rf_monitor

rf_monitor: $(SRCS) $(HDRS)
	$(CC) $(CFLAGS) $(SRCS) -o $@ $(LDLIBS)

rf_monitor_tsan: $(SRCS) $(HDRS)
	$(CC) $(TSAN_FLAGS) $(SRCS) -o $@ $(LDLIBS)

# Live waterfall in real time (Ctrl+C to quit).
run: rf_monitor
	./rf_monitor

# Slow motion from second 7 (drone approaching): individual hops and Wi-Fi bursts are visible.
slow: rf_monitor
	./rf_monitor -s 0.1 -o 7

# Two full scenarios as fast as possible, checked against the ground truth (fails on mismatch).
test: rf_monitor
	./rf_monitor -q -c -s 0 -t 32

# How many times faster than real time the pipeline can go.
bench: rf_monitor
	./rf_monitor -q -s 0 -t 16

tsan: rf_monitor_tsan
	$(NO_ASLR) ./rf_monitor_tsan -q -s 0 -t 4

clean:
	rm -f rf_monitor rf_monitor_tsan
