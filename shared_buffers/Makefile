CC     = gcc
CFLAGS = -O2 -Wall -Wextra -std=gnu11 -pthread $(EXTRA_CFLAGS)
# ThreadSanitizer build. setarch -R disables ASLR: newer kernels use more mmap
# randomization bits than TSan supports and it fails with "unexpected memory mapping".
TSAN_FLAGS = -O1 -g -Wall -Wextra -std=gnu11 -pthread -fsanitize=thread
NO_ASLR    = setarch $$(uname -m) -R

LIB = shared_buffers.c shared_buffers.h

.PHONY: all test run tsan clean

all: test_throughput test_unit

test_throughput: test_throughput.c $(LIB)
	$(CC) $(CFLAGS) shared_buffers.c test_throughput.c -o $@

test_unit: test_unit.c $(LIB)
	$(CC) $(CFLAGS) shared_buffers.c test_unit.c -o $@

test_tsan: test_throughput.c $(LIB)
	$(CC) $(TSAN_FLAGS) shared_buffers.c test_throughput.c -o $@

test: test_unit
	./test_unit

tsan: test_tsan
	$(NO_ASLR) ./test_tsan -n 256
	$(NO_ASLR) ./test_tsan -n 64 -r 200
	$(NO_ASLR) ./test_tsan -n 64 -w 200
	$(NO_ASLR) ./test_tsan -n 256 -d -w 100 -r 200
	$(NO_ASLR) ./test_tsan -n 256 -z
	$(NO_ASLR) ./test_tsan -n 256 -z -d -w 100 -r 200
	$(NO_ASLR) ./test_tsan -n 64 -g
	$(NO_ASLR) ./test_tsan -n 64 -g -z

run: test_throughput
	@echo "=== both fast ===";                ./test_throughput
	@echo; echo "=== both fast, no verify ==="; ./test_throughput -V
	@echo; echo "=== both fast, no verify, pinned to cores ==="; ./test_throughput -V -a
	@echo; echo "=== zero-copy ===";            ./test_throughput -z
	@echo; echo "=== zero-copy, no verify, pinned to cores ==="; ./test_throughput -z -V -a
	@echo; echo "=== fresh random packet every time ==="; ./test_throughput -g
	@echo; echo "=== fresh random packet, generated straight into the slot (zero-copy) ==="; ./test_throughput -g -z
	@echo; echo "=== slow reader (500 us) ==="; ./test_throughput -r 500
	@echo; echo "=== slow writer (500 us) ==="; ./test_throughput -w 500
	@echo; echo "=== writer 300 us, reader 500 us, drop mode ==="; ./test_throughput -w 300 -r 500 -d

clean:
	rm -f test_throughput test_unit test_tsan
