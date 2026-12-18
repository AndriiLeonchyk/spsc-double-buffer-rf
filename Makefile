# Top-level shortcuts. Each project also has its own Makefile.
.PHONY: all test tsan clean run monitor demo

all test tsan clean:
	$(MAKE) -C shared_buffers $@
	$(MAKE) -C rf_monitor $@

# Throughput scenarios of the double buffer.
run:
	$(MAKE) -C shared_buffers run

# Live RF waterfall in real time.
monitor:
	$(MAKE) -C rf_monitor run

# The same in slow motion, where individual frequency hops are visible.
demo:
	$(MAKE) -C rf_monitor slow
