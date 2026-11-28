CC ?= cc
CFLAGS ?= -std=c99 -Wall -Wextra -Werror -O2
CPPFLAGS += -Iinclude
LDLIBS += -lm
PYTHON ?= python3

BUILD := build
TARGETS := $(BUILD)/test_slx_profile $(BUILD)/test_slx_aero

.PHONY: all test ci host-test model-check verify clean
all: test

ci: test

test: host-test model-check

host-test: $(TARGETS)
	./$(BUILD)/test_slx_profile
	./$(BUILD)/test_slx_aero

model-check:
	$(PYTHON) tests/test_model_manifest.py

verify: test

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/slx_profile.o: src/slx_profile.c include/slx_profile.h include/slx_aero.h | $(BUILD)
	$(CC) $(CFLAGS) $(CPPFLAGS) -c $< -o $@

$(BUILD)/slx_aero.o: src/slx_aero.c include/slx_aero.h include/slx_profile.h | $(BUILD)
	$(CC) $(CFLAGS) $(CPPFLAGS) -c $< -o $@

$(BUILD)/test_slx_profile.o: tests/test_slx_profile.c include/slx_profile.h | $(BUILD)
	$(CC) $(CFLAGS) $(CPPFLAGS) -c $< -o $@

$(BUILD)/test_slx_aero.o: tests/test_slx_aero.c include/slx_aero.h include/slx_profile.h | $(BUILD)
	$(CC) $(CFLAGS) $(CPPFLAGS) -c $< -o $@

$(BUILD)/test_slx_profile: $(BUILD)/slx_profile.o $(BUILD)/slx_aero.o $(BUILD)/test_slx_profile.o
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/test_slx_aero: $(BUILD)/slx_profile.o $(BUILD)/slx_aero.o $(BUILD)/test_slx_aero.o
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

clean:
	rm -rf $(BUILD)
