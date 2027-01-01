ifeq ($(origin CC),default)
CC := gcc
endif
ARM64_CC ?= aarch64-linux-gnu-gcc
QEMU_ARM64 ?= qemu-aarch64

CFLAGS := -std=c11 -Wall -Wextra -Werror
BUILD_DIR := build

NATIVE_BIN := $(BUILD_DIR)/test_sc16is750
ARM64_BIN := $(BUILD_DIR)/test_sc16is750_arm64

.PHONY: all test test-arm64 clean

all: test

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(NATIVE_BIN): test_sc16is750.c test_framework.h ../sc16is750_logic.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -I.. -o $@ test_sc16is750.c

test: $(NATIVE_BIN)
	./$(NATIVE_BIN)

$(ARM64_BIN): test_sc16is750.c test_framework.h ../sc16is750_logic.h | $(BUILD_DIR)
	$(ARM64_CC) $(CFLAGS) -I.. -static -o $@ test_sc16is750.c

test-arm64: $(ARM64_BIN)
	$(QEMU_ARM64) ./$(ARM64_BIN)

clean:
	rm -rf $(BUILD_DIR)
