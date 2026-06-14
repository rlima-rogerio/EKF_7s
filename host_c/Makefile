CC ?= cc
CFLAGS ?= -std=c99 -O2 -Wall -Wextra -pedantic
LDFLAGS ?= -lm

BUILD_DIR := build
TARGET := $(BUILD_DIR)/ekf7_host
SOURCES := src/main.c src/ekf_host.c

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(SOURCES) include/ekf_host.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -Iinclude $(SOURCES) -o $@ $(LDFLAGS)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

clean:
	rm -rf $(BUILD_DIR)
