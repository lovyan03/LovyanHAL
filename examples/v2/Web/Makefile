EMCC ?= emcc
NODE ?= node
PYTHON ?= python3
PORT ?= 8000

SCREEN_W ?= 320
SCREEN_H ?= 240
BUILD_DIR ?= build

LHAL_ROOT := ../../..
SRCS := main.cpp $(wildcard $(LHAL_ROOT)/src/lovyan_hal/v2/*.cpp)
# Every library header: a stale build would let "make check" pass.
HDRS := demo.hpp $(shell find $(LHAL_ROOT)/src $(LHAL_ROOT)/impl -name '*.h' -o -name '*.hpp' -o -name '*.inl')

CXXFLAGS := -O2 -std=c++17 -Wall -Wextra \
            -DSCREEN_W=$(SCREEN_W) -DSCREEN_H=$(SCREEN_H) \
            -I$(LHAL_ROOT)/src
LDFLAGS := --no-entry -sSTANDALONE_WASM=1 -sALLOW_MEMORY_GROWTH=1

.PHONY: all check serve clean

all: $(BUILD_DIR)/app.wasm $(BUILD_DIR)/index.html $(BUILD_DIR)/app.js

$(BUILD_DIR)/app.wasm: $(SRCS) $(HDRS) Makefile
	mkdir -p $(BUILD_DIR)
	$(EMCC) $(CXXFLAGS) $(SRCS) $(LDFLAGS) -o $@

$(BUILD_DIR)/index.html: index.html
	mkdir -p $(BUILD_DIR)
	cp $< $@

$(BUILD_DIR)/app.js: app.js
	mkdir -p $(BUILD_DIR)
	cp $< $@

check: $(BUILD_DIR)/app.wasm
	$(NODE) check.js $(BUILD_DIR)/app.wasm

serve: all
	$(PYTHON) -m http.server --bind 127.0.0.1 -d $(BUILD_DIR) $(PORT)

clean:
	rm -rf $(BUILD_DIR)
