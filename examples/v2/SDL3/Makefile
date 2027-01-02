CXX ?= c++
PKG_CONFIG ?= pkg-config
BUILD_DIR ?= build

LHAL_ROOT := ../../..
SDL3_CFLAGS ?= $(patsubst -I%,-isystem %,$(shell $(PKG_CONFIG) --cflags sdl3))
SDL3_LIBS ?= $(shell $(PKG_CONFIG) --libs sdl3)

CXXFLAGS := -O2 -std=c++17 -pthread -Wall -Wextra -Werror -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Wcast-qual -Wdouble-promotion \
            -I$(LHAL_ROOT)/src $(SDL3_CFLAGS)
LDFLAGS := -pthread $(SDL3_LIBS)

BIN := $(BUILD_DIR)/sdl3_media_demo
HDRS := app.hpp $(shell find $(LHAL_ROOT)/src -name '*.h' -o -name '*.hpp' -o -name '*.inl')

.PHONY: all check run clean

all: $(BIN)

$(BIN): main.cpp $(HDRS) Makefile
	mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) main.cpp $(LDFLAGS) -o $@

check: $(BIN)
	SDL_VIDEODRIVER=dummy SDL_AUDIODRIVER=dummy $(BIN) --headless --frames 5

run: $(BIN)
	$(BIN)

clean:
	rm -rf $(BUILD_DIR)
