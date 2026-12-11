CC ?= gcc
CFLAGS ?= -std=c99 -Wall -Wextra -Werror -O2 -Iprotocol -Iinterpreter -Irenderer
LDFLAGS ?= -lm -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc

TEST_BIN = build/test_harness
SRCS = tests/test_harness.c protocol/ir_framing.c renderer/renderer.c interpreter/interpreter.c
HDRS = protocol/ir_spec.h protocol/ir_framing.h interpreter/interpreter.h renderer/renderer.h

.PHONY: all test clean

all: $(TEST_BIN)

build:
	mkdir -p build

$(TEST_BIN): build $(SRCS) $(HDRS)
	$(CC) $(CFLAGS) $(SRCS) -o $(TEST_BIN) $(LDFLAGS)

test: $(TEST_BIN)
	./$(TEST_BIN)

clean:
	rm -rf build
