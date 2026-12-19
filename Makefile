CC      := gcc
CFLAGS  := -std=c99 -O3 -Wall -Wextra -Werror -Iinclude
LDFLAGS :=

LIB_SRCS  := src/luct_3grid_ctrl.c src/fhp_bow_gate.c
TEST_BIN  := build/test_suite
BENCH_BIN := build/bench_c99

.PHONY: all test bench export-data clean

all: $(TEST_BIN) $(BENCH_BIN)

build:
	@mkdir -p build

data:
	@mkdir -p data

$(TEST_BIN): $(LIB_SRCS) tests/test_suite.c include/luct_3grid_ctrl.h | build
	$(CC) $(CFLAGS) $(LIB_SRCS) tests/test_suite.c -o $@ $(LDFLAGS)

$(BENCH_BIN): $(LIB_SRCS) benchmarks/bench_c99.c include/luct_3grid_ctrl.h | build
	$(CC) $(CFLAGS) $(LIB_SRCS) benchmarks/bench_c99.c -o $@ $(LDFLAGS)

test: $(TEST_BIN)
	./$(TEST_BIN)

bench: $(BENCH_BIN)
	./$(BENCH_BIN)

export-data: $(TEST_BIN) $(BENCH_BIN) | data
	./$(TEST_BIN) --export-csv
	./$(BENCH_BIN) --export-csv

clean:
	rm -rf build
