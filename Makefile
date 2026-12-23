CXX      ?= c++
CXXFLAGS := -std=c++20 -O2 -Wall -Wextra -Werror -fno-exceptions -pthread
SAN      := -g -O1 -fsanitize=address,undefined -fno-sanitize-recover=all
TSAN     := -g -O1 -fsanitize=thread

CORE := src/core/dbc.cpp src/core/safety.cpp src/core/bms.cpp
SIM  := src/sim/sim.cpp
HDR  := $(wildcard src/core/*.hpp src/sim/*.hpp tests/*.hpp)
UNIT := tests/test_main.cpp tests/test_can.cpp tests/test_estimation.cpp tests/test_safety.cpp

.PHONY: all test unit asan tsan report report-soc report-latency report-short report-false tune docs clean

all: build/bms_tool

build:
	mkdir -p build

build/bms_tool: src/tools/main.cpp $(CORE) $(SIM) $(HDR) | build
	$(CXX) $(CXXFLAGS) -o $@ src/tools/main.cpp $(CORE) $(SIM)

build/unit: $(UNIT) $(CORE) $(SIM) $(HDR) | build
	$(CXX) $(CXXFLAGS) -o $@ $(UNIT) $(CORE) $(SIM)

build/unit_san: $(UNIT) $(CORE) $(SIM) $(HDR) | build
	$(CXX) $(CXXFLAGS) $(SAN) -o $@ $(UNIT) $(CORE) $(SIM)

build/noalloc: tests/test_noalloc.cpp $(CORE) $(SIM) $(HDR) | build
	$(CXX) $(CXXFLAGS) -o $@ tests/test_noalloc.cpp $(CORE) $(SIM)

build/ring_tsan: tests/test_ring.cpp $(CORE) $(SIM) $(HDR) | build
	$(CXX) $(CXXFLAGS) $(TSAN) -o $@ tests/test_ring.cpp $(CORE) $(SIM)

unit: build/unit build/noalloc
	./build/unit
	./build/noalloc

asan: build/unit_san
	./build/unit_san

tsan: build/ring_tsan
	./build/ring_tsan

test: unit asan tsan build/bms_tool

# Four sweeps, run side by side (never more than 5 processes).
report: build/bms_tool
	@$(MAKE) --no-print-directory -j5 report-soc report-latency report-short report-false
	@for f in soc latency short false; do cat build/report_$$f.txt; echo; done

report-soc report-latency report-short report-false: report-%: build/bms_tool
	./build/bms_tool $* > build/report_$*.txt

tune: build/bms_tool
	./build/bms_tool tune

docs: build/bms_tool
	./build/bms_tool export docs/data

clean:
	rm -rf build
