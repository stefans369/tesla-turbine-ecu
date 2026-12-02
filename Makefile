# Builds the controller as a shared library for the simulation harness and
# runs the checks. The same sources compile for the target with the vendor
# toolchain; nothing here is PC-specific except the -shared link.

CC      ?= gcc
CSTD    := -std=c99
WARN    := -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wdouble-promotion -Wfloat-equal -Werror
CFLAGS  ?= -O2
INC     := -Ifirmware/include -Ifirmware/src
SRC     := $(wildcard firmware/src/*.c)
BUILD   := build
PYTHON  ?= python3

.PHONY: all lib sanitize test report clean

all: lib

lib: $(BUILD)/libecu.so

$(BUILD)/libecu.so: $(SRC) firmware/include/ecu.h firmware/src/ecu_private.h
	@mkdir -p $(BUILD)
	$(CC) $(CSTD) $(WARN) $(CFLAGS) $(INC) -fPIC -shared -o $@ $(SRC) -lm

# Same library with the undefined-behaviour sanitizer; any hit aborts the test run.
$(BUILD)/libecu_ubsan.so: $(SRC) firmware/include/ecu.h firmware/src/ecu_private.h
	@mkdir -p $(BUILD)
	$(CC) $(CSTD) $(WARN) -O1 -g -fsanitize=undefined -fno-sanitize-recover=all $(INC) -fPIC -shared -o $@ $(SRC) -lm

test: lib
	$(PYTHON) -m pytest -q

sanitize: $(BUILD)/libecu_ubsan.so
	ECU_LIB=$(BUILD)/libecu_ubsan.so $(PYTHON) -m pytest -q

# Re-runs every validation scenario and rewrites docs/validation.md and docs/img/.
report: lib
	$(PYTHON) -m sim.report

clean:
	rm -rf $(BUILD) .pytest_cache
	find . -name __pycache__ -type d -prune -exec rm -rf {} +
