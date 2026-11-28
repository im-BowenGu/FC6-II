# GNU Make pipeline for the profile SDK. FHS paths only; no Nix-specific flags
# here. C is compiled with gcc (never clang); new code is Rust linked to that C
# through FFI. LLVM comes from the toolchain used to run cargo.

CC ?= gcc
AR ?= ar
CARGO ?= cargo
CARGO_FLAGS ?= --offline

ROCKETS_DIR := ../rockets/s-lx
C_INC := $(ROCKETS_DIR)/include
C_SRCS := $(ROCKETS_DIR)/src/slx_aero.c $(ROCKETS_DIR)/src/slx_profile.c
C_OBJS := build/slx_aero.o build/slx_profile.o
C_LIB := build/libslx_c.a
PROFILE := $(ROCKETS_DIR)/data/profile.json
AERO := $(ROCKETS_DIR)/data/aero.csv

BIN := target/release/rocket-profile
RUST_SRC := $(wildcard src/*.rs tests/*.rs)
FIN ?= 0
OUT ?= build/trajectory.csv
SIM_OUT ?= build/simulate.csv
EVENTS ?= build/simulate.events.jsonl
SIM_ARGS ?=

# Profile creation inputs. CREATE_FLAGS may carry --no-cfd, --force, --target,
# --tolerance and other CLI switches that have no Make variable below.
CREATE_NAME ?=
STL ?=
ORK ?=
MOVABLE_FINS ?= auto
SURFACES ?=
UNITS ?= mm
SIMULATOR ?=
CREATE_FLAGS ?=

export RUSTFLAGS = -L native=$(abspath build)

.PHONY: all test c-test rust-test validate predict solve simulate create clean
all: test

test: c-test rust-test

build:
	mkdir -p build

build/slx_aero.o: $(ROCKETS_DIR)/src/slx_aero.c $(C_INC)/slx_aero.h $(C_INC)/slx_profile.h | build
	$(CC) -std=c99 -O2 -fPIC -Wall -Wextra -Werror -I$(C_INC) -c $< -o $@

build/slx_profile.o: $(ROCKETS_DIR)/src/slx_profile.c $(C_INC)/slx_profile.h $(C_INC)/slx_aero.h | build
	$(CC) -std=c99 -O2 -fPIC -Wall -Wextra -Werror -I$(C_INC) -c $< -o $@

$(C_LIB): $(C_OBJS)
	$(AR) rcs $@ $^

$(BIN): $(C_LIB) $(RUST_SRC) Cargo.toml
	$(CARGO) build --release $(CARGO_FLAGS)

c-test: $(C_LIB) | build
	$(CC) -std=c99 -O2 -Wall -Wextra -Werror -I$(C_INC) \
	    $(ROCKETS_DIR)/tests/test_slx_profile.c $(C_OBJS) -lm -o build/test_slx_profile
	./build/test_slx_profile
	$(CC) -std=c99 -O2 -Wall -Wextra -Werror -I$(C_INC) \
	    $(ROCKETS_DIR)/tests/test_slx_aero.c $(C_OBJS) -lm -o build/test_slx_aero
	./build/test_slx_aero

rust-test: $(C_LIB)
	$(CARGO) test --release $(CARGO_FLAGS)

validate: $(BIN)
	$(BIN) validate $(PROFILE) $(AERO)

predict: $(BIN) | build
	$(BIN) predict $(PROFILE) $(AERO) --fin $(FIN) --out $(OUT)

solve: $(BIN) | build
	$(BIN) solve $(PROFILE) $(AERO) --out $(OUT)

# Closed-loop run of the real C core. Telemetry uses the flight CSV schema;
# the JSONL file records every guidance state change and flight milestone.
simulate: $(BIN) | build
	$(BIN) simulate $(PROFILE) $(AERO) --out $(SIM_OUT) --events $(EVENTS) $(SIM_ARGS)

# Full profile creation: STL + movable surfaces -> avionics text profile and
# simulator CFD config, then `make cfd-record` and import of the fitted lookup.
# The CLI treats its working directory as the FC6-II root (profiles go in
# rockets/<name>, the sibling simulator is the default), so run it from there.
# ORK/STL/SURFACES/SIMULATOR are interpreted relative to that root too.
create: $(BIN)
	@test -n "$(CREATE_NAME)" || { echo "set CREATE_NAME=<name>"; exit 2; }
	cd .. && $(abspath $(BIN)) create $(CREATE_NAME) \
	  $(if $(ORK),--ork $(ORK),) \
	  $(if $(STL),--stl $(STL),) \
	  --movable-fins $(MOVABLE_FINS) \
	  $(if $(SURFACES),--surfaces $(SURFACES),) \
	  --units $(UNITS) \
	  $(if $(SIMULATOR),--simulator $(SIMULATOR),) \
	  $(CREATE_FLAGS)

clean:
	rm -rf build target
