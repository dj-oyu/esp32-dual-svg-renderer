CC ?= gcc
CFLAGS ?= -std=c99 -Wall -Wextra -Werror -O2 -Iprotocol -Iinterpreter -Irenderer
LDFLAGS ?= -lm -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc

LIB_SRCS = protocol/ir_framing.c renderer/renderer.c renderer/renderer_pie.c interpreter/interpreter.c interpreter/svg_ttf_provider.c interpreter/svg_anim.c
HDRS = protocol/ir_spec.h protocol/ir_framing.h interpreter/interpreter.h interpreter/svg_ttf_provider.h interpreter/svg_anim.h renderer/renderer.h renderer/renderer_pie.h

HARNESS_BIN = build/test_harness
PROPS_BIN   = build/test_properties

# Property test knobs: `make test SEED=0x1234 SCALE=50`
SEED  ?= 0x2545F491
SCALE ?= 1

# Quint knobs (fast tier defaults; nightly overrides them)
QUINT ?= quint
SPEC  = spec/renderer_protocol.qnt
QUINT_SAMPLES ?= 10000
QUINT_STEPS   ?= 20
APALACHE_STEPS ?= 6

.PHONY: all test spec spec-sim spec-verify spec-deep clean

all: $(HARNESS_BIN) $(PROPS_BIN)

build:
	mkdir -p build

$(HARNESS_BIN): tests/test_harness.c $(LIB_SRCS) $(HDRS) | build
	$(CC) $(CFLAGS) tests/test_harness.c $(LIB_SRCS) -o $@ $(LDFLAGS)

$(PROPS_BIN): tests/test_properties.c $(LIB_SRCS) $(HDRS) | build
	$(CC) $(CFLAGS) tests/test_properties.c $(LIB_SRCS) -o $@ $(LDFLAGS)

## Tier 1 (seconds): oracle harness + property/fuzz tests with a fixed seed
test: $(HARNESS_BIN) $(PROPS_BIN)
	./$(HARNESS_BIN)
	./$(PROPS_BIN) $(SEED) $(SCALE)

## Tier 1 (sub-second): typecheck, random simulation, and witnesses that must be reachable
spec-sim:
	$(QUINT) typecheck $(SPEC)
	$(QUINT) run $(SPEC) --invariant=safety --max-samples=$(QUINT_SAMPLES) --max-steps=$(QUINT_STEPS)
	@for w in witnessNoSceneShown witnessNoTornCandidate; do \
	  if $(QUINT) run $(SPEC) --invariant=$$w --max-samples=$(QUINT_SAMPLES) --max-steps=$(QUINT_STEPS) >/dev/null 2>&1; then \
	    echo "[FAIL] witness $$w not reached: model is vacuous"; exit 1; \
	  else echo "[PASS] witness $$w reachable"; fi; done

## Tier 2 (~10 s + Apalache startup): bounded exhaustive check (SMT, every interleaving up to depth)
spec-verify:
	$(QUINT) verify $(SPEC) --invariant=safety --max-steps=$(APALACHE_STEPS)

spec: spec-sim spec-verify

## Tier 3 (nightly, minutes): deep exhaustive check + large simulation
spec-deep:
	$(MAKE) spec QUINT_SAMPLES=1000000 QUINT_STEPS=40 APALACHE_STEPS=16

clean:
	rm -rf build
