CC ?= gcc
CFLAGS ?= -std=c99 -Wall -Wextra -Werror -O2 -Iprotocol -Iinterpreter -Irenderer -Iaudio
LDFLAGS ?= -lm -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc

LIB_SRCS = protocol/ir_framing.c renderer/renderer.c renderer/renderer_pie.c interpreter/interpreter.c interpreter/svg_ttf_provider.c interpreter/svg_anim.c audio/svg_synth.c
HDRS = protocol/ir_spec.h protocol/ir_framing.h interpreter/interpreter.h interpreter/svg_ttf_provider.h interpreter/svg_anim.h renderer/renderer.h renderer/renderer_pie.h audio/svg_synth.h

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

.PHONY: all test stack-check spec spec-sim spec-verify spec-deep clean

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
	@$(MAKE) stack-check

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


## Stack budget guard (prevents CoreS3 / ESP32 stack overflows; #48)
stack-check: | build
	$(CC) $(CFLAGS) -fstack-usage -c interpreter/interpreter.c -o build/interp_su.o
	$(CC) $(CFLAGS) -fstack-usage -c renderer/renderer.c -o build/rend_su.o
	$(CC) $(CFLAGS) -fstack-usage -c audio/svg_synth.c -o build/synth_su.o
	@awk -F'\t' '{ 	  n=split($$1,a,":"); fn=a[n]; bytes=$$2+0; 	  if (fn=="svg_interpreter_compile_svg" && bytes > 7168) { printf("[FAIL] %s stack=%d > 7168\n", fn, bytes); err=1 } 	  if (fn=="compile_xml_fragment" && bytes > 2048) { printf("[FAIL] %s stack=%d > 2048\n", fn, bytes); err=1 } 	  if (fn=="prescan_def_elements" && bytes > 2048) { printf("[FAIL] %s stack=%d > 2048\n", fn, bytes); err=1 } 	  if (fn=="render_ir_rect_core" && bytes > 2048) { printf("[FAIL] %s stack=%d > 2048\n", fn, bytes); err=1 } 	  if (fn=="ensure_clip_row" && bytes > 256) { printf("[FAIL] %s stack=%d > 256\n", fn, bytes); err=1 } 	  if (fn=="svg_synth_render_i16" && bytes > 1024) { printf("[FAIL] %s stack=%d > 1024\n", fn, bytes); err=1 } 	} END { exit err }' build/interp_su.su build/rend_su.su build/synth_su.su
	@echo "[PASS] Stack usage within ESP32 CoreS3 budget:"
	@sort -k2 -nr build/interp_su.su | head -n 3
	@sort -k2 -nr build/rend_su.su | head -n 3
	@sort -k2 -nr build/synth_su.su | head -n 2
	@rm -f build/interp_su.o build/interp_su.su build/rend_su.o build/rend_su.su build/synth_su.o build/synth_su.su

clean:
	rm -rf build
