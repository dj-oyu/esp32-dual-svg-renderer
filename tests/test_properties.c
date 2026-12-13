/*
 * Property-based / fuzz tests for the transport and renderer protocol layer.
 * Deterministic PRNG (xorshift32): every failure prints the seed to reproduce.
 *
 *   ./test_properties [seed] [scale]
 *
 * spec/renderer_protocol.qnt states the protocol invariants; this file checks
 * the byte-level properties the model abstracts away (COBS, CRC32, header
 * validation), replays the model's invariants on the real C state, and pins
 * the counterexamples Quint found in protocol v2 as regressions.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ir_spec.h"
#include "ir_framing.h"
#include "interpreter.h"
#include "renderer.h"

/* Same link flags as test_harness: pass-through wrappers. */
extern void *__real_malloc(size_t size);
extern void *__real_calloc(size_t nmemb, size_t size);
extern void *__real_realloc(void *ptr, size_t size);
void *__wrap_malloc(size_t size) { return __real_malloc(size); }
void *__wrap_calloc(size_t n, size_t s) { return __real_calloc(n, s); }
void *__wrap_realloc(void *p, size_t s) { return __real_realloc(p, s); }

static uint32_t g_rng = 0x2545F491u;
static uint32_t rnd(void) {
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}

static int g_failures = 0;
static unsigned g_scale = 1; /* iteration multiplier (nightly CI runs a larger scale) */
static int g_section_base = 0;
static void section_begin(void) { g_section_base = g_failures; }
static void section_end(const char *name) {
    printf("%s %s\n", g_failures == g_section_base ? "[PASS]" : "[FAIL]", name);
}

#define CHECK(cond, ...) do { \
    if (!(cond)) { g_failures++; fprintf(stderr, "[FAIL] %s:%d: ", __FILE__, __LINE__); \
                   fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } } while (0)

#define MAX_RAW 2048u
static uint8_t g_raw[MAX_RAW];
static uint8_t g_enc[MAX_RAW + MAX_RAW / 254u + 16u];
static uint8_t g_dec[MAX_RAW + 16u];

static uint8_t g_slot_a[4096];
static uint8_t g_slot_b[4096];
static uint8_t g_pkt[4096];
static uint8_t g_mut[4096];
static uint16_t g_fb[32 * 32];
static svg_renderer_ctx_t g_rend;

/* ---------------------------------------------------------------------------
 * P1. COBS: decode(encode(x)) == x, encoded frame has exactly one 0x00 (the
 *     delimiter), and the documented output bound is sufficient.
 * ------------------------------------------------------------------------- */
static void prop_cobs_roundtrip(void) {
    static const size_t edge_lens[] = { 1, 2, 253, 254, 255, 256, 507, 508, 509, 510, 1024, MAX_RAW };
    section_begin();
    for (unsigned iter = 0; iter < 4000u * g_scale; ++iter) {
        size_t len = (iter < 12 * 4) ? edge_lens[iter % 12] : 1u + rnd() % MAX_RAW;
        unsigned zero_pct = (iter % 4 == 0) ? 0u : (iter % 4 == 1) ? 100u : rnd() % 50u;
        for (size_t i = 0; i < len; ++i) {
            g_raw[i] = (rnd() % 100u < zero_pct) ? 0u : (uint8_t)(1u + rnd() % 255u);
        }
        size_t bound = len + len / 254u + 2u;
        size_t enc_len = ir_cobs_encode(g_raw, len, g_enc, sizeof(g_enc));
        CHECK(enc_len > 0 && enc_len <= bound, "cobs encode len=%zu enc=%zu bound=%zu", len, enc_len, bound);
        if (enc_len == 0) continue;
        CHECK(g_enc[enc_len - 1] == 0u, "missing delimiter len=%zu", len);
        for (size_t i = 0; i + 1 < enc_len; ++i) {
            if (g_enc[i] == 0u) { CHECK(0, "0x00 inside frame len=%zu at %zu", len, i); break; }
        }
        CHECK(ir_cobs_encode(g_raw, len, g_enc, bound) == enc_len, "encode fails at documented bound len=%zu", len);
        size_t dec_len = ir_cobs_decode(g_enc, enc_len, g_dec, sizeof(g_dec));
        CHECK(dec_len == len && memcmp(g_raw, g_dec, len) == 0, "cobs roundtrip len=%zu zero%%=%u dec=%zu", len, zero_pct, dec_len);
        dec_len = ir_cobs_decode(g_enc, enc_len - 1, g_dec, sizeof(g_dec));
        CHECK(dec_len == len && memcmp(g_raw, g_dec, len) == 0, "cobs roundtrip (no delimiter) len=%zu", len);
    }
    section_end("P1. COBS round-trip / single delimiter / documented size bound");
}

/* ---------------------------------------------------------------------------
 * P2. COBS decoder never writes past out_cap, on arbitrary garbage.
 * ------------------------------------------------------------------------- */
static void prop_cobs_decode_bounded(void) {
    uint8_t out[64 + 8];
    section_begin();
    for (unsigned iter = 0; iter < 20000u * g_scale; ++iter) {
        size_t len = 1u + rnd() % 200u;
        for (size_t i = 0; i < len; ++i) g_raw[i] = (uint8_t)rnd();
        size_t cap = rnd() % 64u;
        memset(out, 0xA5, sizeof(out));
        size_t n = ir_cobs_decode(g_raw, len, out, cap);
        CHECK(n <= cap, "decode returned %zu > cap %zu", n, cap);
        for (size_t i = cap; i < sizeof(out); ++i) {
            if (out[i] != 0xA5u) { CHECK(0, "decode wrote past cap=%zu at %zu", cap, i); break; }
        }
    }
    section_end("P2. COBS decode never writes past out_cap on garbage input");
}

/* ---------------------------------------------------------------------------
 * P3. Every single-bit error anywhere in a packet (header or payload) is
 *     rejected and leaves the renderer state untouched (axiom 6).
 *     Regression: before protocol v3 the CRC covered only the payload, so a
 *     NODE_STYLE with pkt_type 0x03 -> 0x01 was accepted as a 16-byte SCENE_FULL.
 * ------------------------------------------------------------------------- */
static bool ctx_equal(const svg_renderer_ctx_t *a, const svg_renderer_ctx_t *b) {
    return a->active_slot == b->active_slot && a->pending_swap == b->pending_swap &&
           a->commit_requested == b->commit_requested &&
           a->ir_slot_len[0] == b->ir_slot_len[0] && a->ir_slot_len[1] == b->ir_slot_len[1] &&
           memcmp(a->node_tables, b->node_tables, sizeof(a->node_tables)) == 0;
}

static void check_all_bitflips(const char *name, const uint8_t *pkt, size_t len) {
    static svg_renderer_ctx_t before;
    int accepted = 0;
    for (size_t bit = 0; bit < len * 8u; ++bit) {
        svg_renderer_init(&g_rend, g_fb, 32, 32);
        svg_renderer_attach_ir_buffers(&g_rend, g_slot_a, g_slot_b, sizeof(g_slot_a));
        memcpy(&before, &g_rend, sizeof(before));
        memcpy(g_mut, pkt, len);
        g_mut[bit / 8u] ^= (uint8_t)(1u << (bit % 8u));
        bool ok = svg_renderer_apply_packet(&g_rend, g_mut, len);
        if (ok || !ctx_equal(&before, &g_rend)) {
            if (accepted++ == 0) {
                ir_packet_header_t h; memcpy(&h, g_mut, sizeof(h));
                fprintf(stderr, "       %s: bit %zu (byte %zu) flip accepted -> pkt_type=0x%02X payload_len=%u\n",
                        name, bit, bit / 8u, h.pkt_type, (unsigned)h.payload_len);
            }
        }
    }
    CHECK(accepted == 0, "%s: %d of %zu single-bit corruptions were accepted", name, accepted, len * 8u);
}

static void prop_single_bit_errors_rejected(void) {
    ir_matrix2d_t m = { Q16_16_ONE, 0, 0, Q16_16_ONE, 0, 0 };
    size_t n;
    section_begin();

    n = svg_interpreter_build_node_xform_packet(g_pkt, sizeof(g_pkt), 1, &m);
    check_all_bitflips("NODE_XFORM", g_pkt, n);

    n = svg_interpreter_build_node_style_packet(g_pkt, sizeof(g_pkt), 1, IR_STYLE_MASK_FILL, 0xFF0000FFu, 0, 0);
    check_all_bitflips("NODE_STYLE", g_pkt, n);

    ir_node_path_payload_t path;
    memset(&path, 0, sizeof(path));
    path.node_id = 1u;
    path.term_count = 2u;
    path.key[0] = 1u; path.key[1] = 2u;
    path.weight[0] = path.weight[1] = Q16_16_ONE / 2;
    n = ir_packet_pack(g_pkt, sizeof(g_pkt), IR_PKT_NODE_PATH, 0u, (const uint8_t *)&path, sizeof(path));
    check_all_bitflips("NODE_PATH", g_pkt, n);

    n = svg_interpreter_build_frame_commit_packet(g_pkt, sizeof(g_pkt));
    check_all_bitflips("FRAME_COMMIT", g_pkt, n);

    uint8_t ir[64];
    for (size_t i = 0; i < sizeof(ir); ++i) ir[i] = (uint8_t)rnd();
    n = svg_interpreter_build_scene_packet(g_pkt, sizeof(g_pkt), ir, sizeof(ir));
    check_all_bitflips("SCENE_FULL", g_pkt, n);

    section_end("P3. Every single-bit error in header+payload rejected without state change");
}

/* ---------------------------------------------------------------------------
 * P4. Random packet/render sequences (valid + corrupted), checking the
 *     invariants of spec/renderer_protocol.qnt on the real C state.
 *     Scenes are tagged by their first payload byte (rendering them may fail;
 *     only protocol state is checked). Node overrides carry the id of the scene
 *     they were addressed to in the matrix ty field.
 * ------------------------------------------------------------------------- */
static uint8_t slot_scene(uint8_t s) {
    return g_rend.ir_slot_len[s] ? g_rend.ir_slots[s][0] : 0u;
}

static void prop_model_replay(void) {
    section_begin();
    for (unsigned run = 0; run < 2000u * g_scale; ++run) {
        svg_renderer_init(&g_rend, g_fb, 32, 32);
        svg_renderer_attach_ir_buffers(&g_rend, g_slot_a, g_slot_b, sizeof(g_slot_a));
        uint8_t sent = 0;
        bool committed[256] = { true }; /* scene 0 == empty slot */
        for (int step = 0; step < 30; ++step) {
            unsigned kind = rnd() % 5u;
            if (kind == 4) {
                (void)svg_renderer_render_active(&g_rend, 0);
            } else {
                size_t n = 0;
                bool corrupt = (rnd() % 5u) == 0u;
                if (kind == 0 && sent < 255) {
                    uint8_t ir[8] = { (uint8_t)(sent + 1) };
                    n = svg_interpreter_build_scene_packet(g_pkt, sizeof(g_pkt), ir, sizeof(ir));
                } else if (kind == 1) {
                    n = svg_interpreter_build_frame_commit_packet(g_pkt, sizeof(g_pkt));
                } else {
                    ir_matrix2d_t m = { Q16_16_ONE, 0, 0, Q16_16_ONE, 0, (q16_16_t)sent };
                    n = svg_interpreter_build_node_xform_packet(g_pkt, sizeof(g_pkt), (uint16_t)(1u + rnd() % 3u), &m);
                }
                if (n == 0) continue;
                if (corrupt) g_pkt[rnd() % n] ^= (uint8_t)(1u + rnd() % 255u);
                bool ok = svg_renderer_apply_packet(&g_rend, g_pkt, n);
                CHECK(ok != corrupt, "corrupt=%d but apply=%d", corrupt, ok);
                if (ok && kind == 0) sent++;
                if (ok && kind == 1) committed[sent] = true;
            }

            uint8_t act = g_rend.active_slot, back = (uint8_t)(1u - act);
            CHECK(committed[slot_scene(act)], "displayedIsCommitted: shown=%u", slot_scene(act));
            CHECK(!g_rend.pending_swap || slot_scene(back) == sent, "pendingHoldsLatest: staged=%u sent=%u", slot_scene(back), sent);
            CHECK(!g_rend.commit_requested || g_rend.pending_swap, "requestedImpliesPending");
            CHECK(g_rend.pending_swap || slot_scene(act) == sent, "idleShowsLatest: shown=%u sent=%u", slot_scene(act), sent);
            for (uint8_t s = 0; s < 2; ++s) {
                const svg_render_node_table_t *t = &g_rend.node_tables[s];
                for (uint16_t nid = 1; nid <= 3; ++nid) {
                    CHECK(!t->xform_override[nid] || (uint8_t)t->xforms[nid].ty == slot_scene(s),
                          "slotOverridesMatch: slot %u node %u addressed to scene %d but slot holds %u",
                          s, nid, (int)t->xforms[nid].ty, slot_scene(s));
                }
            }
            if (g_failures != g_section_base) {
                fprintf(stderr, "       (run %u step %d)\n", run, step);
                goto done;
            }
        }
    }
done:
    section_end("P4. Quint invariants hold on C state over random packet/render sequences");
}

/* ---------------------------------------------------------------------------
 * P5. Regressions for the counterexamples Quint found in protocol v2.
 * ------------------------------------------------------------------------- */
static int g_lock_depth = 0, g_lock_calls = 0;
static void test_lock(void *arg)   { (void)arg; CHECK(g_lock_depth == 0, "lock re-entered"); g_lock_depth++; g_lock_calls++; }
static void test_unlock(void *arg) { (void)arg; CHECK(g_lock_depth == 1, "unlock without lock"); g_lock_depth--; }

static bool send_scene(uint8_t tag) {
    uint8_t ir[8] = { tag };
    size_t n = svg_interpreter_build_scene_packet(g_pkt, sizeof(g_pkt), ir, sizeof(ir));
    return svg_renderer_apply_packet(&g_rend, g_pkt, n);
}
static bool send_commit(void) {
    size_t n = svg_interpreter_build_frame_commit_packet(g_pkt, sizeof(g_pkt));
    return svg_renderer_apply_packet(&g_rend, g_pkt, n);
}
static bool send_xform(uint16_t nid, q16_16_t tx) {
    ir_matrix2d_t m = { Q16_16_ONE, 0, 0, Q16_16_ONE, tx, 0 };
    size_t n = svg_interpreter_build_node_xform_packet(g_pkt, sizeof(g_pkt), nid, &m);
    return svg_renderer_apply_packet(&g_rend, g_pkt, n);
}

static void regress_quint_counterexamples(void) {
    static uint8_t snapshot[sizeof(g_slot_a)];
    static svg_render_node_table_t nt_snapshot;
    section_begin();

    /* noTornRead (v2 trace: renderBegin, SCENE_FULL, COMMIT, SCENE_FULL).
       Once render_active has picked slot S, no packet sequence may write slot S. */
    svg_renderer_init(&g_rend, g_fb, 32, 32);
    svg_renderer_attach_ir_buffers(&g_rend, g_slot_a, g_slot_b, sizeof(g_slot_a));
    svg_renderer_set_lock(&g_rend, test_lock, test_unlock, NULL);
    CHECK(send_scene(1) && send_commit(), "setup");
    (void)svg_renderer_render_active(&g_rend, 0); /* frame-boundary swap: S = scene 1 */
    uint8_t S = g_rend.active_slot;
    memcpy(snapshot, g_rend.ir_slots[S], sizeof(snapshot));
    memcpy(&nt_snapshot, &g_rend.node_tables[S], sizeof(nt_snapshot));
    /* ...the lock-free render of S is still "in progress" from here on... */
    CHECK(send_scene(2) && send_commit() && send_scene(3) && send_xform(1, 7), "packets");
    CHECK(g_rend.active_slot == S, "active slot changed outside render_active");
    CHECK(memcmp(snapshot, g_rend.ir_slots[S], sizeof(snapshot)) == 0, "slot being rendered was overwritten");
    CHECK(memcmp(&nt_snapshot, &g_rend.node_tables[S], sizeof(nt_snapshot)) == 0, "override table being rendered was modified");
    /* Scene 3 superseded the committed scene 2 before display: the COMMIT is cancelled. */
    CHECK(!g_rend.commit_requested && g_rend.pending_swap, "superseded commit must be cancelled");
    CHECK(g_lock_depth == 0 && g_lock_calls > 0, "lock hooks unbalanced or unused");
    svg_renderer_set_lock(&g_rend, NULL, NULL, NULL);

    /* noStaleOverride: node 1 of scene A must not animate node 1 of scene B. */
    svg_renderer_init(&g_rend, g_fb, 32, 32);
    svg_renderer_attach_ir_buffers(&g_rend, g_slot_a, g_slot_b, sizeof(g_slot_a));
    CHECK(send_scene(1) && send_commit(), "setup A");
    (void)svg_renderer_render_active(&g_rend, 0);
    CHECK(send_xform(1, 123), "xform A");
    CHECK(g_rend.node_tables[g_rend.active_slot].xform_override[1], "xform A applied to displayed scene");
    CHECK(send_scene(2), "scene B");
    /* XFORM sent before COMMIT is addressed to B and must not touch displayed A. */
    CHECK(send_xform(2, 456), "xform B");
    CHECK(!g_rend.node_tables[g_rend.active_slot].xform_override[2], "pre-COMMIT xform leaked into displayed scene");
    CHECK(send_commit(), "commit B");
    (void)svg_renderer_render_active(&g_rend, 0);
    const svg_render_node_table_t *nb = &g_rend.node_tables[g_rend.active_slot];
    CHECK(!nb->xform_override[1], "stale override from scene A leaked into scene B");
    CHECK(nb->xform_override[2] && nb->xforms[2].tx == 456, "pre-staged xform for scene B lost");

    section_end("P5. Regressions: torn slot read, stale / pre-COMMIT node override leakage");
}


/* =========================================================================
 * P6. ストリーミング COBS 受信器 (ir_cobs_rx_feed): 任意チャンク分割・連続フレーム・オーバーフロー再同期
 * ========================================================================= */
typedef struct {
    const uint8_t *expected;
    size_t         expected_len;
    unsigned       count;
    bool           matched;
} stream_rx_expect_t;

static void on_stream_frame(const uint8_t *frame_buf, size_t frame_len, void *user_arg) {
    stream_rx_expect_t *ex = (stream_rx_expect_t *)user_arg;
    uint8_t dec[140];
    size_t n = ir_cobs_decode(frame_buf, frame_len, dec, sizeof(dec));
    ex->count++;
    if (n == ex->expected_len && memcmp(dec, ex->expected, ex->expected_len) == 0) {
        ex->matched = true;
    }
}

static void prop_cobs_streaming_rx(void) {
    section_begin();
    const unsigned iters = 200u * g_scale;

    uint8_t raw[128], enc[140], rx_buf[140];
    ir_cobs_rx_t rx;
    ir_cobs_rx_init(&rx, rx_buf, sizeof(rx_buf));

    for (unsigned t = 0; t < iters; ++t) {
        size_t len = (size_t)(rnd() % 96u) + 1u;
        for (size_t i = 0; i < len; ++i) raw[i] = (uint8_t)rnd();

        size_t enc_len = ir_cobs_encode(raw, len, enc, sizeof(enc));
        CHECK(enc_len > 0u, "encode failed");

        uint8_t stream[160];
        size_t slen = 0;
        size_t lead_zeros = (size_t)(rnd() % 3u);
        for (size_t z = 0; z < lead_zeros; ++z) stream[slen++] = 0x00u;
        memcpy(stream + slen, enc, enc_len);
        slen += enc_len;

        stream_rx_expect_t ex = { raw, len, 0u, false };
        size_t pos = 0;
        while (pos < slen) {
            size_t chunk = (size_t)(rnd() % 7u) + 1u;
            if (pos + chunk > slen) chunk = slen - pos;
            (void)ir_cobs_rx_feed(&rx, stream + pos, chunk, on_stream_frame, &ex);
            pos += chunk;
        }
        CHECK(ex.count == 1u && ex.matched, "streaming decode mismatch (count=%u)", ex.count);
    }

    /* オーバーフロー後の 0x00 再同期検証: 過大フレームの直後に正常フレームが復号できること */
    uint8_t small_rx_buf[16];
    ir_cobs_rx_init(&rx, small_rx_buf, sizeof(small_rx_buf));
    uint8_t garbage[32];
    memset(garbage, 0x55, 31);
    garbage[31] = 0x00u;
    stream_rx_expect_t ex_drop = { NULL, 0u, 0u, false };
    size_t got = ir_cobs_rx_feed(&rx, garbage, sizeof(garbage), on_stream_frame, &ex_drop);
    CHECK(got == 0u && ex_drop.count == 0u && rx.overflow_drops == 1u,
          "overflow drop not recorded (got=%zu drops=%u)", got, rx.overflow_drops);

    uint8_t ok_raw[5] = { 1, 0, 2, 0, 3 };
    size_t ok_enc_len = ir_cobs_encode(ok_raw, sizeof(ok_raw), enc, sizeof(enc));
    stream_rx_expect_t ex_ok = { ok_raw, sizeof(ok_raw), 0u, false };
    got = ir_cobs_rx_feed(&rx, enc, ok_enc_len, on_stream_frame, &ex_ok);
    CHECK(got == 1u && ex_ok.count == 1u && ex_ok.matched, "failed to resync after overflow");

    section_end("P6. Streaming COBS RX: arbitrary chunking, leading delimiters & overflow resync");
}

/* ============================================================================
 * P7. 形・破線のアニメーションを含む IR を壊しても、描画は範囲外に書かず有限の手間で終わる。
 *     混合係数・破線位相も任意の値を流し込む。
 * ========================================================================= */
static bool apply_anim_packet(const uint8_t *pkt, size_t len, void *arg) {
    return svg_renderer_apply_packet((svg_renderer_ctx_t *)arg, pkt, len);
}

static void prop_mutated_path_animation_ir(void) {
    static uint8_t ir[4096], mut[4096];
    static uint16_t fb[32 * 32 + 64];
    static svg_anim_timeline_t tl;
    static const char svg[] =
        "<svg viewBox='0 0 32 32'><path d='M2 2 C8 30 20 30 30 4 A6 6 0 0 1 4 20 Z' fill='#0F0' stroke='#FFF' stroke-dasharray='3 2 1'>"
        "<animate attributeName='d' values='M2 2 C8 30 20 30 30 4 A6 6 0 0 1 4 20 Z;M4 2 C8 0 20 0 30 14 A9 6 0 1 1 4 20 Z;M9 2 C8 30 20 30 3 4 A6 6 0 0 0 4 2 Z' dur='1s'/>"
        "<animate attributeName='stroke-dashoffset' to='12' dur='1s'/></path>"
        "<line x1='0' y1='0' x2='9' y2='30' stroke='#F00' stroke-dasharray='1'><animate attributeName='x2' to='30' dur='1s'/></line></svg>";
    section_begin();
    svg_interpreter_ctx_t ic;
    svg_interpreter_init(&ic, ir, sizeof(ir));
    svg_interpreter_set_anim_timeline(&ic, &tl);
    CHECK(svg_interpreter_compile_svg(&ic, svg, sizeof(svg) - 1u), "compile failed");
    CHECK(tl.track_count == 3u && tl.dropped_tracks == 0u, "tracks=%u dropped=%u", (unsigned)tl.track_count, (unsigned)tl.dropped_tracks);

    for (unsigned t = 0; t < 3000u * g_scale && g_failures == g_section_base; ++t) {
        size_t len = ic.out_len;
        memcpy(mut, ir, len);
        unsigned hits = rnd() % 4u;
        for (unsigned i = 0; i < hits; ++i) mut[rnd() % len] = (uint8_t)rnd();
        if ((rnd() % 8u) == 0u) len = 1u + rnd() % (uint32_t)len;
        for (size_t i = 0; i < 64u; ++i) fb[32u * 32u + i] = 0xA5A5u;
        svg_renderer_init(&g_rend, fb, 32, 32);
        svg_renderer_attach_ir_buffers(&g_rend, g_slot_a, g_slot_b, sizeof(g_slot_a));
        svg_renderer_set_antialias(&g_rend, (t & 1u) != 0u);
        size_t n = svg_interpreter_build_scene_packet(g_pkt, sizeof(g_pkt), mut, len);
        if (n == 0u) continue;
        (void)svg_renderer_apply_packet(&g_rend, g_pkt, n);
        (void)send_commit();
        (void)svg_anim_step(&tl, (float)(rnd() % 1200u), true, true, g_pkt, sizeof(g_pkt), apply_anim_packet, &g_rend);
        if (t % 3u == 0u) {
            ir_node_path_payload_t pp;
            for (size_t i = 0; i < sizeof(pp); ++i) ((uint8_t *)&pp)[i] = (uint8_t)rnd();
            pp.node_id = (uint16_t)(1u + rnd() % 2u);
            pp.term_count = (uint8_t)(rnd() % (IR_MORPH_MAX_TERMS + 2u));
            n = ir_packet_pack(g_pkt, sizeof(g_pkt), IR_PKT_NODE_PATH, 0u, (const uint8_t *)&pp, sizeof(pp));
            bool ok = svg_renderer_apply_packet(&g_rend, g_pkt, n);
            CHECK(ok || pp.term_count > IR_MORPH_MAX_TERMS, "valid NODE_PATH refused (terms=%u)", pp.term_count);
        }
        (void)svg_renderer_render_active(&g_rend, 0u);
        svg_rect_t ch;
        static uint32_t shapes[SVG_RENDER_SHAPE_MIN_BYTES / 4u];
        CHECK(svg_renderer_set_shape_memory(&g_rend, shapes, sizeof(shapes)), "shape memory refused");
        for (unsigned k = 0u; k < 4u; ++k) { /* 見つからない、2 度目、作る、使う */
            (void)svg_renderer_render_changes(&g_rend, 0u, &ch);
            svg_renderer_invalidate(&g_rend);
        }
        for (size_t i = 0; i < 64u; ++i) CHECK(fb[32u * 32u + i] == 0xA5A5u, "wrote past the framebuffer (t=%u)", t);
    }
    section_end("P7. Mutated shape/dash animation IR renders in bounds and terminates");
}

/* ============================================================================
 * P8. 不透明度のまとめ掛け・ぼかし・影・ゆがみ・マスクをでたらめに重ねて動かしても、
 *     帯に分けた絵、動いた所だけ描き直した絵が、全体を描いた絵と 1 画素も違わない。
 * ========================================================================== */
#define FX_W 96
#define FX_H 80
static char   g_svg[16384];
static size_t g_svg_len;
static void put(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(g_svg + g_svg_len, sizeof(g_svg) - g_svg_len, fmt, ap);
    va_end(ap);
    if (n > 0 && g_svg_len + (size_t)n < sizeof(g_svg)) g_svg_len += (size_t)n;
}

static unsigned g_masks; /* 外側にあるマスクの数 (描けるのは 2 枚まで) */
static void put_effect_attrs(void) {
    if (rnd() % 3u == 0u) put(" opacity='.%u'", 1u + rnd() % 9u);
    if (rnd() % 3u == 0u) put(" filter='url(#f%u)'", rnd() % 9u);
    if (rnd() % 8u == 0u) put(" filter='drop-shadow(%upx 2px %upx #306)'", rnd() % 5u, rnd() % 4u);
    if (rnd() % 8u == 0u && g_masks < 2u) {
        put(" mask='url(#m)'");
        g_masks++;
    }
    if (rnd() % 8u == 0u) put(" clip-path='url(#c)'");
    if (rnd() % 4u == 0u) put(" transform='rotate(%u 48 40) scale(.%u)'", rnd() % 360u, 5u + rnd() % 5u);
}

static void put_motion(void) {
    switch (rnd() % 6u) {
        case 0: put("<animateTransform attributeName='transform' type='translate' values='0 0;%u %u;0 0' dur='%us'/>", rnd() % 30u, rnd() % 30u, 1u + rnd() % 3u); break;
        case 1: put("<animate attributeName='opacity' values='1;.%u;1' dur='%us'/>", rnd() % 10u, 1u + rnd() % 3u); break;
        case 3: put("<animate attributeName='stroke-dashoffset' values='0;6;3' calcMode='discrete' dur='1s'/>"); break;
        case 2: put("<animate attributeName='fill' values='#f00;#0%x0;#f00' dur='1s'/>", rnd() % 16u); break;
        default: break;
    }
}

static void put_shape(void) {
    const unsigned x = rnd() % 80u, y = rnd() % 64u, s = 4u + rnd() % 30u;
    const char *const paint[6] = { "fill='#e42'", "fill='#29f' stroke='#fff' stroke-width='3'", "fill='none' stroke='#fc2' stroke-width='4' stroke-linecap='round'",
                                   "fill='none' stroke='#2fc' stroke-width='5' stroke-linecap='round' stroke-linejoin='round'", "fill='#a4f' fill-rule='evenodd' stroke='url(#g)' stroke-width='3'",
                                   "fill='url(#g)'" };
    const char *const tag[3] = { "rect", "circle", "path" };
    const unsigned k = rnd() % 3u;
    put("<%s %s", tag[k], paint[rnd() % 6u]);
    if (rnd() % 4u == 0u) put(" stroke-dasharray='%u 3'", 2u + rnd() % 6u);
    if (k == 0u) put(" x='%u' y='%u' width='%u' height='%u'", x, y, s, 4u + rnd() % 30u);
    else if (k == 1u) put(" cx='%u' cy='%u' r='%u'", x, y, s / 2u);
    else put(" d='M%u %uQ%u %u %u %uL%u %u'", x, y, rnd() % 96u, rnd() % 80u, rnd() % 96u, rnd() % 80u, x, y + s);
    put_effect_attrs();
    put(">");
    put_motion();
    put("</%s>", tag[k]);
}

static void put_tree(unsigned depth) {
    const unsigned n = 1u + rnd() % 3u;
    for (unsigned i = 0u; i < n; ++i) {
        const unsigned outer = g_masks;
        if (depth > 0u && rnd() % 2u == 0u) {
            put("<g");
            put_effect_attrs();
            put(">");
            put_motion();
            put_tree(depth - 1u);
            put("</g>");
        } else {
            put_shape();
        }
        g_masks = outer;
    }
}

static void make_fx_svg(void) {
    g_svg_len = 0u;
    const bool moves = rnd() % 2u == 0u;
    const unsigned s = rnd() % 8u, f = 2u + rnd() % 8u;
    put("<svg viewBox='0 0 %u %u'><defs>", FX_W, FX_H);
    put("<linearGradient id='g' color-interpolation='%s'><stop stop-color='#f80'/><stop offset='1' stop-color='#08f' stop-opacity='.5'/></linearGradient>",
        (rnd() & 1u) ? "linearRGB" : "sRGB");
    put("<mask id='m'><circle cx='48' cy='40' r='34' fill='#fff'%s>%s</circle></mask><clipPath id='c'><circle cx='48' cy='40' r='36'/></clipPath>",
        (rnd() & 1u) ? " filter='url(#f0)'" : "",
        (rnd() % 4u == 0u) ? "<animateTransform attributeName='transform' type='translate' values='0 0;20 9;0 0' dur='2s'/>" : "");
    put("<filter id='f0'><feGaussianBlur stdDeviation='%u.%u'>", s, rnd() % 10u);
    if (moves) put("<animate attributeName='stdDeviation' values='0;%u;0' dur='1s'/>", 1u + rnd() % 9u);
    put("</feGaussianBlur></filter>");
    put("<filter id='f1'><feGaussianBlur stdDeviation='%u %u' result='b'/><feMerge><feMergeNode in='b'/><feMergeNode in='SourceGraphic'/></feMerge></filter>", rnd() % 4u, rnd() % 9u);
    put("<filter id='f2' x='-50%%' y='-50%%' width='200%%' height='200%%'><feDropShadow dx='%u' dy='4' stdDeviation='%u' flood-color='#40f' flood-opacity='.7'>", rnd() % 9u, rnd() % 5u);
    if (moves) put("<animate attributeName='dx' values='0;9;0' dur='1s'/>");
    put("</feDropShadow></filter>");
    put("<filter id='f3'><feTurbulence type='%s' baseFrequency='.0%u' numOctaves='%u' seed='%u'>", (rnd() & 1u) ? "fractalNoise" : "turbulence", f, 1u + rnd() % 3u, rnd() % 50u);
    if (moves) put("<animate attributeName='seed' values='0;1;2;3' calcMode='discrete' dur='1s'/>");
    put("</feTurbulence><feDisplacementMap in='SourceGraphic' scale='%u' xChannelSelector='R' yChannelSelector='G'/></filter>", rnd() % 20u);
    put("<filter id='f4' filterUnits='userSpaceOnUse' x='10' y='10' width='60' height='50'><feFlood flood-color='#0a4' flood-opacity='.5' result='k'/><feBlend in='SourceGraphic' in2='k'/></filter>");
    put("<filter id='f5' color-interpolation-filters='sRGB'><feOffset dx='5' dy='-3'/><feGaussianBlur stdDeviation='1'/><feColorMatrix values='0 0 0 0 1 0 0 0 0 .8 0 0 0 0 0 0 0 0 1.5 0'/></filter>");
    put("<filter id='f6'><feMorphology radius='1'/></filter>");
    /* ゆがみを何枚も重ねる。残しておける乱数表の数 (SVG_RENDER_NOISE_TABLES) を超える */
    put("<filter id='f7'>");
    for (uint32_t i = 0u; i < 4u; ++i) put("<feTurbulence baseFrequency='.04' seed='%u' result='n%u'/><feDisplacementMap in='SourceGraphic' in2='n%u' scale='%u' result='w%u'/>", 60u + i, i, i, 4u + 3u * i, i);
    put("<feMerge><feMergeNode in='w0'/><feMergeNode in='w1'/><feMergeNode in='w2'/><feMergeNode in='w3'/></feMerge></filter>");
    put("</defs><rect width='96' height='80' fill='#123'/>");
    put_tree(3u);
    put("</svg>");
}

static bool apply_to_both(const uint8_t *pkt, size_t len, void *arg) {
    svg_renderer_ctx_t *const *two = (svg_renderer_ctx_t *const *)arg;
    const bool a = svg_renderer_apply_packet(two[0], pkt, len), b = svg_renderer_apply_packet(two[1], pkt, len);
    CHECK(a && b, "animation packet refused");
    return a && b;
}

static void prop_effects_match_in_parts(void) {
    static uint8_t ir[32768], slot[4][32768], pkt[33000];
    static uint16_t fb_ref[FX_W * FX_H], fb_inc[FX_W * FX_H], fb_band[FX_W * FX_H];
    static svg_renderer_ctx_t ref, inc;
    static svg_anim_timeline_t tl;
    static svg_interpreter_ctx_t ic;
    static uint8_t mem[2][160 * 1024];
    static uint16_t still[FX_W * FX_H + (FX_W / 16u) * FX_H / 2u]; /* 動かない部分の絵 */
    static svg_render_scratch_t other;
    svg_renderer_ctx_t *both[2] = { &ref, &inc };
    section_begin();
    unsigned with_fx = 0u, partial = 0u, kept = 0u, copied = 0u, shaped = 0u;
    for (unsigned t = 0u; t < 400u * g_scale && g_failures == g_section_base; ++t) {
        const uint32_t seed = g_rng;
        make_fx_svg();
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_interpreter_set_anim_timeline(&ic, &tl);
        CHECK(svg_interpreter_compile_svg(&ic, g_svg, g_svg_len), "compile failed: %s", g_svg);
        svg_renderer_init(&ref, fb_ref, FX_W, FX_H);
        svg_renderer_init(&inc, fb_inc, FX_W, FX_H);
        svg_renderer_attach_ir_buffers(&ref, slot[0], slot[1], sizeof(slot[0]));
        svg_renderer_attach_ir_buffers(&inc, slot[2], slot[3], sizeof(slot[0]));
        const size_t bytes = (t % 8u == 7u) ? 6000u : sizeof(mem[0]); /* 足りないときも同じ絵になる */
        for (int k = 0; k < 2; ++k) {
            svg_renderer_set_antialias(both[k], t % 5u != 0u);
            svg_renderer_set_dither(both[k], t % 3u != 0u);
            svg_renderer_set_filter_memory(both[k], mem[k], bytes, NULL);
        }
        static uint32_t shapes[SVG_RENDER_SHAPE_MIN_BYTES / 4u];
        if (t % 3u != 1u) CHECK(svg_renderer_set_shape_memory(&inc, shapes, sizeof(shapes)), "shape memory refused");
        if (t % 4u != 0u) CHECK(svg_renderer_set_still_memory(&inc, still, sizeof(still)), "still memory refused");
        const unsigned steps = (t % 4u == 1u) ? 20u : 5u; /* 長く動かすと、止まった所が途中で動かない部分に入る */
        uint32_t still_end = 0u;
        size_t n = svg_interpreter_build_scene_packet(pkt, sizeof(pkt), ir, ic.out_len);
        CHECK(n && apply_to_both(pkt, n, both), "scene packet refused");
        n = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_FRAME_COMMIT, 0u, NULL, 0u);
        (void)apply_to_both(pkt, n, both);
        for (unsigned step = 0u; step < steps && g_failures == g_section_base; ++step) {
            (void)svg_anim_step(&tl, (float)(step * 170u), step == 0u, true, pkt, sizeof(pkt), apply_to_both, both);
            CHECK(svg_renderer_render_active(&ref, 0u), "render failed seed=0x%08X\n%s", (unsigned)seed, g_svg);
            svg_rect_t rects[6];
            size_t count = 0u;
            CHECK(svg_renderer_begin_changes(&inc, 0u, rects, 6u, &count), "begin_changes failed seed=0x%08X\n%s", (unsigned)seed, g_svg);
            if (inc.still_end > 0u && count > 0u) {
                if (inc.still_end == still_end) copied++;
                else kept++;
            }
            still_end = inc.still_end;
            for (size_t k = count; k-- > 0u;) {
                for (uint16_t y = 0u; y < rects[k].h; y = (uint16_t)(y + 23u)) {
                    const svg_rect_t r = { rects[k].x, (uint16_t)(rects[k].y + y), rects[k].w, (uint16_t)((rects[k].h < y + 23) ? rects[k].h - y : 23) };
                    const uint16_t cut = (t % 4u == 2u && r.w > 7u) ? 7u : 0u; /* 取っておく絵の升目の途中で分ける */
                    const svg_rect_t a = { r.x, r.y, cut, r.h }, b = { (uint16_t)(r.x + cut), r.y, (uint16_t)(r.w - cut), r.h };
                    CHECK(svg_renderer_render_rect(&inc, (y & 1u) ? &other : NULL, a) &&
                          svg_renderer_render_rect(&inc, (y & 1u) ? &other : NULL, b), "render_rect failed");
                }
            }
            if (step > 0u && count > 0u) partial++;
            unsigned bad = 0u, at = 0u;
            for (unsigned i = 0u; i < FX_W * FX_H; ++i) if (fb_ref[i] != fb_inc[i]) { if (!bad++) at = i; }
            CHECK(bad == 0u, "t=%u step=%u: changes differ in %u px, first (%u,%u) seed=0x%08X\n%s",
                  t, step, bad, at % FX_W, at / FX_W, (unsigned)seed, g_svg);
        }
        if (ref.filter_count > 0u) with_fx++;
        if (t % 3u != 1u) shaped += shapes[1]; /* 取っておいた形の数 */
        /* 帯ごとに描いた静止画 */
        svg_renderer_init(&ref, fb_ref, FX_W, FX_H);
        svg_renderer_set_filter_memory(&ref, mem[0], bytes, NULL);
        svg_renderer_set_antialias(&ref, true);
        bool ok = svg_renderer_render_ir(&ref, ir, ic.out_len, 0u);
        for (uint16_t y = 0u; y < FX_H; y = (uint16_t)(y + 10u)) {
            ok = svg_renderer_render_ir_band(&ref, ir, ic.out_len, fb_band + y * FX_W, y, 10u, FX_W, 0u) && ok;
        }
        CHECK(ok && memcmp(fb_band, fb_ref, sizeof(fb_ref)) == 0, "bands differ seed=0x%08X\n%s", (unsigned)seed, g_svg);

        /* 壊した IR でも、範囲の外に書かずに終わる (書けば隣の変数が壊れて、次の回で違いになる) */
        for (unsigned k = 0u; k < 8u; ++k) {
            static uint8_t mut[32768];
            memcpy(mut, ir, ic.out_len);
            for (unsigned h = 1u + rnd() % 3u; h > 0u; --h) mut[rnd() % ic.out_len] = (uint8_t)rnd();
            (void)svg_renderer_render_ir(&ref, mut, ic.out_len, 0u);
        }
    }
    CHECK(kept > 40u && copied > 100u, "too few frames that keep (%u) or copy (%u) the still part", kept, copied);
    CHECK(shaped > 200u, "too few kept shapes (%u)", shaped);
    CHECK(with_fx > 100u && partial > 100u, "too few scenes with filters (%u) or motion (%u)", with_fx, partial);
    section_end("P8. Opacity groups, filters and masks: bands and changed regions match the full picture");
}

int main(int argc, char **argv) {
    if (argc > 1) g_rng = (uint32_t)strtoul(argv[1], NULL, 0);
    if (argc > 2) g_scale = (unsigned)strtoul(argv[2], NULL, 0);
    if (g_rng == 0) g_rng = 0x2545F491u;
    if (g_scale == 0) g_scale = 1;
    const uint32_t seed = g_rng;
    printf("=== Property / fuzz tests (seed=0x%08X scale=%u) ===\n", (unsigned)seed, g_scale);
    prop_cobs_roundtrip();
    prop_cobs_decode_bounded();
    prop_single_bit_errors_rejected();
    prop_model_replay();
    regress_quint_counterexamples();
    prop_cobs_streaming_rx();
    prop_mutated_path_animation_ir();
    prop_effects_match_in_parts();
    if (g_failures) {
        printf("=== %d PROPERTY FAILURE(S) — reproduce: %s 0x%08X %u ===\n", g_failures, argv[0], (unsigned)seed, g_scale);
        return 1;
    }
    printf("=== ALL PROPERTIES HOLD ===\n");
    return 0;
}
