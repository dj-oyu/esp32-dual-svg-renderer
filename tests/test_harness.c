#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
#include <math.h>
#include <time.h>

#include "ir_spec.h"
#include "ir_framing.h"
#include "interpreter.h"
#include "renderer.h"

/* =========================================================================
 * リンカレベル ゼロヒープ・オラクル (-Wl,--wrap=malloc/calloc/realloc)
 * 描画フェーズ中のヒープ確保を物理的に0回へ強制する (公理4)
 * ========================================================================= */
extern void *__real_malloc(size_t size);
extern void *__real_calloc(size_t nmemb, size_t size);
extern void *__real_realloc(void *ptr, size_t size);

static size_t g_heap_alloc_count = 0;
static bool   g_forbid_heap = false;

void *__wrap_malloc(size_t size) {
    if (g_forbid_heap) {
        fprintf(stderr, "[ORACLE FAIL] malloc(%zu) called during zero-heap render phase!\n", size);
        abort();
    }
    g_heap_alloc_count++;
    return __real_malloc(size);
}

void *__wrap_calloc(size_t nmemb, size_t size) {
    if (g_forbid_heap) {
        fprintf(stderr, "[ORACLE FAIL] calloc(%zu, %zu) called during zero-heap render phase!\n", nmemb, size);
        abort();
    }
    g_heap_alloc_count++;
    return __real_calloc(nmemb, size);
}

void *__wrap_realloc(void *ptr, size_t size) {
    if (g_forbid_heap) {
        fprintf(stderr, "[ORACLE FAIL] realloc(%zu) called during zero-heap render phase!\n", size);
        abort();
    }
    g_heap_alloc_count++;
    return __real_realloc(ptr, size);
}

/* =========================================================================
 * 静的メモリプール (ESP32 SRAM/PSRAM 配置を模擬)
 * ========================================================================= */
static uint16_t g_fb_128[128 * 128];
static uint16_t g_fb_320[320 * 240];
static uint16_t g_fb_800[800 * 480];

static uint8_t  g_ir_buf[IR_MAX_BUFFER_BYTES];
static uint8_t  g_slot_a[IR_MAX_BUFFER_BYTES];
static uint8_t  g_slot_b[IR_MAX_BUFFER_BYTES];
static uint8_t  g_pkt_buf[IR_MAX_BUFFER_BYTES + 64];
static uint8_t  g_cobs_buf[IR_MAX_BUFFER_BYTES + 512];
static uint8_t  g_scratch_buf[IR_MAX_BUFFER_BYTES + 64];

static svg_renderer_ctx_t g_rend;

static void dump_rgb565_ppm(const char *path, const uint16_t *fb, uint16_t w, uint16_t h) {
    FILE *fp = fopen(path, "wb");
    if (!fp) return;
    fprintf(fp, "P6\n%u %u\n255\n", w, h);
    for (size_t i = 0; i < (size_t)w * (size_t)h; ++i) {
        uint16_t p = fb[i];
        uint8_t rgb[3];
        rgb[0] = (uint8_t)(((p >> 11) & 0x1Fu) * 255u / 31u);
        rgb[1] = (uint8_t)(((p >> 5)  & 0x3Fu) * 255u / 63u);
        rgb[2] = (uint8_t)((p & 0x1Fu) * 255u / 31u);
        fwrite(rgb, 1, 3, fp);
    }
    fclose(fp);
}

static void rgb565_to_rgb888(uint16_t p, uint8_t *r, uint8_t *g, uint8_t *b) {
    *r = (uint8_t)(((p >> 11) & 0x1Fu) * 255u / 31u);
    *g = (uint8_t)(((p >> 5)  & 0x3Fu) * 255u / 63u);
    *b = (uint8_t)((p & 0x1Fu) * 255u / 31u);
}

static void test_protocol_and_framing(void) {
    assert(sizeof(ir_packet_header_t) == 16);
    assert(sizeof(ir_node_xform_payload_t) == 28);
    assert(sizeof(ir_node_style_payload_t) == 16);

    /* CRC32 既知テストベクタ ("123456789" -> 0xCBF43926) */
    const uint8_t tv[] = "123456789";
    assert(ir_crc32(tv, 9) == 0xCBF43926u);

    /* COBS 0x00 混在 + 260バイト連続非ゼロのラウンドトリップ */
    uint8_t raw[300];
    for (size_t i = 0; i < sizeof(raw); ++i) {
        raw[i] = (i == 0 || i == 10 || i == 299) ? 0x00u : (uint8_t)((i % 250) + 1);
    }
    uint8_t enc[320], dec[320];
    size_t enc_len = ir_cobs_encode(raw, sizeof(raw), enc, sizeof(enc));
    assert(enc_len > sizeof(raw) && enc[enc_len - 1] == 0x00u);
    for (size_t i = 0; i < enc_len - 1; ++i) {
        assert(enc[i] != 0x00u);
    }
    size_t dec_len = ir_cobs_decode(enc, enc_len, dec, sizeof(dec));
    assert(dec_len == sizeof(raw));
    assert(memcmp(raw, dec, sizeof(raw)) == 0);

    /* 1ビット破損パケットのCRC32拒否テスト */
    svg_renderer_init(&g_rend, g_fb_128, 128, 128);
    ir_matrix2d_t m = { Q16_16_ONE, 0, 0, Q16_16_ONE, FLOAT_TO_Q16_16(10.0f), 0 };
    size_t pkt_len = svg_interpreter_build_node_xform_packet(g_pkt_buf, sizeof(g_pkt_buf), 1, &m);
    assert(pkt_len == 44);
    g_pkt_buf[20] ^= 0x01u; /* ペイロード1ビット反転 */
    assert(!svg_renderer_apply_packet(&g_rend, g_pkt_buf, pkt_len));

    printf("[PASS] 1. Protocol layout, IEEE CRC32, COBS round-trip & corruption rejection.\n");
}

static void test_double_buffering(void) {
    svg_interpreter_ctx_t interp;
    svg_renderer_init(&g_rend, g_fb_128, 128, 128);
    svg_renderer_attach_ir_buffers(&g_rend, g_slot_a, g_slot_b, sizeof(g_slot_a));

    /* Scene A: 赤い矩形 */
    const char *svg_a = "<svg viewBox=\"0 0 100 100\"><rect x=\"10\" y=\"10\" width=\"80\" height=\"80\" fill=\"#FF0000\"/></svg>";
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, svg_a, strlen(svg_a)));
    size_t pkt_len = svg_interpreter_build_scene_packet(g_pkt_buf, sizeof(g_pkt_buf), g_ir_buf, interp.out_len);
    assert(svg_renderer_apply_packet(&g_rend, g_pkt_buf, pkt_len));
    size_t commit_len = svg_interpreter_build_frame_commit_packet(g_pkt_buf, sizeof(g_pkt_buf));
    assert(svg_renderer_apply_packet(&g_rend, g_pkt_buf, commit_len));

    g_forbid_heap = true;
    assert(svg_renderer_render_active(&g_rend, 0x0000u));
    g_forbid_heap = false;
    assert(g_fb_128[64 * 128 + 64] == 0xF800u); /* Red */

    /* Scene B (緑) を裏バッファへ送信するが、まだ COMMIT しない */
    const char *svg_b = "<svg viewBox=\"0 0 100 100\"><rect x=\"10\" y=\"10\" width=\"80\" height=\"80\" fill=\"#00FF00\"/></svg>";
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, svg_b, strlen(svg_b)));
    pkt_len = svg_interpreter_build_scene_packet(g_pkt_buf, sizeof(g_pkt_buf), g_ir_buf, interp.out_len);
    assert(svg_renderer_apply_packet(&g_rend, g_pkt_buf, pkt_len));

    /* COMMIT前は表バッファ(赤)が破壊されずに維持される */
    g_forbid_heap = true;
    assert(svg_renderer_render_active(&g_rend, 0x0000u));
    g_forbid_heap = false;
    assert(g_fb_128[64 * 128 + 64] == 0xF800u);

    /* COMMIT後に表裏切替わり緑になる */
    commit_len = svg_interpreter_build_frame_commit_packet(g_pkt_buf, sizeof(g_pkt_buf));
    assert(svg_renderer_apply_packet(&g_rend, g_pkt_buf, commit_len));
    g_forbid_heap = true;
    assert(svg_renderer_render_active(&g_rend, 0x0000u));
    g_forbid_heap = false;
    assert(g_fb_128[64 * 128 + 64] == 0x07E0u); /* Green */

    printf("[PASS] 2. A/B double buffering isolation & atomic FRAME_COMMIT.\n");
}

static void test_svg_primitives_rules_alpha_stroke(void) {
    svg_interpreter_ctx_t interp;
    svg_renderer_init(&g_rend, g_fb_128, 128, 128);

    /* Even-Odd 穴あき矩形 + 半透明アルファ合成 + ストローク + 楕円弧(A) + 二次ベジェ(Q) */
    const char *svg =
        "<svg viewBox=\"0 0 128 128\">"
        "  <path fill=\"#FF0000\" fill-rule=\"evenodd\" "
        "        d=\"M10 10 H70 V70 H10 Z M25 25 H55 V55 H25 Z\"/>"
        "  <rect x=\"40\" y=\"10\" width=\"40\" height=\"20\" fill=\"rgba(0,0,255,0.5)\"/>"
        "  <line x1=\"10\" y1=\"100\" x2=\"118\" y2=\"100\" stroke=\"#00FF00\" stroke-width=\"6\"/>"
        "  <path fill=\"#FFFF00\" d=\"M90 30 A15,15 0 1189.9,30 Z\"/>"
        "  <path fill=\"#00FFFF\" d=\"M10 115 Q64 95 118 115 L118 124 L10 124 Z\"/>"
        "</svg>";

    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, svg, strlen(svg)));

    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0x0000u));
    g_forbid_heap = false;

    /* Even-Odd: 外枠 (15, 15) は赤、内側の穴 (40, 40) は背景(黒) */
    assert(g_fb_128[15 * 128 + 15] == 0xF800u);
    assert(g_fb_128[40 * 128 + 40] == 0x0000u);

    /* Alpha blend: (50, 15) は赤の上の50%青 -> R~128, G=0, B~128 */
    uint8_t r, g, b;
    rgb565_to_rgb888(g_fb_128[15 * 128 + 50], &r, &g, &b);
    assert(r >= 100 && r <= 155 && g < 15 && b >= 100 && b <= 155);

    /* Stroke: (64, 100) は緑、(64, 85) は黒 */
    assert(g_fb_128[100 * 128 + 64] == 0x07E0u);
    assert(g_fb_128[85 * 128 + 64]  == 0x0000u);

    /* Elliptical Arc (A) 円中心付近 (90, 45) は黄色 (0xFFE0) */
    assert(g_fb_128[45 * 128 + 90] == 0xFFE0u);

    /* Quadratic Bezier (Q) 領域 (64, 118) はシアン (0x07FF) */
    assert(g_fb_128[118 * 128 + 64] == 0x07FFu);

    printf("[PASS] 3. Even-Odd holes, RGB565 alpha blending, stroke capsules, Arc(A) & Quad(Q).\n");
}

static void test_resolution_independence_and_animation(void) {
    /* AIエージェントが生成するコンパニオン画面風SVG (viewBox 200x120) */
    const char *ai_svg =
        "<svg viewBox=\"0 0 200 120\">"
        "  <rect x=\"0\" y=\"0\" width=\"200\" height=\"120\" fill=\"#0F172A\"/>"
        "  <rect x=\"8\" y=\"8\" width=\"184\" height=\"104\" rx=\"10\" fill=\"#1E293B\" stroke=\"#38BDF8\" stroke-width=\"1.5\"/>"
        "  <!-- ゲージ盤面 -->"
        "  <g transform=\"translate(60, 65)\">"
        "    <circle cx=\"0\" cy=\"0\" r=\"36\" fill=\"#0F172A\" stroke=\"#334155\" stroke-width=\"4\"/>"
        "    <path fill=\"none\" stroke=\"#22C55E\" stroke-width=\"4\" d=\"M-28 16 A32,32 0 0128,-16\"/>"
        "    <path fill=\"none\" stroke=\"#F59E0B\" stroke-width=\"4\" d=\"M28 -16 A32,32 0 0128,16\"/>"
        "  </g>"
        "  <!-- 動的ノード1: メーター針 (ゼロ再コンパイル回転対象) -->"
        "  <g id=\"needle\" transform=\"translate(60, 65)\">"
        "    <polygon points=\"-3,6 3,6 0,-28\" fill=\"#EF4444\"/>"
        "    <circle cx=\"0\" cy=\"0\" r=\"5\" fill=\"#F8FAFC\"/>"
        "  </g>"
        "  <!-- 右側バーグラフ -->"
        "  <g transform=\"translate(115, 24)\">"
        "    <rect x=\"0\"  y=\"38\" width=\"14\" height=\"42\" rx=\"3\" fill=\"#38BDF8\"/>"
        "    <rect x=\"20\" y=\"20\" width=\"14\" height=\"60\" rx=\"3\" fill=\"#818CF8\"/>"
        "    <rect x=\"40\" y=\"8\"  width=\"14\" height=\"72\" rx=\"3\" fill=\"#34D399\"/>"
        "    <rect x=\"60\" y=\"28\" width=\"14\" height=\"52\" rx=\"3\" fill=\"#F472B6\"/>"
        "  </g>"
        "  <!-- 動的ノード2: ステータスランプ (ゼロ再コンパイル色変更対象) -->"
        "  <circle id=\"status_dot\" cx=\"178\" cy=\"22\" r=\"6\" fill=\"#22C55E\"/>"
        "</svg>";

    svg_interpreter_ctx_t interp;
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, ai_svg, strlen(ai_svg)));
    assert(interp.out_len < 4096); /* コンパクトなIR */

    uint16_t needle_id = svg_interpreter_find_node_id(&interp, "needle");
    uint16_t status_id = svg_interpreter_find_node_id(&interp, "status_dot");
    assert(needle_id > 0 && status_id > 0);

    /* 同一バイナリIRを Guition (800x480) へ描画＆ベンチマーク */
    svg_renderer_init(&g_rend, g_fb_800, 800, 480);
    clock_t t0 = clock();
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0x0000u));
    g_forbid_heap = false;
    clock_t t1 = clock();
    double ms_800 = 1000.0 * (double)(t1 - t0) / (double)CLOCKS_PER_SEC;

    /* 800x480 では scale=4.0 -> status_dot(178,22) は (712, 88) で緑系 */
    uint8_t r, g, b;
    rgb565_to_rgb888(g_fb_800[88 * 800 + 712], &r, &g, &b);
    assert(g > 180 && r < 60);

    /* 動的更新: COBS経由で status_dot を赤(#EF4444)に変更、needle を90度回転 */
    size_t st_pkt = svg_interpreter_build_node_style_packet(
        g_pkt_buf, sizeof(g_pkt_buf), status_id, IR_STYLE_MASK_FILL, 0xEF4444FFu, 0u, 0
    );
    size_t cobs_len = ir_cobs_encode(g_pkt_buf, st_pkt, g_cobs_buf, sizeof(g_cobs_buf));
    assert(svg_renderer_apply_cobs_frame(&g_rend, g_cobs_buf, cobs_len, g_scratch_buf, sizeof(g_scratch_buf)));

    /* needle を (60,65) 中心で +45度回転 */
    float rad = 45.0f * 3.14159265f / 180.0f;
    ir_matrix2d_t rot45 = {
        .a = FLOAT_TO_Q16_16(cosf(rad)), .b = FLOAT_TO_Q16_16(sinf(rad)),
        .c = FLOAT_TO_Q16_16(-sinf(rad)), .d = FLOAT_TO_Q16_16(cosf(rad)),
        .tx = FLOAT_TO_Q16_16(60.0f), .ty = FLOAT_TO_Q16_16(65.0f)
    };
    size_t xf_pkt = svg_interpreter_build_node_xform_packet(g_pkt_buf, sizeof(g_pkt_buf), needle_id, &rot45);
    cobs_len = ir_cobs_encode(g_pkt_buf, xf_pkt, g_cobs_buf, sizeof(g_cobs_buf));
    assert(svg_renderer_apply_cobs_frame(&g_rend, g_cobs_buf, cobs_len, g_scratch_buf, sizeof(g_scratch_buf)));

    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0x0000u));
    g_forbid_heap = false;

    /* status_dot(712, 88) が赤に変化していること */
    rgb565_to_rgb888(g_fb_800[88 * 800 + 712], &r, &g, &b);
    assert(r > 200 && g < 100);
    dump_rgb565_ppm("build/preview_800x480.ppm", g_fb_800, 800, 480);

    /* まったく同じバイナリIRを 320x240 (CoreS3 / 小型スレーブ) へ描画 */
    svg_renderer_init(&g_rend, g_fb_320, 320, 240);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0x0000u));
    g_forbid_heap = false;
    /* 320x240 に 200x120 をフィット: scale=1.6, off_x=0, off_y=24 -> status_dot(178,22) は (285, 59) */
    rgb565_to_rgb888(g_fb_320[59 * 320 + 285], &r, &g, &b);
    assert(g > 180 && r < 60);
    dump_rgb565_ppm("build/preview_320x240.ppm", g_fb_320, 320, 240);

    printf("[PASS] 4. Resolution-independent IR (%zu B) rendered at 800x480 (%.2f ms host) & 320x240 + COBS dynamic XFORM/STYLE.\n",
           interp.out_len, ms_800);
}

static void test_malformed_ir_invariants(void) {
    svg_interpreter_ctx_t interp;
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_sample_scene(&interp, 1));

    svg_renderer_init(&g_rend, g_fb_128, 128, 128);

    /* 途中切断されたIRストリームが安全に false を返しクラッシュしないこと */
    g_forbid_heap = true;
    for (size_t cut = 1; cut < interp.out_len; ++cut) {
        /* オペコード境界で綺麗に切れた場合を除き false、いずれにせよクラッシュ禁止 */
        (void)svg_renderer_render_ir(&g_rend, g_ir_buf, cut, 0x0000u);
    }
    /* 未知オペコード拒否 */
    uint8_t bad_op[4] = { 0xFFu, 0x00u, 0x00u, 0x00u };
    assert(!svg_renderer_render_ir(&g_rend, bad_op, sizeof(bad_op), 0x0000u));

    /* ネスト深度超過 (IR_MAX_PATH_DEPTH + 2) の拒否 */
    uint8_t deep_ir[20 * 27];
    size_t pos = 0;
    ir_matrix2d_t idm = { Q16_16_ONE, 0, 0, Q16_16_ONE, 0, 0 };
    for (int i = 0; i < 18; ++i) {
        deep_ir[pos++] = IR_OP_BEGIN_NODE;
        uint16_t nid = (uint16_t)(i + 1);
        memcpy(deep_ir + pos, &nid, 2); pos += 2;
        memcpy(deep_ir + pos, &idm, sizeof(idm)); pos += sizeof(idm);
    }
    assert(!svg_renderer_render_ir(&g_rend, deep_ir, pos, 0x0000u));
    g_forbid_heap = false;

    printf("[PASS] 5. Adversarial/truncated/overflow IR safety invariants verified.\n");
}

int main(void) {
    printf("=== ESP32 Dual-Node SVG Renderer: Laboratory Harness v2 ===\n");
    test_protocol_and_framing();
    test_double_buffering();
    test_svg_primitives_rules_alpha_stroke();
    test_resolution_independence_and_animation();
    test_malformed_ir_invariants();
    printf("=== ALL ORACLE CHECKS PASSED (Zero-Heap Verified!) ===\n");
    return 0;
}
