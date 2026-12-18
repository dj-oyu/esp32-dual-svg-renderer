#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
#include <math.h>
#include <time.h>

#include "ir_spec.h"
#include "ir_framing.h"
#include "interpreter.h"
#include "svg_ttf_provider.h"
#include "renderer.h"
#include "renderer_pie.h"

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
    assert(sizeof(ir_node_style_payload_t) == 20);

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


/* テスト用グリフプロバイダ: 任意文字を矩形輪郭 + 固定送り幅で供給 (Issue #4 検証用) */
static bool test_box_glyph_provider(
    uint32_t codepoint,
    float font_size,
    const svg_glyph_sink_t *sink,
    void *sink_ctx,
    float *out_advance,
    void *user_arg
) {
    int *call_count = (int *)user_arg;
    if (call_count && sink != NULL) (*call_count)++;
    if (out_advance) *out_advance = font_size * 0.6f;
    if (!sink || codepoint == ' ') return true;
    float w = font_size * 0.45f;
    float h = font_size * 0.75f;
    float x0 = font_size * 0.05f;
    /* SVG 座標系: ベースライン y=0、文字本体は y in [-h, 0] */
    if (!sink->move_to(sink_ctx, x0, -h)) return false;
    if (!sink->line_to(sink_ctx, x0 + w, -h)) return false;
    if (!sink->line_to(sink_ctx, x0 + w, 0.0f)) return false;
    if (!sink->line_to(sink_ctx, x0, 0.0f)) return false;
    return sink->close_path(sink_ctx);
}

static size_t count_non_bg(const uint16_t *fb, size_t n, uint16_t bg) {
    size_t c = 0;
    for (size_t i = 0; i < n; ++i) {
        if (fb[i] != bg) c++;
    }
    return c;
}

static void test_issues_2_3_4_regressions(void) {
    svg_interpreter_ctx_t interp;

    /* Issue #2: <defs> / <clipPath> / <symbol> / display="none" 内の図形は描かれない */
    const char *svg_defs =
        "<svg viewBox=\"0 0 320 240\">"
        "  <defs><rect id=\"a\" x=\"100\" y=\"50\" width=\"100\" height=\"100\" fill=\"blue\"/></defs>"
        "  <clipPath id=\"c\"><rect x=\"10\" y=\"10\" width=\"100\" height=\"100\"/></clipPath>"
        "  <mask id=\"m\"><circle cx=\"50\" cy=\"50\" r=\"40\" fill=\"white\"/></mask>"
        "  <symbol id=\"s\"><rect x=\"0\" y=\"0\" width=\"80\" height=\"80\" fill=\"green\"/></symbol>"
        "  <rect x=\"20\" y=\"20\" width=\"50\" height=\"50\" fill=\"red\" display=\"none\"/>"
        "  <rect x=\"20\" y=\"20\" width=\"50\" height=\"50\" fill=\"red\" visibility=\"hidden\"/>"
        "</svg>";
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, svg_defs, strlen(svg_defs)));
    svg_renderer_init(&g_rend, g_fb_320, 320, 240);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0xFFFFu));
    g_forbid_heap = false;
    assert(count_non_bg(g_fb_320, 320u * 240u, 0xFFFFu) == 0u);

    /* Issue #3: url(#g) グラデーション代表色解決 + url(#none) フォールバック色 + 後方 <defs> */
    const char *svg_grad =
        "<svg viewBox=\"0 0 320 240\">"
        "  <defs>"
        "    <linearGradient id=\"g\">"
        "      <stop offset=\"0\" stop-color=\"red\"/>"
        "      <stop offset=\"1\" stop-color=\"yellow\"/>"
        "    </linearGradient>"
        "  </defs>"
        "  <rect x=\"10\" y=\"20\" width=\"80\" height=\"80\" fill=\"url(#g)\"/>"
        "  <rect x=\"110\" y=\"20\" width=\"80\" height=\"80\" fill=\"url(#none) red\"/>"
        "  <rect x=\"210\" y=\"20\" width=\"80\" height=\"80\" fill=\"url(#late)\"/>"
        "  <defs>"
        "    <radialGradient id=\"late\"><stop offset=\"0\" stop-color=\"#00FF00\"/></radialGradient>"
        "  </defs>"
        "</svg>";
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, svg_grad, strlen(svg_grad)));
    svg_renderer_init(&g_rend, g_fb_320, 320, 240);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0xFFFFu));
    g_forbid_heap = false;

    uint8_t r, g, b;
    /* url(#g): red(255,0,0) + yellow(255,255,0) -> orange (~255,127,0), NOT black */
    rgb565_to_rgb888(g_fb_320[60 * 320 + 50], &r, &g, &b);
    assert(r > 220 && g > 90 && g < 170 && b < 20);
    /* url(#none) red -> red */
    rgb565_to_rgb888(g_fb_320[60 * 320 + 150], &r, &g, &b);
    assert(r > 220 && g < 20 && b < 20);
    /* forward-referenced url(#late) -> green */
    rgb565_to_rgb888(g_fb_320[60 * 320 + 250], &r, &g, &b);
    assert(g > 220 && r < 20 && b < 20);

    /* Issue #4: <text>, <tspan>, text-anchor="middle", UTF-8 (330Ω) */
    const char *svg_text =
        "<svg viewBox=\"0 0 320 240\">"
        "  <text x=\"20\" y=\"120\" font-size=\"40\" fill=\"black\">GND</text>"
        "  <text x=\"160\" y=\"200\" font-size=\"30\" text-anchor=\"middle\" fill=\"#0000FF\">330<tspan>\xCE\xA9</tspan></text>"
        "</svg>";
    int glyph_calls = 0;
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    svg_interpreter_set_glyph_provider(&interp, test_box_glyph_provider, &glyph_calls);
    assert(svg_interpreter_compile_svg(&interp, svg_text, strlen(svg_text)));
    assert(glyph_calls == 6); /* G,N,D,3,0,Ω (2つ目の'3'は Issue #14 REPLAY_PATH キャッシュヒット) */

    svg_renderer_init(&g_rend, g_fb_320, 320, 240);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0xFFFFu));
    g_forbid_heap = false;
    assert(count_non_bg(g_fb_320, 320u * 240u, 0xFFFFu) > 500u);
    /* text-anchor="middle" は <tspan> まで含めた 4 文字 (72px) の真ん中を x=160 に置く:
     * 左から 3 文字目の箱は x=161.5..175、4 文字目は 179.5..193 */
    rgb565_to_rgb888(g_fb_320[188 * 320 + 168], &r, &g, &b);
    assert(b > 200 && r < 30);
    rgb565_to_rgb888(g_fb_320[188 * 320 + 186], &r, &g, &b);
    assert(b > 200 && r < 30);

    /* svg_ttf_open の破損データ拒否とゼロヒープ性 */
    svg_ttf_font_t bad_font;
    uint8_t junk[16] = {0};
    assert(!svg_ttf_open(&bad_font, junk, sizeof(junk)));

    printf("[PASS] 6. Issues #2 (defs/clipPath), #3 (url gradients & fallback), #4 (<text>/<tspan>/UTF-8) verified.\n");
}

static void test_issue_5_antialias_and_bands(void) {
    svg_interpreter_ctx_t interp;
    const char *svg_circle =
        "<svg viewBox=\"0 0 320 240\">"
        "  <circle cx=\"160\" cy=\"120\" r=\"80\" fill=\"black\"/>"
        "</svg>";
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, svg_circle, strlen(svg_circle)));

    /* AA OFF: 白(0xFFFF)と黒(0x0000)の2色のみ */
    svg_renderer_init(&g_rend, g_fb_320, 320, 240);
    svg_renderer_set_antialias(&g_rend, false);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0xFFFFu));
    g_forbid_heap = false;
    size_t mid_off = 0;
    for (size_t i = 0; i < 320u * 240u; ++i) {
        if (g_fb_320[i] != 0xFFFFu && g_fb_320[i] != 0x0000u) mid_off++;
    }
    assert(mid_off == 0u);

    /* AA ON: 縁に中間階調が生成され、中心は黒・四隅は白 */
    svg_renderer_set_antialias(&g_rend, true);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0xFFFFu));
    g_forbid_heap = false;
    size_t mid_on = 0;
    for (size_t i = 0; i < 320u * 240u; ++i) {
        if (g_fb_320[i] != 0xFFFFu && g_fb_320[i] != 0x0000u) mid_on++;
    }
    assert(mid_on > 200u);
    assert(g_fb_320[120 * 320 + 160] == 0x0000u);
    assert(g_fb_320[0] == 0xFFFFu);

    /* 帯（バンド）描画 (320x10 x 24帯) がフルフレーム描画と AA ON でもビット単位完全一致 */
    static uint16_t band_fb[320 * 10];
    for (uint16_t by = 0; by < 240; by += 10) {
        g_forbid_heap = true;
        assert(svg_renderer_render_ir_band(&g_rend, g_ir_buf, interp.out_len, band_fb, by, 10, 320, 0xFFFFu));
        g_forbid_heap = false;
        assert(memcmp(band_fb, g_fb_320 + (size_t)by * 320u, sizeof(band_fb)) == 0);
    }

    /* RGB565 バイトスワップ出力がネイティブの bswap16 と完全一致 */
    static uint16_t swapped_fb[320 * 240];
    svg_renderer_ctx_t swap_rend;
    svg_renderer_init(&swap_rend, swapped_fb, 320, 240);
    svg_renderer_set_antialias(&swap_rend, true);
    svg_renderer_set_byte_swap(&swap_rend, true);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&swap_rend, g_ir_buf, interp.out_len, 0xFFFFu));
    g_forbid_heap = false;
    for (size_t i = 0; i < 320u * 240u; ++i) {
        uint16_t exp = (uint16_t)((g_fb_320[i] >> 8) | (g_fb_320[i] << 8));
        assert(swapped_fb[i] == exp);
    }

    /* 半透明ストロークのジョイント重複ブレンド防止 & AA 縁フェザリング検証 */
    const char *svg_stroke_aa =
        "<svg viewBox=\"0 0 128 128\">"
        "  <polyline points=\"20,64 64,64 64,20\" fill=\"none\" stroke=\"#00000080\" stroke-width=\"12\"/>"
        "</svg>";
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, svg_stroke_aa, strlen(svg_stroke_aa)));
    svg_renderer_init(&g_rend, g_fb_128, 128, 128);
    svg_renderer_set_antialias(&g_rend, true);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0xFFFFu));
    g_forbid_heap = false;
    /* ジョイント中心 (64,64) と直線部内部 (40,64) が同一濃度（二重ブレンドなし） */
    assert(g_fb_128[64 * 128 + 64] == g_fb_128[64 * 128 + 40]);
    /* 縁 (40,58) は背景白より暗く内部より明るい中間階調 */
    assert(g_fb_128[58 * 128 + 40] != 0xFFFFu);

    printf("[PASS] 7. Issue #5 analytic AA (fill & stroke, %zu edge px), 320x10 band equivalence & RGB565 byte-swap verified.\n",
           mid_on);
}

static uint16_t ref_blend_rgb565_native(uint16_t dst, uint8_t sr, uint8_t sg, uint8_t sb, uint8_t sa) {
    if (sa == 0u) return dst;
    if (sa == 255u) {
        return (uint16_t)((((uint32_t)sr & 0xF8u) << 8) | (((uint32_t)sg & 0xFCu) << 3) | ((uint32_t)sb >> 3));
    }
    uint32_t dr = ((dst >> 11) & 0x1Fu) * 255u / 31u;
    uint32_t dg = ((dst >> 5)  & 0x3Fu) * 255u / 63u;
    uint32_t db = (dst & 0x1Fu) * 255u / 31u;
    uint32_t inv = 255u - sa;
    uint32_t or_ = ((uint32_t)sr * sa + dr * inv + 127u) / 255u;
    uint32_t og  = ((uint32_t)sg * sa + dg * inv + 127u) / 255u;
    uint32_t ob  = ((uint32_t)sb * sa + db * inv + 127u) / 255u;
    return (uint16_t)(((or_ & 0xF8u) << 8) | ((og & 0xFCu) << 3) | (ob >> 3));
}

static void test_pie_simd_kernels(void) {
    /* 1. PIE 固定小数点演算 (SAR=11, 16847/8290, 2パスQACC>>8) のビット完全一致検証 */
    uint32_t prng = 0x12345678u;
    const uint8_t edge_alphas[] = { 0u, 1u, 2u, 127u, 128u, 253u, 254u, 255u };
    for (size_t ai = 0; ai < sizeof(edge_alphas); ++ai) {
        uint8_t sa = edge_alphas[ai];
        for (uint32_t c = 0; c < 64u; ++c) {
            uint16_t dst = (uint16_t)(((c & 31u) << 11) | (c << 5) | (c & 31u));
            uint8_t sr = (uint8_t)(c * 4u);
            uint8_t sg = (uint8_t)(255u - c * 4u);
            uint8_t sb = (uint8_t)((c * 7u) & 0xFFu);
            uint16_t got = svg_pie_blend_pixel_exact_math(dst, sr, sg, sb, sa);
            uint16_t exp = ref_blend_rgb565_native(dst, sr, sg, sb, sa);
            assert(got == exp);
        }
    }
    for (size_t i = 0; i < 50000u; ++i) {
        prng = prng * 1664525u + 1013904223u;
        uint16_t dst = (uint16_t)(prng >> 16);
        prng = prng * 1664525u + 1013904223u;
        uint8_t sr = (uint8_t)(prng >> 24);
        uint8_t sg = (uint8_t)(prng >> 16);
        uint8_t sb = (uint8_t)(prng >> 8);
        uint8_t sa = (uint8_t)(prng & 0xFFu);
        assert(svg_pie_blend_pixel_exact_math(dst, sr, sg, sb, sa) ==
               ref_blend_rgb565_native(dst, sr, sg, sb, sa));
    }

    /* 2. fill / blend_const / blend_alpha: 全アラインメント・短長スパン・swap ON/OFF・ゼロヒープ検証 */
    static uint16_t SVG_PIE_ALIGN16 dst_buf[128];
    static uint16_t ref_buf[128];
    static uint8_t  SVG_PIE_ALIGN16 alpha_buf[128];

    g_forbid_heap = true;
    for (size_t off = 0; off < 8u; ++off) {
        for (size_t len = 0; len <= 35u; len += (len < 10u ? 1u : 7u)) {
            /* fill_u16 */
            memset(dst_buf, 0xAA, sizeof(dst_buf));
            svg_pie_fill_u16(dst_buf + off, len, 0x5A3Cu);
            for (size_t i = 0; i < off; ++i) assert(dst_buf[i] == 0xAAAAu);
            for (size_t i = 0; i < len; ++i) assert(dst_buf[off + i] == 0x5A3Cu);
            assert(dst_buf[off + len] == 0xAAAAu);

            /* blend_const_rgb565 & blend_alpha_rgb565 (native & swap) */
            for (int sw = 0; sw < 2; ++sw) {
                bool swap = (sw != 0);
                for (size_t i = 0; i < 128u; ++i) {
                    dst_buf[i] = (uint16_t)((i * 7919u + off * 131u) & 0xFFFFu);
                    ref_buf[i] = dst_buf[i];
                    alpha_buf[i] = (i % 9u == 0u) ? 0u : ((i % 9u == 1u) ? 255u : (uint8_t)((i * 37u) & 0xFFu));
                }
                uint32_t rgba = 0x38BDF89Au;
                svg_pie_blend_const_rgb565(dst_buf + off, len, rgba, swap);
                for (size_t i = 0; i < len; ++i) {
                    uint16_t d = ref_buf[off + i];
                    if (swap) d = (uint16_t)((d >> 8) | (d << 8));
                    uint16_t e = ref_blend_rgb565_native(d, 0x38u, 0xBDu, 0xF8u, 0x9Au);
                    if (swap) e = (uint16_t)((e >> 8) | (e << 8));
                    assert(dst_buf[off + i] == e);
                }

                /* blend_alpha with both aligned and unaligned alpha offsets */
                size_t aoff = (off + 3u) & 7u;
                for (size_t i = 0; i < 128u; ++i) {
                    dst_buf[i] = (uint16_t)((i * 4253u + 17u) & 0xFFFFu);
                    ref_buf[i] = dst_buf[i];
                }
                svg_pie_blend_alpha_rgb565(dst_buf + off, alpha_buf + aoff, len, 0xEF444400u, swap);
                for (size_t i = 0; i < len; ++i) {
                    uint16_t d = ref_buf[off + i];
                    uint8_t a = alpha_buf[aoff + i];
                    if (swap) d = (uint16_t)((d >> 8) | (d << 8));
                    uint16_t e = ref_blend_rgb565_native(d, 0xEFu, 0x44u, 0x44u, a);
                    if (swap) e = (uint16_t)((e >> 8) | (e << 8));
                    assert(dst_buf[off + i] == e);
                }
            }
        }
    }
    g_forbid_heap = false;

    printf("[PASS] 8. ESP32-S3 PIE SIMD kernels (exact fixed-point math, alignment, swap & zero-heap) verified.\n");
}

static void test_fast_svg_scanner_edge_cases(void) {
    svg_interpreter_ctx_t interp;
    /* コメント内 '>'、属性値内 '>'、大文字混在 LINEARGRADIENT、指数表記・小数・負数・px 単位 */
    const char *svg_edge =
        "<svg viewBox=\"0 0 100 100\">"
        "  <!-- comment with > and -- inside -->"
        "  <rect data-note=\"a>b\" x=\"1.0e+1px\" y=\"10.0\" width=\"8.0e1\" height=\"80\" fill=\"url(#G1)\"/>"
        "  <defs>"
        "    <LINEARGRADIENT id=\"G1\">"
        "      <stop offset=\"0\" stop-color=\"#00FF00\"/>"
        "      <stop offset=\"1\" stop-color=\"#00FF00\"/>"
        "    </LINEARGRADIENT>"
        "  </defs>"
        "  <path fill=\"#FF0000\" d=\"M2.5e1,25.0 L75,25 L75,75 L25,75 Z\"/>"
        "</svg>";

    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, svg_edge, strlen(svg_edge)));

    svg_renderer_init(&g_rend, g_fb_128, 128, 128);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0x0000u));
    g_forbid_heap = false;

    /* 外側矩形 (20, 20) は url(#G1) の緑、内側パス (64, 64) は赤 */
    uint8_t r, g, b;
    rgb565_to_rgb888(g_fb_128[20 * 128 + 20], &r, &g, &b);
    assert(g > 200 && r < 20 && b < 20);
    rgb565_to_rgb888(g_fb_128[64 * 128 + 64], &r, &g, &b);
    assert(r > 200 && g < 20 && b < 20);

    printf("[PASS] 9. Fast SVG scanner (BMH gradient bypass, comment/quote '>' & integer float parser) verified.\n");
}

static void test_issue_16_hsl_colors(void) {
    svg_interpreter_ctx_t interp_hsl, interp_hex;
    static uint8_t ir_hsl[4096], ir_hex[4096];

    /* 1. hsl(120,80%,60%) == #47EB47, hsla(240,100%,50%,0.5) == #0000FF80, 負の角度 hsl(-120,100%,50%) == #0000FF */
    const char *svg_hsl =
        "<svg viewBox=\"0 0 100 100\">"
        "  <rect x=\"0\" y=\"0\" width=\"50\" height=\"50\" fill=\"hsl(120,80%,60%)\"/>"
        "  <rect x=\"50\" y=\"0\" width=\"50\" height=\"50\" fill=\"hsla(240, 100%, 50%, 0.5)\"/>"
        "  <rect x=\"0\" y=\"50\" width=\"50\" height=\"50\" fill=\"hsl(-120deg 100% 50% / 100%)\"/>"
        "</svg>";
    const char *svg_hex =
        "<svg viewBox=\"0 0 100 100\">"
        "  <rect x=\"0\" y=\"0\" width=\"50\" height=\"50\" fill=\"#47EB47\"/>"
        "  <rect x=\"50\" y=\"0\" width=\"50\" height=\"50\" fill=\"#0000FF80\"/>"
        "  <rect x=\"0\" y=\"50\" width=\"50\" height=\"50\" fill=\"#0000FF\"/>"
        "</svg>";

    svg_interpreter_init(&interp_hsl, ir_hsl, sizeof(ir_hsl));
    svg_interpreter_init(&interp_hex, ir_hex, sizeof(ir_hex));
    assert(svg_interpreter_compile_svg(&interp_hsl, svg_hsl, strlen(svg_hsl)));
    assert(svg_interpreter_compile_svg(&interp_hex, svg_hex, strlen(svg_hex)));
    assert(interp_hsl.out_len == interp_hex.out_len);
    assert(memcmp(ir_hsl, ir_hex, interp_hsl.out_len) == 0);

    /* 2. 不正な色指定は黒にせず親の色 (#FF0000) を引き継ぐ */
    const char *svg_bad_color =
        "<svg viewBox=\"0 0 100 100\">"
        "  <g fill=\"#FF0000\">"
        "    <rect x=\"0\" y=\"0\" width=\"100\" height=\"100\" fill=\"hsl(120,80,60)\"/>"
        "  </g>"
        "</svg>";
    svg_interpreter_init(&interp_hsl, ir_hsl, sizeof(ir_hsl));
    assert(svg_interpreter_compile_svg(&interp_hsl, svg_bad_color, strlen(svg_bad_color)));
    svg_renderer_init(&g_rend, g_fb_128, 128, 128);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, ir_hsl, interp_hsl.out_len, 0x0000u));
    g_forbid_heap = false;
    assert(g_fb_128[64 * 128 + 64] == 0xF800u); /* Red inherited */

    printf("[PASS] 10. Issue #16 hsl()/hsla() IR equivalence with #rrggbb & invalid-color inheritance verified.\n");
}

static void test_issues_7_8_9_13_renderer_optimizations(void) {
    svg_interpreter_ctx_t interp;

    /* 1. Issue #7: オフスクリーン左右クリップ + Even-Odd AA + 全画面半透明ブレンド (#9) + 帯描画完全一致 */
    const char *svg_clip_aa =
        "<svg viewBox=\"0 0 320 240\">"
        "  <rect x=\"0\" y=\"0\" width=\"320\" height=\"240\" fill=\"#112233\"/>"
        "  <rect x=\"0\" y=\"0\" width=\"320\" height=\"240\" fill=\"#FF8800\" fill-opacity=\"0.5\"/>"
        "  <circle cx=\"-10\" cy=\"120\" r=\"40\" fill=\"#00FF00\"/>"
        "  <circle cx=\"330\" cy=\"120\" r=\"40\" fill=\"#0000FF\"/>"
        "  <circle cx=\"-100\" cy=\"120\" r=\"20\" fill=\"#FFFFFF\"/>"
        "  <circle cx=\"420\" cy=\"120\" r=\"20\" fill=\"#FFFFFF\"/>"
        "  <path fill=\"#FFFF00\" fill-rule=\"evenodd\" d=\"M100 60 H220 V180 H100 Z M130 90 H190 V150 H130 Z\"/>"
        "</svg>";
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, svg_clip_aa, strlen(svg_clip_aa)));

    svg_renderer_init(&g_rend, g_fb_320, 320, 240);
    svg_renderer_set_antialias(&g_rend, true);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0x0000u));
    g_forbid_heap = false;

    /* 左端クリップ円 (5, 120) は緑、右端クリップ円 (315, 120) は青 */
    uint8_t r, g, b;
    rgb565_to_rgb888(g_fb_320[120 * 320 + 5], &r, &g, &b);
    assert(g > 200 && r < 20 && b < 20);
    rgb565_to_rgb888(g_fb_320[120 * 320 + 315], &r, &g, &b);
    assert(b > 200 && r < 20 && g < 20);
    /* Even-Odd ドーナツの外輪 (110, 120) は黄、中央穴 (160, 120) は背景ブレンド色と一致 */
    rgb565_to_rgb888(g_fb_320[120 * 320 + 110], &r, &g, &b);
    assert(r > 200 && g > 200 && b < 20);
    assert(g_fb_320[120 * 320 + 160] == g_fb_320[10 * 320 + 10]);

    /* 帯描画 (320x10) とフルフレームがビット完全一致 */
    static uint16_t band_fb[320 * 10];
    for (uint16_t by = 0; by < 240; by += 10) {
        g_forbid_heap = true;
        assert(svg_renderer_render_ir_band(&g_rend, g_ir_buf, interp.out_len, band_fb, by, 10, 320, 0x0000u));
        g_forbid_heap = false;
        assert(memcmp(band_fb, g_fb_320 + (size_t)by * 320u, sizeof(band_fb)) == 0);
    }

    /* 2. Issue #8: 対角・水平・垂直ストローク (AA OFF/ON, 不透明/半透明) */
    const char *svg_diag =
        "<svg viewBox=\"0 0 128 128\">"
        "  <path d=\"M10 10 L118 118 M10 118 L118 10 M10 64 H118 M64 10 V118\" "
        "        fill=\"none\" stroke=\"#FF0000\" stroke-width=\"4\"/>"
        "</svg>";
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, svg_diag, strlen(svg_diag)));
    for (int aa = 0; aa < 2; ++aa) {
        svg_renderer_init(&g_rend, g_fb_128, 128, 128);
        svg_renderer_set_antialias(&g_rend, aa != 0);
        g_forbid_heap = true;
        assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0x0000u));
        g_forbid_heap = false;
        assert(g_fb_128[64 * 128 + 64] == 0xF800u);
        assert(g_fb_128[30 * 128 + 30] == 0xF800u);
        assert(g_fb_128[30 * 128 + 98] == 0xF800u);
        assert(g_fb_128[10 * 128 + 64] == 0xF800u);
        assert(g_fb_128[64 * 128 + 10] == 0xF800u);
        assert(g_fb_128[20 * 128 + 100] == 0x0000u);
    }

    /* 3. Issue #13: 400辺スターポリゴン AET (AA OFF/ON, ゼロヒープ & 帯描画一致) */
    static char star_svg[16384];
    size_t pos = (size_t)snprintf(star_svg, sizeof(star_svg),
        "<svg viewBox=\"0 0 128 128\"><polygon fill=\"#00FF00\" points=\"");
    for (int i = 0; i < 400; ++i) {
        double ang = (double)i * (6.283185307179586 / 400.0);
        double rad = (i & 1) ? 24.0 : 54.0;
        double px = 64.0 + rad * cos(ang);
        double py = 64.0 + rad * sin(ang);
        pos += (size_t)snprintf(star_svg + pos, sizeof(star_svg) - pos, "%.2f,%.2f ", px, py);
    }
    pos += (size_t)snprintf(star_svg + pos, sizeof(star_svg) - pos, "\"/></svg>");
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, star_svg, pos));
    for (int aa = 0; aa < 2; ++aa) {
        svg_renderer_init(&g_rend, g_fb_128, 128, 128);
        svg_renderer_set_antialias(&g_rend, aa != 0);
        g_forbid_heap = true;
        assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0x0000u));
        g_forbid_heap = false;
        assert(g_fb_128[64 * 128 + 64] == 0x07E0u);
        assert(g_fb_128[2 * 128 + 2] == 0x0000u);
    }

    printf("[PASS] 11. Issues #7/#8/#9/#13 (AA X-clamp+flat-run, capsule X-bounds, div-free blend, AET 400-edge star) verified.\n");
}

static void test_issues_11_12_bg_skip_and_band_cache(void) {
    svg_interpreter_ctx_t interp;
    static uint16_t band_fb[320 * 10];

    /* 1. Issue #11: viewBox 余白ありは clear_color を省かない */
    const char *svg_letterbox =
        "<svg viewBox=\"0 0 100 100\"><rect width=\"100\" height=\"100\" fill=\"#00FF00\"/></svg>";
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, svg_letterbox, strlen(svg_letterbox)));
    svg_renderer_init(&g_rend, g_fb_320, 320, 240);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0xF800u));
    g_forbid_heap = false;
    assert(g_fb_320[120 * 320 + 5]   == 0xF800u); /* 左余白: clear_color (赤) */
    assert(g_fb_320[120 * 320 + 160] == 0x07E0u); /* 中央: 緑 */
    assert(g_fb_320[120 * 320 + 315] == 0xF800u); /* 右余白: clear_color (赤) */

    /* 2. Issue #11: 半透明背景は clear_color とブレンドされる */
    const char *svg_translucent_bg =
        "<svg viewBox=\"0 0 320 240\"><rect width=\"320\" height=\"240\" fill=\"#0000FF\" fill-opacity=\"0.5\"/></svg>";
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, svg_translucent_bg, strlen(svg_translucent_bg)));
    svg_renderer_init(&g_rend, g_fb_320, 320, 240);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0xFFFFu));
    g_forbid_heap = false;
    assert(g_fb_320[0] != 0x001Fu && g_fb_320[0] != 0xFFFFu);

    /* 3. Issue #11 + #12: ノード付き背景を NODE_XFORM でずらした際に余白と帯キャッシュ無効化が正しい */
    const char *svg_node_bg =
        "<svg viewBox=\"0 0 320 240\">"
        "  <g id=\"bg\"><rect width=\"320\" height=\"240\" fill=\"#00FF00\"/></g>"
        "  <g id=\"dot\"><circle cx=\"160\" cy=\"30\" r=\"15\" fill=\"#FF0000\"/></g>"
        "</svg>";
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, svg_node_bg, strlen(svg_node_bg)));
    uint16_t bg_id  = svg_interpreter_find_node_id(&interp, "bg");
    uint16_t dot_id = svg_interpreter_find_node_id(&interp, "dot");
    assert(bg_id > 0 && dot_id > 0);

    static uint8_t slot_a[8192], slot_b[8192], pkt[8400];
    svg_renderer_init(&g_rend, g_fb_320, 320, 240);
    svg_renderer_attach_ir_buffers(&g_rend, slot_a, slot_b, sizeof(slot_a));
    size_t plen = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_SCENE_FULL, 1, g_ir_buf, interp.out_len);
    assert(plen > 0 && svg_renderer_apply_packet(&g_rend, pkt, plen));
    plen = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_FRAME_COMMIT, 2, NULL, 0);
    assert(plen > 0 && svg_renderer_apply_packet(&g_rend, pkt, plen));

    /* まず帯描画して band_cache を構築 */
    for (uint16_t by = 0; by < 240; by += 10) {
        g_forbid_heap = true;
        assert(svg_renderer_render_active_band(&g_rend, band_fb, by, 10, 320, 0x001Fu));
        g_forbid_heap = false;
    }

    /* bg を右に +50px、dot を下に +150px 移動 -> キャッシュ無効化 + 左余白 clear_color (青) 確認 */
    ir_node_xform_payload_t xf_bg = { bg_id, 0, { Q16_16_ONE, 0, 0, Q16_16_ONE, FLOAT_TO_Q16_16(50.0f), 0 } };
    plen = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_NODE_XFORM, 3, (const uint8_t *)&xf_bg, sizeof(xf_bg));
    assert(plen > 0 && svg_renderer_apply_packet(&g_rend, pkt, plen));
    ir_node_xform_payload_t xf_dot = { dot_id, 0, { Q16_16_ONE, 0, 0, Q16_16_ONE, 0, FLOAT_TO_Q16_16(150.0f) } };
    plen = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_NODE_XFORM, 4, (const uint8_t *)&xf_dot, sizeof(xf_dot));
    assert(plen > 0 && svg_renderer_apply_packet(&g_rend, pkt, plen));

    g_forbid_heap = true;
    assert(svg_renderer_render_active(&g_rend, 0x001Fu));
    g_forbid_heap = false;
    assert(g_fb_320[120 * 320 + 10]  == 0x001Fu); /* 左余白: clear_color (青) */
    assert(g_fb_320[180 * 320 + 160] == 0xF800u); /* 移動後の dot: 赤 */

    /* 帯描画 (320x10 x 24) が移動後もフルフレームとビット完全一致 */
    for (uint16_t by = 0; by < 240; by += 10) {
        g_forbid_heap = true;
        assert(svg_renderer_render_active_band(&g_rend, band_fb, by, 10, 320, 0x001Fu));
        g_forbid_heap = false;
        assert(memcmp(band_fb, g_fb_320 + (size_t)by * 320u, sizeof(band_fb)) == 0);
    }

    /* 4. Issue #11 + #12: 全画面静的背景 + 多数の円/ストローク (AA=0/1) で帯描画が完全一致 */
    static char multi_svg[16384];
    size_t pos = (size_t)snprintf(multi_svg, sizeof(multi_svg),
        "<svg viewBox=\"0 0 320 240\"><rect width=\"320\" height=\"240\" fill=\"#112233\"/>");
    for (int i = 0; i < 64; ++i) {
        int cx = 20 + (i % 8) * 40;
        int cy = 15 + (i / 8) * 30;
        pos += (size_t)snprintf(multi_svg + pos, sizeof(multi_svg) - pos,
            "<circle cx=\"%d\" cy=\"%d\" r=\"10\" fill=\"#%02X%02X80\" stroke=\"#FFFFFF\" stroke-width=\"2\"/>",
            cx, cy, (i * 4) & 255, (255 - i * 3) & 255);
    }
    pos += (size_t)snprintf(multi_svg + pos, sizeof(multi_svg) - pos, "</svg>");
    svg_interpreter_init(&interp, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&interp, multi_svg, pos));
    for (int aa = 0; aa < 2; ++aa) {
        svg_renderer_init(&g_rend, g_fb_320, 320, 240);
        svg_renderer_set_antialias(&g_rend, aa != 0);
        g_forbid_heap = true;
        assert(svg_renderer_render_ir(&g_rend, g_ir_buf, interp.out_len, 0xFFFFu));
        g_forbid_heap = false;
        for (uint16_t by = 0; by < 240; by += 10) {
            g_forbid_heap = true;
            assert(svg_renderer_render_ir_band(&g_rend, g_ir_buf, interp.out_len, band_fb, by, 10, 320, 0xFFFFu));
            g_forbid_heap = false;
            assert(memcmp(band_fb, g_fb_320 + (size_t)by * 320u, sizeof(band_fb)) == 0);
        }
    }

    printf("[PASS] 12. Issues #11/#12 (fullscreen static bg skip, 64-bit fill, band path Y-cache & invalidation) verified.\n");
}

static void test_issues_17_18_dasharray_and_use(void) {
    svg_interpreter_ctx_t interp, interp2;
    static uint8_t ir_a[8192], ir_b[8192];

    /* 1. Issue #17: 直線の stroke-dasharray="14 9" と stroke-dashoffset */
    const char *svg_dash_line =
        "<svg viewBox=\"0 0 200 80\">"
        "  <path d=\"M20 40 H170\" fill=\"none\" stroke=\"#FFFFFF\" stroke-width=\"5\" stroke-dasharray=\"14 9\"/>"
        "</svg>";
    svg_interpreter_init(&interp, ir_a, sizeof(ir_a));
    assert(svg_interpreter_compile_svg(&interp, svg_dash_line, strlen(svg_dash_line)));
    svg_renderer_init(&g_rend, g_fb_320, 200, 80);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, ir_a, interp.out_len, 0x0000u));
    g_forbid_heap = false;
    /* dash 1: [20..34], gap 1: [34..43], dash 2: [43..57], gap 2: [57..66] */
    assert(g_fb_320[40 * 200 + 27] == 0xFFFFu);
    assert(g_fb_320[40 * 200 + 38] == 0x0000u);
    assert(g_fb_320[40 * 200 + 50] == 0xFFFFu);
    assert(g_fb_320[40 * 200 + 61] == 0x0000u);

    /* stroke-dashoffset="14" で位相が1ダッシュ分ずれる */
    const char *svg_dash_off =
        "<svg viewBox=\"0 0 200 80\">"
        "  <path d=\"M20 40 H170\" fill=\"none\" stroke=\"#FFFFFF\" stroke-width=\"5\" stroke-dasharray=\"14 9\" stroke-dashoffset=\"14\"/>"
        "</svg>";
    svg_interpreter_init(&interp, ir_a, sizeof(ir_a));
    assert(svg_interpreter_compile_svg(&interp, svg_dash_off, strlen(svg_dash_off)));
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, ir_a, interp.out_len, 0x0000u));
    g_forbid_heap = false;
    assert(g_fb_320[40 * 200 + 24] == 0x0000u);
    assert(g_fb_320[40 * 200 + 35] == 0xFFFFu);

    /* 閉じた曲線 (circle) の塗り + 点線ストローク */
    const char *svg_dash_circle =
        "<svg viewBox=\"0 0 128 128\">"
        "  <circle cx=\"64\" cy=\"64\" r=\"40\" fill=\"#00FF00\" stroke=\"#FFFFFF\" stroke-width=\"4\" stroke-dasharray=\"20 20\"/>"
        "</svg>";
    svg_interpreter_init(&interp, ir_a, sizeof(ir_a));
    assert(svg_interpreter_compile_svg(&interp, svg_dash_circle, strlen(svg_dash_circle)));
    svg_renderer_init(&g_rend, g_fb_128, 128, 128);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, ir_a, interp.out_len, 0x0000u));
    g_forbid_heap = false;
    assert(g_fb_128[64 * 128 + 64] == 0x07E0u); /* 中心は緑 */
    size_t white_ring = 0, dark_ring = 0;
    for (int i = 0; i < 64; ++i) {
        double a = (double)i * (6.283185307179586 / 64.0);
        int px = (int)(64.0 + 40.0 * cos(a) + 0.5);
        int py = (int)(64.0 + 40.0 * sin(a) + 0.5);
        if (g_fb_128[py * 128 + px] == 0xFFFFu) white_ring++;
        else dark_ring++;
    }
    assert(white_ring > 15 && dark_ring > 15);

    /* 2. Issue #18: <use href="#u" x=".." y=".."/> が <g transform="translate(x y)"> と完全同一 IR */
    const char *svg_use =
        "<svg viewBox=\"0 0 200 120\">"
        "  <defs><g id=\"u\"><circle r=\"16\" fill=\"#fc3\"/></g></defs>"
        "  <use href=\"#u\" x=\"45\" y=\"60\"/>"
        "  <use xlink:href=\"#u\" x=\"94\" y=\"60\"/>"
        "</svg>";
    const char *svg_expanded =
        "<svg viewBox=\"0 0 200 120\">"
        "  <g transform=\"translate(45 60)\"><circle r=\"16\" fill=\"#fc3\"/></g>"
        "  <g transform=\"translate(94 60)\"><circle r=\"16\" fill=\"#fc3\"/></g>"
        "</svg>";
    svg_interpreter_init(&interp, ir_a, sizeof(ir_a));
    svg_interpreter_init(&interp2, ir_b, sizeof(ir_b));
    assert(svg_interpreter_compile_svg(&interp, svg_use, strlen(svg_use)));
    assert(svg_interpreter_compile_svg(&interp2, svg_expanded, strlen(svg_expanded)));
    assert(interp.out_len == interp2.out_len);
    assert(memcmp(ir_a, ir_b, interp.out_len) == 0);

    /* <use id="mover"> を svg_interpreter_find_node_id で引いて NODE_XFORM で動かせる */
    const char *svg_use_id =
        "<svg viewBox=\"0 0 128 128\">"
        "  <defs><circle id=\"dot\" r=\"10\" fill=\"#FF0000\"/></defs>"
        "  <use id=\"mover\" href=\"#dot\" x=\"20\" y=\"20\"/>"
        "</svg>";
    svg_interpreter_init(&interp, ir_a, sizeof(ir_a));
    assert(svg_interpreter_compile_svg(&interp, svg_use_id, strlen(svg_use_id)));
    uint16_t mover_id = svg_interpreter_find_node_id(&interp, "mover");
    assert(mover_id > 0);
    static uint8_t slot_a[4096], slot_b[4096], pkt[4200];
    svg_renderer_init(&g_rend, g_fb_128, 128, 128);
    svg_renderer_attach_ir_buffers(&g_rend, slot_a, slot_b, sizeof(slot_a));
    size_t plen = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_SCENE_FULL, 1, ir_a, interp.out_len);
    assert(plen > 0 && svg_renderer_apply_packet(&g_rend, pkt, plen));
    plen = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_FRAME_COMMIT, 2, NULL, 0);
    assert(plen > 0 && svg_renderer_apply_packet(&g_rend, pkt, plen));
    ir_node_xform_payload_t xf = { mover_id, 0, { Q16_16_ONE, 0, 0, Q16_16_ONE, FLOAT_TO_Q16_16(80.0f), FLOAT_TO_Q16_16(80.0f) } };
    plen = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_NODE_XFORM, 3, (const uint8_t *)&xf, sizeof(xf));
    assert(plen > 0 && svg_renderer_apply_packet(&g_rend, pkt, plen));
    g_forbid_heap = true;
    assert(svg_renderer_render_active(&g_rend, 0x0000u));
    g_forbid_heap = false;
    assert(g_fb_128[80 * 128 + 80] == 0xF800u);
    assert(g_fb_128[20 * 128 + 20] == 0x0000u);

    /* 循環参照 (<use> が自分自身・相互参照) で無限ループせず安全終了 */
    const char *svg_cycle =
        "<svg viewBox=\"0 0 100 100\">"
        "  <defs>"
        "    <g id=\"a\"><use href=\"#b\"/></g>"
        "    <g id=\"b\"><use href=\"#a\"/></g>"
        "    <g id=\"self\"><use href=\"#self\"/><rect width=\"10\" height=\"10\" fill=\"#00FF00\"/></g>"
        "  </defs>"
        "  <use href=\"#a\"/>"
        "  <use href=\"#self\" x=\"20\" y=\"20\"/>"
        "</svg>";
    svg_interpreter_init(&interp, ir_a, sizeof(ir_a));
    assert(svg_interpreter_compile_svg(&interp, svg_cycle, strlen(svg_cycle)));

    printf("[PASS] 13. Issues #17/#18 (stroke-dasharray/dashoffset, <use> IR equivalence, dynamic id & cycle guard) verified.\n");
}

static void test_issue_10_dirty_rect_changes(void) {
    svg_interpreter_ctx_t interp_a, interp_b;
    static uint8_t ir_a[8192], ir_b[8192];
    static uint8_t slot_inc_a[8192], slot_inc_b[8192];
    static uint8_t slot_ref_a[8192], slot_ref_b[8192];
    static uint8_t pkt[8400];
    static uint16_t fb_inc[320 * 240];
    static uint16_t fb_ref[320 * 240];
    static svg_renderer_ctx_t rend_inc, rend_ref;

    const char *scene_a =
        "<svg viewBox=\"0 0 320 240\">"
        "  <rect width=\"320\" height=\"240\" fill=\"#112233\"/>"
        "  <rect x=\"40\" y=\"40\" width=\"240\" height=\"160\" fill=\"#223344\" fill-opacity=\"0.5\"/>"
        "  <g id=\"dot\"><circle cx=\"160\" cy=\"120\" r=\"10\" fill=\"#FF4444\" stroke=\"#FFFFFF\" stroke-width=\"2\"/></g>"
        "  <g id=\"arm\"><path d=\"M160 120 L200 120\" fill=\"none\" stroke=\"#00FF88\" stroke-width=\"5\"/></g>"
        "</svg>";
    const char *scene_b =
        "<svg viewBox=\"0 0 320 240\">"
        "  <rect width=\"320\" height=\"240\" fill=\"#201020\"/>"
        "  <g id=\"box\"><rect x=\"120\" y=\"80\" width=\"80\" height=\"80\" fill=\"#38BDF8\" stroke=\"#FDE047\" stroke-width=\"3\"/></g>"
        "</svg>";

    svg_interpreter_init(&interp_a, ir_a, sizeof(ir_a));
    svg_interpreter_init(&interp_b, ir_b, sizeof(ir_b));
    assert(svg_interpreter_compile_svg(&interp_a, scene_a, strlen(scene_a)));
    assert(svg_interpreter_compile_svg(&interp_b, scene_b, strlen(scene_b)));
    uint16_t dot_id = svg_interpreter_find_node_id(&interp_a, "dot");
    uint16_t arm_id = svg_interpreter_find_node_id(&interp_a, "arm");
    uint16_t box_id = svg_interpreter_find_node_id(&interp_b, "box");
    assert(dot_id > 0 && arm_id > 0 && box_id > 0);

    for (int aa = 0; aa < 2; ++aa) {
        svg_renderer_init(&rend_inc, fb_inc, 320, 240);
        svg_renderer_init(&rend_ref, fb_ref, 320, 240);
        svg_renderer_set_antialias(&rend_inc, aa != 0);
        svg_renderer_set_antialias(&rend_ref, aa != 0);
        svg_renderer_attach_ir_buffers(&rend_inc, slot_inc_a, slot_inc_b, sizeof(slot_inc_a));
        svg_renderer_attach_ir_buffers(&rend_ref, slot_ref_a, slot_ref_b, sizeof(slot_ref_a));

        uint32_t seq = 1;
        size_t plen = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_SCENE_FULL, seq++, ir_a, interp_a.out_len);
        assert(plen > 0 && svg_renderer_apply_packet(&rend_inc, pkt, plen) && svg_renderer_apply_packet(&rend_ref, pkt, plen));
        plen = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_FRAME_COMMIT, seq++, NULL, 0);
        assert(plen > 0 && svg_renderer_apply_packet(&rend_inc, pkt, plen) && svg_renderer_apply_packet(&rend_ref, pkt, plen));

        /* 初回描画は必ず全画面 */
        svg_rect_t chg = {0, 0, 0, 0};
        g_forbid_heap = true;
        assert(svg_renderer_render_changes(&rend_inc, 0x0000u, &chg));
        assert(svg_renderer_render_active(&rend_ref, 0x0000u));
        g_forbid_heap = false;
        assert(chg.x == 0 && chg.y == 0 && chg.w == 320 && chg.h == 240);
        assert(memcmp(fb_inc, fb_ref, sizeof(fb_inc)) == 0);

        /* 変化なしなら w == 0, h == 0 */
        g_forbid_heap = true;
        assert(svg_renderer_render_changes(&rend_inc, 0x0000u, &chg));
        g_forbid_heap = false;
        assert(chg.w == 0 && chg.h == 0);

        /* 乱数で移動・回転・スタイル変更・シーン切替を40ステップ検証 */
        uint32_t rng = 0xC0FFEE01u ^ (uint32_t)aa;
        int cur_scene = 0; /* 0: A, 1: B */
        size_t partial_hits = 0;
        for (int step = 0; step < 40; ++step) {
            rng = rng * 1664525u + 1013904223u;
            uint32_t action = (rng >> 24) % 5u;
            bool expect_full = false;

            if (action == 4u) {
                cur_scene ^= 1;
                const uint8_t *sir = (cur_scene == 0) ? ir_a : ir_b;
                size_t slen = (cur_scene == 0) ? interp_a.out_len : interp_b.out_len;
                plen = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_SCENE_FULL, seq++, sir, slen);
                assert(plen > 0 && svg_renderer_apply_packet(&rend_inc, pkt, plen) && svg_renderer_apply_packet(&rend_ref, pkt, plen));
                plen = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_FRAME_COMMIT, seq++, NULL, 0);
                assert(plen > 0 && svg_renderer_apply_packet(&rend_inc, pkt, plen) && svg_renderer_apply_packet(&rend_ref, pkt, plen));
                expect_full = true;
            } else if (action <= 1u) {
                /* 平行移動または回転 */
                uint16_t nid = (cur_scene == 0) ? ((action == 0u) ? dot_id : arm_id) : box_id;
                rng = rng * 1664525u + 1013904223u;
                float tx = (float)((int32_t)(rng & 127u) - 64);
                float ty = (float)((int32_t)((rng >> 8) & 127u) - 64);
                float ang = (action == 1u) ? ((float)((rng >> 16) & 255u) * 0.02454369f) : 0.0f;
                float ca = cosf(ang), sa = sinf(ang);
                ir_node_xform_payload_t xf;
                xf.node_id = nid;
                xf.reserved = 0;
                xf.transform.a  = FLOAT_TO_Q16_16(ca);
                xf.transform.b  = FLOAT_TO_Q16_16(sa);
                xf.transform.c  = FLOAT_TO_Q16_16(-sa);
                xf.transform.d  = FLOAT_TO_Q16_16(ca);
                xf.transform.tx = FLOAT_TO_Q16_16(tx + 160.0f * (1.0f - ca) + 120.0f * sa);
                xf.transform.ty = FLOAT_TO_Q16_16(ty + 120.0f * (1.0f - ca) - 160.0f * sa);
                plen = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_NODE_XFORM, seq++, (const uint8_t *)&xf, sizeof(xf));
                assert(plen > 0 && svg_renderer_apply_packet(&rend_inc, pkt, plen) && svg_renderer_apply_packet(&rend_ref, pkt, plen));
            } else if (action == 2u) {
                /* スタイル（色・線幅）変更 */
                uint16_t nid = (cur_scene == 0) ? dot_id : box_id;
                rng = rng * 1664525u + 1013904223u;
                ir_node_style_payload_t st;
                memset(&st, 0, sizeof(st));
                st.node_id = nid;
                st.mask = IR_STYLE_MASK_FILL | IR_STYLE_MASK_STROKE | IR_STYLE_MASK_STROKE_WIDTH;
                st.fill_rgba = (rng & 0xFFFFFF00u) | 0xC0u;
                st.stroke_rgba = ((~rng) & 0xFFFFFF00u) | 0xFFu;
                st.stroke_width = FLOAT_TO_Q16_16((float)(1u + (rng & 7u)));
                plen = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_NODE_STYLE, seq++, (const uint8_t *)&st, sizeof(st));
                assert(plen > 0 && svg_renderer_apply_packet(&rend_inc, pkt, plen) && svg_renderer_apply_packet(&rend_ref, pkt, plen));
            }

            g_forbid_heap = true;
            assert(svg_renderer_render_changes(&rend_inc, 0x0000u, &chg));
            assert(svg_renderer_render_active(&rend_ref, 0x0000u));
            g_forbid_heap = false;

            if (expect_full) {
                assert(chg.x == 0 && chg.y == 0 && chg.w == 320 && chg.h == 240);
            } else if (action <= 2u && chg.w > 0 && chg.h > 0 &&
                       ((uint32_t)chg.w * (uint32_t)chg.h < 320u * 240u)) {
                partial_hits++;
            }
            assert(memcmp(fb_inc, fb_ref, sizeof(fb_inc)) == 0);
        }
        assert(partial_hits > 10u);
    }

    printf("[PASS] 14. Issue #10 svg_renderer_render_changes (dirty-rect bit-exactness, random xform/style/scene switch & zero-heap) verified.\n");
}

/* =========================================================================
 * 15. Issue #14: テキスト IR 圧縮 (Q10.6 相対座標 + 2次ベジェ + REPLAY_PATH + ペイント集約)
 * ========================================================================= */
typedef struct {
    size_t legacy_bytes;
    size_t emit_calls;
} complex_glyph_stats_t;

/* 日本語まじり TrueType グリフ相当の複雑輪郭（1文字あたり 2 サブパス・36 本の 2 次ベジェ曲線）を生成 */
static bool complex_quad_glyph_provider(
    uint32_t cp,
    float font_size,
    const svg_glyph_sink_t *sink,
    void *sink_ctx,
    float *out_advance,
    void *user_arg
) {
    complex_glyph_stats_t *st = (complex_glyph_stats_t *)user_arg;
    float adv = (cp < 0x80u) ? (font_size * 0.62f) : (font_size * 1.0f);
    if (out_advance) *out_advance = adv;
    if (!sink) return true;

    if (st) st->emit_calls++;
    /* 符号点ごとに異なる花弁状 2 重リング輪郭を生成（outer 24 quad + inner 12 quad = 36 quad/glyph） */
    float cx = adv * 0.5f;
    float cy = -font_size * 0.42f;
    float r_out = font_size * (0.34f + 0.04f * (float)(cp % 3u));
    float r_in  = r_out * 0.48f;
    float phase = (float)(cp % 17u) * 0.37f;

    const int n_out = 24;
    for (int i = 0; i < n_out; ++i) {
        float a0 = phase + (float)i * (6.2831853f / (float)n_out);
        float am = phase + ((float)i + 0.5f) * (6.2831853f / (float)n_out);
        float a1 = phase + (float)(i + 1) * (6.2831853f / (float)n_out);
        float x0 = cx + cosf(a0) * r_out;
        float y0 = cy + sinf(a0) * r_out;
        float qx = cx + cosf(am) * (r_out * 1.18f);
        float qy = cy + sinf(am) * (r_out * 1.18f);
        float x1 = cx + cosf(a1) * r_out;
        float y1 = cy + sinf(a1) * r_out;
        if (i == 0) {
            if (!sink->move_to(sink_ctx, x0, y0)) return false;
        }
        if (!sink->quad_to(sink_ctx, qx, qy, x1, y1)) return false;
    }
    if (!sink->close_path(sink_ctx)) return false;

    const int n_in = 12;
    for (int i = 0; i < n_in; ++i) {
        float a0 = phase - (float)i * (6.2831853f / (float)n_in);
        float am = phase - ((float)i + 0.5f) * (6.2831853f / (float)n_in);
        float a1 = phase - (float)(i + 1) * (6.2831853f / (float)n_in);
        float x0 = cx + cosf(a0) * r_in;
        float y0 = cy + sinf(a0) * r_in;
        float qx = cx + cosf(am) * (r_in * 0.85f);
        float qy = cy + sinf(am) * (r_in * 0.85f);
        float x1 = cx + cosf(a1) * r_in;
        float y1 = cy + sinf(a1) * r_in;
        if (i == 0) {
            if (!sink->move_to(sink_ctx, x0, y0)) return false;
        }
        if (!sink->quad_to(sink_ctx, qx, qy, x1, y1)) return false;
    }
    if (!sink->close_path(sink_ctx)) return false;
    return true;
}

/* 比較用: 旧方式（絶対座標 MOVE_TO + 3 次ベジェ昇格 CUBIC_TO）の参照 IR ビルダー */
typedef struct {
    uint8_t *buf;
    size_t   cap;
    size_t   len;
    float    off_x, off_y;
    float    cur_x, cur_y;
} legacy_ir_sink_t;

static bool leg_emit(legacy_ir_sink_t *s, const void *d, size_t n) {
    if (s->len + n > s->cap) return false;
    memcpy(s->buf + s->len, d, n);
    s->len += n;
    return true;
}
static bool leg_move_to(void *sc, float x, float y) {
    legacy_ir_sink_t *s = (legacy_ir_sink_t *)sc;
    s->cur_x = x; s->cur_y = y;
    uint8_t op = IR_OP_MOVE_TO;
    q16_16_t qx = FLOAT_TO_Q16_16(x + s->off_x), qy = FLOAT_TO_Q16_16(y + s->off_y);
    return leg_emit(s, &op, 1) && leg_emit(s, &qx, 4) && leg_emit(s, &qy, 4);
}
static bool leg_line_to(void *sc, float x, float y) {
    legacy_ir_sink_t *s = (legacy_ir_sink_t *)sc;
    s->cur_x = x; s->cur_y = y;
    uint8_t op = IR_OP_LINE_TO;
    q16_16_t qx = FLOAT_TO_Q16_16(x + s->off_x), qy = FLOAT_TO_Q16_16(y + s->off_y);
    return leg_emit(s, &op, 1) && leg_emit(s, &qx, 4) && leg_emit(s, &qy, 4);
}
static bool leg_quad_to(void *sc, float qx, float qy, float x, float y) {
    legacy_ir_sink_t *s = (legacy_ir_sink_t *)sc;
    float c1x = s->cur_x + (2.0f / 3.0f) * (qx - s->cur_x);
    float c1y = s->cur_y + (2.0f / 3.0f) * (qy - s->cur_y);
    float c2x = x + (2.0f / 3.0f) * (qx - x);
    float c2y = y + (2.0f / 3.0f) * (qy - y);
    s->cur_x = x; s->cur_y = y;
    uint8_t op = IR_OP_CUBIC_TO;
    q16_16_t pts[6] = {
        FLOAT_TO_Q16_16(c1x + s->off_x), FLOAT_TO_Q16_16(c1y + s->off_y),
        FLOAT_TO_Q16_16(c2x + s->off_x), FLOAT_TO_Q16_16(c2y + s->off_y),
        FLOAT_TO_Q16_16(x + s->off_x),   FLOAT_TO_Q16_16(y + s->off_y)
    };
    return leg_emit(s, &op, 1) && leg_emit(s, pts, sizeof(pts));
}
static bool leg_cubic_to(void *sc, float x1, float y1, float x2, float y2, float x, float y) {
    legacy_ir_sink_t *s = (legacy_ir_sink_t *)sc;
    s->cur_x = x; s->cur_y = y;
    uint8_t op = IR_OP_CUBIC_TO;
    q16_16_t pts[6] = {
        FLOAT_TO_Q16_16(x1 + s->off_x), FLOAT_TO_Q16_16(y1 + s->off_y),
        FLOAT_TO_Q16_16(x2 + s->off_x), FLOAT_TO_Q16_16(y2 + s->off_y),
        FLOAT_TO_Q16_16(x + s->off_x),  FLOAT_TO_Q16_16(y + s->off_y)
    };
    return leg_emit(s, &op, 1) && leg_emit(s, pts, sizeof(pts));
}
static bool leg_close_path(void *sc) {
    legacy_ir_sink_t *s = (legacy_ir_sink_t *)sc;
    uint8_t op = IR_OP_CLOSE_PATH;
    return leg_emit(s, &op, 1);
}

static void test_issue_14_text_ir_compression(void) {
    /* Issue #14 記載の 23 文字日本語まじりテキスト */
    const char *svg_jp =
        "<svg viewBox='0 0 640 320'>"
        "  <text x='40' y='240' font-size='28' fill='#fff'>"
        "LED\xE3\x81\xAF\xE9\x9B\xBB\xE6\xB5\x81\xE3\x81\x8C\xE6\xB5\x81\xE3\x82\x8C"
        "\xE3\x82\x8B\xE3\x81\xA8\xE5\x85\x89\xE3\x82\x8A\xE3\x81\xBE\xE3\x81\x99"
        "\xE3\x80\x82\xE6\x8A\xB5\xE6\x8A\x97\xE3\x81\xAF" "330\xCE\xA9"
        "</text>"
        "</svg>";

    static uint8_t ir_compact[16384];
    svg_interpreter_ctx_t interp;
    complex_glyph_stats_t stats = { 0, 0 };
    svg_interpreter_init(&interp, ir_compact, sizeof(ir_compact));
    svg_interpreter_set_glyph_provider(&interp, complex_quad_glyph_provider, &stats);
    assert(svg_interpreter_compile_svg(&interp, svg_jp, strlen(svg_jp)));

    /* 23 文字中「は」「流」「3」の 3 文字が重複 -> ユニーク 20 文字のみプロバイダ展開 */
    assert(stats.emit_calls == 20u);
    /* 旧方式は 23 * (2*9 + 36*25 + 2 + 15) ≈ 21,500 B 以上、新方式は <= 10 KB を厳密達成 */
    assert(interp.out_len <= 10240u);
    size_t jp_ir_len = interp.out_len;
    assert(jp_ir_len < 8000u);

    /* 1. 同一グリフ列を旧方式 (絶対 Q16.16 CUBIC_TO) と新方式 (Q10.6 REL_QUAD_TO + REPLAY_PATH) で
     *    AA ON 描画し、全ピクセルの RGB565 各チャネル差が最大 1 ステップ以内であることを検証 */
    const char *svg_acc =
        "<svg viewBox='0 0 320 240'>"
        "  <text x='20' y='140' font-size='28' fill='#ffffff'>ABA33A</text>"
        "</svg>";
    static uint8_t ir_new[8192];
    static uint8_t ir_old[16384];
    svg_interpreter_init(&interp, ir_new, sizeof(ir_new));
    svg_interpreter_set_glyph_provider(&interp, complex_quad_glyph_provider, NULL);
    assert(svg_interpreter_compile_svg(&interp, svg_acc, strlen(svg_acc)));

    /* IR_OP_REL_QUAD_TO と IR_OP_REPLAY_PATH が実際に発行されていること */
    bool saw_rel_quad = false, saw_replay = false;
    for (size_t i = 0; i < interp.out_len; ++i) {
        if (ir_new[i] == IR_OP_REL_QUAD_TO) saw_rel_quad = true;
        if (ir_new[i] == IR_OP_REPLAY_PATH) saw_replay = true;
    }
    assert(saw_rel_quad && saw_replay);

    /* 旧方式参照 IR を構築 */
    legacy_ir_sink_t leg = { ir_old, sizeof(ir_old), 0, 20.0f, 140.0f, 0.0f, 0.0f };
    {
        uint8_t op = IR_OP_SET_VIEWBOX;
        q16_16_t vb[4] = { 0, 0, FLOAT_TO_Q16_16(320.0f), FLOAT_TO_Q16_16(240.0f) };
        assert(leg_emit(&leg, &op, 1) && leg_emit(&leg, vb, sizeof(vb)));
        op = IR_OP_SET_FILL;
        uint32_t col = 0xFFFFFFFFu;
        uint8_t rule = IR_FILL_NONZERO;
        assert(leg_emit(&leg, &op, 1) && leg_emit(&leg, &col, 4) && leg_emit(&leg, &rule, 1));
    }
    static const svg_glyph_sink_t k_leg_sink = {
        leg_move_to, leg_line_to, leg_quad_to, leg_cubic_to, leg_close_path
    };
    const char *acc_str = "ABA33A";
    for (size_t i = 0; acc_str[i]; ++i) {
        float adv = 0.0f;
        assert(complex_quad_glyph_provider((uint32_t)acc_str[i], 28.0f, &k_leg_sink, &leg, &adv, NULL));
        uint8_t draw_op = IR_OP_DRAW_PATH;
        assert(leg_emit(&leg, &draw_op, 1));
        leg.off_x += adv;
    }
    assert(interp.out_len * 3u < leg.len); /* 3 倍以上の圧縮率 */

    static uint16_t fb_new[320 * 240];
    static uint16_t fb_old[320 * 240];
    svg_renderer_init(&g_rend, fb_new, 320, 240);
    svg_renderer_set_antialias(&g_rend, true);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, ir_new, interp.out_len, 0x0000u));
    g_forbid_heap = false;

    svg_renderer_init(&g_rend, fb_old, 320, 240);
    svg_renderer_set_antialias(&g_rend, true);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, ir_old, leg.len, 0x0000u));
    g_forbid_heap = false;

    int max_dr = 0, max_dg = 0, max_db = 0;
    size_t drawn_px = 0;
    for (size_t i = 0; i < 320u * 240u; ++i) {
        uint16_t p1 = fb_new[i], p2 = fb_old[i];
        if (p1 != 0u) drawn_px++;
        int dr = abs((int)((p1 >> 11) & 0x1Fu) - (int)((p2 >> 11) & 0x1Fu));
        int dg = abs((int)((p1 >> 5)  & 0x3Fu) - (int)((p2 >> 5)  & 0x3Fu));
        int db = abs((int)(p1 & 0x1Fu)         - (int)(p2 & 0x1Fu));
        if (dr > max_dr) max_dr = dr;
        if (dg > max_dg) max_dg = dg;
        if (db > max_db) max_db = db;
    }
    assert(drawn_px > 400u);
    assert(max_dr <= 1 && max_dg <= 1 && max_db <= 1);

    /* 2. 動的 NODE_XFORM + バンド描画 + 差分矩形描画で REPLAY_PATH が完全ビット一致すること */
    const char *svg_dyn =
        "<svg viewBox='0 0 320 240'>"
        "  <g id='txtgrp'><text x='40' y='120' font-size='28' fill='#00ff88'>330330</text></g>"
        "</svg>";
    svg_interpreter_init(&interp, ir_new, sizeof(ir_new));
    svg_interpreter_set_glyph_provider(&interp, complex_quad_glyph_provider, NULL);
    assert(svg_interpreter_compile_svg(&interp, svg_dyn, strlen(svg_dyn)));
    uint16_t grp_id = svg_interpreter_find_node_id(&interp, "txtgrp");
    assert(grp_id > 0u);

    static uint8_t pkt[16384];
    static svg_renderer_ctx_t rend_inc, rend_ref;
    static uint16_t fb_inc[320 * 240], fb_ref[320 * 240], fb_band[320 * 240];
    static uint8_t slot_inc_a[8192], slot_inc_b[8192], slot_ref_a[8192], slot_ref_b[8192];
    svg_renderer_init(&rend_inc, fb_inc, 320, 240);
    svg_renderer_init(&rend_ref, fb_ref, 320, 240);
    svg_renderer_attach_ir_buffers(&rend_inc, slot_inc_a, slot_inc_b, sizeof(slot_inc_a));
    svg_renderer_attach_ir_buffers(&rend_ref, slot_ref_a, slot_ref_b, sizeof(slot_ref_a));
    svg_renderer_set_antialias(&rend_inc, true);
    svg_renderer_set_antialias(&rend_ref, true);
    size_t plen = svg_interpreter_build_scene_packet(pkt, sizeof(pkt), ir_new, interp.out_len);
    assert(plen > 0);
    assert(svg_renderer_apply_packet(&rend_inc, pkt, plen) && svg_renderer_apply_packet(&rend_ref, pkt, plen));
    plen = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_FRAME_COMMIT, 1, NULL, 0);
    assert(plen > 0 && svg_renderer_apply_packet(&rend_inc, pkt, plen) && svg_renderer_apply_packet(&rend_ref, pkt, plen));
    svg_rect_t chg;
    assert(svg_renderer_render_changes(&rend_inc, 0x0000u, &chg));
    assert(svg_renderer_render_active(&rend_ref, 0x0000u));
    assert(memcmp(fb_inc, fb_ref, sizeof(fb_inc)) == 0);

    /* 回転 + 平行移動 NODE_XFORM を適用 */
    ir_matrix2d_t rot = {
        FLOAT_TO_Q16_16(0.9659258f), FLOAT_TO_Q16_16(0.2588190f),
        FLOAT_TO_Q16_16(-0.2588190f), FLOAT_TO_Q16_16(0.9659258f),
        FLOAT_TO_Q16_16(18.0f), FLOAT_TO_Q16_16(-12.0f)
    };
    plen = svg_interpreter_build_node_xform_packet(pkt, sizeof(pkt), grp_id, &rot);
    assert(plen > 0);
    assert(svg_renderer_apply_packet(&rend_inc, pkt, plen) && svg_renderer_apply_packet(&rend_ref, pkt, plen));
    g_forbid_heap = true;
    assert(svg_renderer_render_changes(&rend_inc, 0x0000u, &chg));
    assert(svg_renderer_render_active(&rend_ref, 0x0000u));
    for (uint16_t by = 0; by < 240; by = (uint16_t)(by + 24u)) {
        assert(svg_renderer_render_active_band(&rend_ref, fb_band + (size_t)by * 320u, by, 24u, 320u, 0x0000u));
    }
    g_forbid_heap = false;
    assert(memcmp(fb_inc, fb_ref, sizeof(fb_inc)) == 0);
    assert(memcmp(fb_band, fb_ref, sizeof(fb_band)) == 0);

    /* 3. 不正 IR_OP_REPLAY_PATH (前方参照 / 長さ0 / 再帰 / 非幾何命令混入 / 全オフセット切詰め) を安全拒否 */
    {
        uint8_t bad_fwd[14] = { IR_OP_REPLAY_PATH, 0, 0, 14, 0, 0,0,0,0, 0,0,0,0, IR_OP_DRAW_PATH };
        assert(!svg_renderer_render_ir(&g_rend, bad_fwd, sizeof(bad_fwd), 0x0000u));

        uint8_t bad_zero[14] = { IR_OP_REPLAY_PATH, 0, 0, 0, 0, 0,0,0,0, 0,0,0,0, IR_OP_DRAW_PATH };
        assert(!svg_renderer_render_ir(&g_rend, bad_zero, sizeof(bad_zero), 0x0000u));

        /* 先頭に DRAW_PATH を置いてそれを REPLAY しようとする不正 IR */
        uint8_t bad_nongeom[15] = { IR_OP_DRAW_PATH, IR_OP_REPLAY_PATH, 0, 0, 1, 0, 0,0,0,0, 0,0,0,0, IR_OP_DRAW_PATH };
        assert(!svg_renderer_render_ir(&g_rend, bad_nongeom, sizeof(bad_nongeom), 0x0000u));

        /* 任意のバイト位置での切詰め耐性 (クラッシュ・ヒープ確保なし) */
        g_forbid_heap = true;
        for (size_t t = 1; t < interp.out_len; t += 7u) {
            (void)svg_renderer_render_ir(&g_rend, ir_new, t, 0x0000u);
        }
        g_forbid_heap = false;
    }

    printf("[PASS] 15. Issue #14 text IR compression (23-char IR=%zu B <= 10 KB, AA max RGB565 diff=%d/%d/%d <= 1, REPLAY_PATH + NODE_XFORM + malformed guard) verified.\n",
           jp_ir_len, max_dr, max_dg, max_db);
}

/* =========================================================================
 * 16. Issue #29: SVG アニメーションタグ (<animate> / <animateTransform> / <set>)
 * ========================================================================= */
typedef struct {
    svg_renderer_ctx_t *r1;
    svg_renderer_ctx_t *r2;
} dual_sink_ctx_t;

static bool anim_dual_sink(const uint8_t *pkt, size_t pkt_len, void *user_arg) {
    dual_sink_ctx_t *ds = (dual_sink_ctx_t *)user_arg;
    return svg_renderer_apply_packet(ds->r1, pkt, pkt_len) &&
           svg_renderer_apply_packet(ds->r2, pkt, pkt_len);
}

static void test_issue_29_svg_animate(void) {
    const char *svg_anim =
        "<svg viewBox='0 0 320 240'>"
        "  <rect x='0' y='0' width='320' height='240' fill='#000000'/>"
        /* 1. id なし <circle> での cx 移動 + fill 色補間 + fill="freeze" */
        "  <circle cx='40' cy='60' r='16' fill='#ff0000'>"
        "    <animate attributeName='cx' from='40' to='240' dur='1s' fill='freeze'/>"
        "    <animate attributeName='fill' from='#ff0000' to='#0000ff' dur='1s' fill='freeze'/>"
        "  </circle>"
        /* 2. <g transform> + <animateTransform rotate> + additive="sum" translate + repeatCount="indefinite" */
        "  <g id='arm' transform='translate(60, 140)'>"
        "    <rect x='0' y='-6' width='40' height='12' fill='#ffff00'/>"
        "    <animateTransform attributeName='transform' type='rotate' from='0 0 0' to='90 0 0' dur='1s' repeatCount='indefinite'/>"
        "    <animateTransform attributeName='transform' type='translate' from='0 0' to='40 0' dur='1s' additive='sum' repeatCount='indefinite'/>"
        "  </g>"
        /* 3. values + keyTimes + keySplines (ease-out) による opacity イージング */
        "  <rect id='fade' x='200' y='140' width='30' height='30' fill='#00ffff' opacity='0'>"
        "    <animate attributeName='opacity' values='0;1' keyTimes='0;1' calcMode='spline' keySplines='0 0 0.2 1' dur='1s' fill='freeze'/>"
        "  </rect>"
        /* 4. 初期 visibility="hidden" を <set> で 500ms 後に表示 */
        "  <rect x='260' y='140' width='30' height='30' fill='#00ff00' visibility='hidden'>"
        "    <set attributeName='visibility' to='visible' begin='500ms'/>"
        "  </rect>"
        "</svg>";

    static uint8_t ir_buf[8192];
    static svg_anim_timeline_t tl;
    svg_interpreter_ctx_t interp;

    /* タイムライン未登録 (NULL) でも安全にコンパイルできること */
    svg_interpreter_init(&interp, ir_buf, sizeof(ir_buf));
    assert(svg_interpreter_compile_svg(&interp, svg_anim, strlen(svg_anim)));

    /* タイムライン登録ありでコンパイル */
    svg_interpreter_init(&interp, ir_buf, sizeof(ir_buf));
    svg_interpreter_set_anim_timeline(&interp, &tl);
    assert(svg_interpreter_compile_svg(&interp, svg_anim, strlen(svg_anim)));
    assert(tl.node_count == 4u);
    assert(tl.track_count == 6u);

    static svg_renderer_ctx_t rend_inc, rend_ref;
    static uint16_t fb_inc[320 * 240], fb_ref[320 * 240];
    static uint8_t slot_inc_a[8192], slot_inc_b[8192], slot_ref_a[8192], slot_ref_b[8192];
    static uint8_t pkt[16384];

    svg_renderer_init(&rend_inc, fb_inc, 320, 240);
    svg_renderer_init(&rend_ref, fb_ref, 320, 240);
    svg_renderer_attach_ir_buffers(&rend_inc, slot_inc_a, slot_inc_b, sizeof(slot_inc_a));
    svg_renderer_attach_ir_buffers(&rend_ref, slot_ref_a, slot_ref_b, sizeof(slot_ref_a));

    size_t plen = svg_interpreter_build_scene_packet(pkt, sizeof(pkt), ir_buf, interp.out_len);
    assert(plen > 0);
    dual_sink_ctx_t ds = { &rend_inc, &rend_ref };
    assert(anim_dual_sink(pkt, plen, &ds));
    plen = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_FRAME_COMMIT, 0, NULL, 0);
    assert(plen > 0 && anim_dual_sink(pkt, plen, &ds));

    uint8_t scratch[64];
    svg_rect_t chg;
    uint8_t r, g, b;

    /* t = 0 ms: 円は (40, 60) 赤、fade は透明、hidden rect は非表示 */
    g_forbid_heap = true;
    int sent0 = svg_anim_step(&tl, 0.0f, true, true, scratch, sizeof(scratch), anim_dual_sink, &ds);
    assert(sent0 > 0);
    assert(svg_renderer_render_changes(&rend_inc, 0x0000u, &chg));
    assert(svg_renderer_render_active(&rend_ref, 0x0000u));
    g_forbid_heap = false;
    assert(memcmp(fb_inc, fb_ref, sizeof(fb_inc)) == 0);

    rgb565_to_rgb888(fb_inc[60 * 320 + 40], &r, &g, &b);
    assert(r > 220 && g < 20 && b < 20);
    /* hidden rect (275, 155) は黒（非表示） */
    assert(fb_inc[155 * 320 + 275] == 0x0000u);
    /* fade rect (215, 155) は opacity=0 で黒 */
    assert(fb_inc[155 * 320 + 215] == 0x0000u);

    /* t = 500 ms: 円は (140, 60) 紫、fade は ease-out なので 0.5 より明るく、hidden rect が緑表示 */
    g_forbid_heap = true;
    int sent500 = svg_anim_step(&tl, 500.0f, false, true, scratch, sizeof(scratch), anim_dual_sink, &ds);
    assert(sent500 > 0);
    assert(svg_renderer_render_changes(&rend_inc, 0x0000u, &chg));
    assert(svg_renderer_render_active(&rend_ref, 0x0000u));
    g_forbid_heap = false;
    assert(memcmp(fb_inc, fb_ref, sizeof(fb_inc)) == 0);

    /* 旧位置 (40, 60) は消去され、(140, 60) に紫が描画 */
    assert(fb_inc[60 * 320 + 40] == 0x0000u);
    rgb565_to_rgb888(fb_inc[60 * 320 + 140], &r, &g, &b);
    assert(r > 100 && r < 160 && g < 20 && b > 100 && b < 160);
    /* ease-out (0 0 0.2 1) at t=0.5 -> progress > 0.7 -> cyan G,B > 175 */
    rgb565_to_rgb888(fb_inc[155 * 320 + 215], &r, &g, &b);
    assert(r < 20 && g > 175 && b > 175);
    /* <set visibility="visible" begin="500ms"/> で緑表示 */
    rgb565_to_rgb888(fb_inc[155 * 320 + 275], &r, &g, &b);
    assert(r < 20 && g > 220 && b < 20);

    /* t = 1500 ms: 円は (240, 60) 青で freeze、arm は indefinite ループで 500ms 時点と同じ位置 */
    g_forbid_heap = true;
    int sent1500 = svg_anim_step(&tl, 1500.0f, false, true, scratch, sizeof(scratch), anim_dual_sink, &ds);
    assert(sent1500 > 0);
    assert(svg_renderer_render_changes(&rend_inc, 0x0000u, &chg));
    assert(svg_renderer_render_active(&rend_ref, 0x0000u));
    g_forbid_heap = false;
    assert(memcmp(fb_inc, fb_ref, sizeof(fb_inc)) == 0);

    rgb565_to_rgb888(fb_inc[60 * 320 + 240], &r, &g, &b);
    assert(r < 20 && g < 20 && b > 220);

    /* 同一時刻再評価時は変化ゼロなのでパケット送出 0 件 */
    g_forbid_heap = true;
    int sent_noop = svg_anim_step(&tl, 1500.0f, false, true, scratch, sizeof(scratch), anim_dual_sink, &ds);
    g_forbid_heap = false;
    assert(sent_noop == 0);

    printf("[PASS] 16. Issue #29 SVG animation tags (<animate>/<animateTransform>/<set>, keySplines, freeze, additive, dirty-rect & zero-heap) verified.\n");
}

/* =========================================================================
 * 17. Issue #20: stroke-linecap (butt/square/round) & stroke-linejoin (miter/bevel/round)
 * ========================================================================= */
static void test_issue_20_stroke_cap_join(void) {
    static uint8_t ir_a[4096], ir_b[4096];
    static uint16_t fb_a[320 * 240], fb_b[320 * 240], fb_band[320 * 240];
    svg_interpreter_ctx_t interp;

    /* 1. SVG デフォルト (未指定時は butt + miter + miterlimit=4、IR_OP_SET_STROKE_STYLE 0 発行) */
    const char *svg_def =
        "<svg viewBox='0 0 320 240'>"
        "  <path d='M25 100L55 30L85 100' fill='none' stroke='#fff' stroke-width='14'/>"
        "</svg>";
    svg_interpreter_init(&interp, ir_a, sizeof(ir_a));
    assert(svg_interpreter_compile_svg(&interp, svg_def, strlen(svg_def)));
    for (size_t i = 0; i < interp.out_len; ++i) {
        assert(ir_a[i] != IR_OP_SET_STROKE_STYLE);
    }

    svg_renderer_init(&g_rend, fb_a, 320, 240);
    svg_renderer_set_antialias(&g_rend, true);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, ir_a, interp.out_len, 0x0000u));
    g_forbid_heap = false;
    /* miter 頂点: 鋭角の先端が y=30 より上に鋭く突き出す (55, 18) が白 */
    assert(fb_a[18 * 320 + 55] != 0x0000u);
    /* butt 端: (25, 100) から線方向延長上の (22, 107) は黒 */
    assert(fb_a[107 * 320 + 22] == 0x0000u);

    /* 2. stroke-miterlimit='1.5' による bevel フォールバックが明示 bevel と一致すること */
    const char *svg_ml =
        "<svg viewBox='0 0 320 240'>"
        "  <path d='M25 100L55 30L85 100' fill='none' stroke='#fff' stroke-width='14' stroke-linejoin='miter' stroke-miterlimit='1.5'/>"
        "</svg>";
    const char *svg_bev =
        "<svg viewBox='0 0 320 240'>"
        "  <path d='M25 100L55 30L85 100' fill='none' stroke='#fff' stroke-width='14' stroke-linejoin='bevel'/>"
        "</svg>";
    svg_interpreter_init(&interp, ir_a, sizeof(ir_a));
    assert(svg_interpreter_compile_svg(&interp, svg_ml, strlen(svg_ml)));
    size_t len_a = interp.out_len;
    svg_interpreter_init(&interp, ir_b, sizeof(ir_b));
    assert(svg_interpreter_compile_svg(&interp, svg_bev, strlen(svg_bev)));
    size_t len_b = interp.out_len;

    svg_renderer_init(&g_rend, fb_a, 320, 240);
    svg_renderer_set_antialias(&g_rend, true);
    assert(svg_renderer_render_ir(&g_rend, ir_a, len_a, 0x0000u));
    svg_renderer_init(&g_rend, fb_b, 320, 240);
    svg_renderer_set_antialias(&g_rend, true);
    assert(svg_renderer_render_ir(&g_rend, ir_b, len_b, 0x0000u));
    assert(fb_a[18 * 320 + 55] == 0x0000u); /* miter 超過で bevel にフォールバック */
    assert(memcmp(fb_a, fb_b, sizeof(fb_a)) == 0);

    /* 3. butt / square / round の 3 種 linecap 形状検証 */
    const char *svg_caps =
        "<svg viewBox='0 0 320 240'>"
        "  <line x1='40' y1='40'  x2='120' y2='40'  stroke='#fff' stroke-width='16' stroke-linecap='butt'/>"
        "  <line x1='40' y1='90'  x2='120' y2='90'  stroke='#fff' stroke-width='16' stroke-linecap='square'/>"
        "  <line x1='40' y1='140' x2='120' y2='140' stroke='#fff' stroke-width='16' stroke-linecap='round'/>"
        "  <path d='M180 180 L230 80 L280 180 Z' fill='none' stroke='#00ff00' stroke-width='12' stroke-linejoin='round'/>"
        "</svg>";
    svg_interpreter_init(&interp, ir_a, sizeof(ir_a));
    assert(svg_interpreter_compile_svg(&interp, svg_caps, strlen(svg_caps)));
    svg_renderer_init(&g_rend, fb_a, 320, 240);
    svg_renderer_set_antialias(&g_rend, true);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, ir_a, interp.out_len, 0x0000u));
    for (uint16_t by = 0; by < 240; by = (uint16_t)(by + 24u)) {
        assert(svg_renderer_render_ir_band(&g_rend, ir_a, interp.out_len,
                                           fb_band + (size_t)by * 320u, by, 24u, 320u, 0x0000u));
    }
    g_forbid_heap = false;
    assert(memcmp(fb_a, fb_band, sizeof(fb_a)) == 0);

    /* butt: x=38 は黒, x=42 は白 */
    assert(fb_a[40 * 320 + 38] == 0x0000u);
    assert(fb_a[40 * 320 + 42] != 0x0000u);
    /* square: 隅 (34, 84) が白 */
    assert(fb_a[84 * 320 + 34] != 0x0000u);
    /* round: 中心延長 (34, 140) は白だが、半径外隅 (33, 133) は黒 */
    assert(fb_a[140 * 320 + 34] != 0x0000u);
    assert(fb_a[133 * 320 + 33] == 0x0000u);

    printf("[PASS] 17. Issue #20 stroke-linecap (butt/square/round) & stroke-linejoin (miter+miterlimit/bevel/round) verified.\n");
}


static uint16_t pack_rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)((((uint16_t)r & 0xF8u) << 8) | (((uint16_t)g & 0xFCu) << 3) | ((uint16_t)b >> 3));
}

static void test_issue_19_clip_path(void) {
    static uint8_t ir[16384];
    static uint16_t fb_a[188 * 120];
    static uint16_t fb_band[188 * 120];

    /* 1. Issue #19 再現 SVG: 円形 clipPath で 2 つの矩形をクリップ */
    const char *svg_circle_clip =
        "<svg viewBox='0 0 188 120'>"
        "  <defs><clipPath id='cp'><circle cx='94' cy='60' r='45'/></clipPath></defs>"
        "  <g clip-path='url(#cp)'>"
        "    <rect x='30' y='10' width='64' height='100' fill='#f64'/>"
        "    <rect x='94' y='10' width='64' height='100' fill='#4af'/>"
        "  </g>"
        "</svg>";

    svg_interpreter_ctx_t interp;
    g_forbid_heap = true;
    svg_interpreter_init(&interp, ir, sizeof(ir));
    assert(svg_interpreter_compile_svg(&interp, svg_circle_clip, strlen(svg_circle_clip)));
    assert(interp.out_len > 0u);

    uint16_t col_left  = pack_rgb565(0xFFu, 0x66u, 0x44u);
    uint16_t col_right = pack_rgb565(0x44u, 0xAAu, 0xFFu);

    for (int aa = 0; aa <= 1; ++aa) {
        svg_renderer_init(&g_rend, fb_a, 188, 120);
        svg_renderer_set_antialias(&g_rend, aa != 0);
        assert(svg_renderer_render_ir(&g_rend, ir, interp.out_len, 0x0000u));

        /* 円内部は各矩形の色、円外部は背景色のまま */
        for (int y = 0; y < 120; ++y) {
            for (int x = 0; x < 188; ++x) {
                float dx = ((float)x + 0.5f) - 94.0f;
                float dy = ((float)y + 0.5f) - 60.0f;
                float dist = sqrtf(dx * dx + dy * dy);
                uint16_t px = fb_a[y * 188 + x];
                if (dist > 46.5f) {
                    assert(px == 0x0000u);
                } else if (dist < 43.5f && x >= 31 && x < 157 && y >= 11 && y < 109) {
                    if (x < 93) assert(px == col_left);
                    else if (x >= 95) assert(px == col_right);
                }
            }
        }

        /* バンドレンダリングとのビット完全一致 */
        for (uint16_t by = 0; by < 120; by = (uint16_t)(by + 16u)) {
            uint16_t bh = (uint16_t)((by + 16u <= 120u) ? 16u : (120u - by));
            assert(svg_renderer_render_ir_band(&g_rend, ir, interp.out_len,
                                               fb_band + (size_t)by * 188u, by, bh, 188u, 0x0000u));
        }
        assert(memcmp(fb_a, fb_band, sizeof(fb_a)) == 0);
    }

    /* 2. 軸平行 rect クリップ (高速パス) + ネスト + style="clip-path:..." + ストローククリップ */
    const char *svg_rect_nested =
        "<svg viewBox='0 0 188 120'>"
        "  <defs>"
        "    <clipPath id='r1'><rect x='20' y='20' width='100' height='80'/></clipPath>"
        "    <clipPath id='r2'><rect x='50' y='40' width='100' height='60'/></clipPath>"
        "    <clipPath id='c1'><circle cx='150' cy='60' r='20'/></clipPath>"
        "  </defs>"
        "  <g clip-path='url(#r1)'>"
        "    <rect x='0' y='0' width='188' height='120' fill='#00ff00' style='clip-path: url(#r2)'/>"
        "  </g>"
        "  <line x1='120' y1='60' x2='180' y2='60' stroke='#ff0000' stroke-width='10' clip-path='url(#c1)'/>"
        "</svg>";

    svg_interpreter_init(&interp, ir, sizeof(ir));
    assert(svg_interpreter_compile_svg(&interp, svg_rect_nested, strlen(svg_rect_nested)));
    svg_renderer_init(&g_rend, fb_a, 188, 120);
    svg_renderer_set_antialias(&g_rend, true);
    assert(svg_renderer_render_ir(&g_rend, ir, interp.out_len, 0x0000u));

    /* r1 ∩ r2 = [50, 120) x [40, 100) */
    uint16_t green = pack_rgb565(0u, 255u, 0u);
    assert(fb_a[60 * 188 + 80] == green);
    assert(fb_a[30 * 188 + 80] == 0x0000u);  /* r2 の上側外 */
    assert(fb_a[60 * 188 + 35] == 0x0000u);  /* r2 の左側外 */
    assert(fb_a[60 * 188 + 125] == 0x0000u); /* r1 の右側外 */
    assert(fb_a[105 * 188 + 80] == 0x0000u); /* r1, r2 の下側外 */
    /* 円形クリップされた赤線: 中心 (150, 60) は赤、外側 (125, 60) / (175, 60) は黒 */
    assert(fb_a[60 * 188 + 150] == pack_rgb565(255u, 0u, 0u));
    assert(fb_a[60 * 188 + 125] == 0x0000u);
    assert(fb_a[60 * 188 + 175] == 0x0000u);

    /* 3. 不正 IR ガード: PUSH_CLIP 切り詰め & スタック深さ超過 */
    uint8_t trunc_clip[] = { IR_OP_PUSH_CLIP };
    assert(!svg_renderer_render_ir(&g_rend, trunc_clip, sizeof(trunc_clip), 0x0000u));
    uint8_t overflow_clip[12];
    for (size_t i = 0; i < 6; ++i) {
        overflow_clip[i * 2] = IR_OP_PUSH_CLIP;
        overflow_clip[i * 2 + 1] = IR_FILL_NONZERO;
    }
    assert(!svg_renderer_render_ir(&g_rend, overflow_clip, sizeof(overflow_clip), 0x0000u));
    g_forbid_heap = false;

    printf("[PASS] 18. Issue #19 clip-path (circle/rect/nested/style/stroke, AA+bands+zero-heap) verified.\n");
}


static void test_issue_21_linear_gradient(void) {
    static uint8_t ir[16384];
    static uint16_t fb_a[190 * 130];
    static uint16_t fb_band[190 * 130];

    /* 1. Issue #21 再現 SVG: #f43 -> #4af 水平リニアグラデーション */
    const char *svg_lg =
        "<svg viewBox='0 0 190 130'>"
        "  <defs>"
        "    <linearGradient id='lg' x1='0' y1='0' x2='1' y2='0'>"
        "      <stop offset='0' stop-color='#f43'/>"
        "      <stop offset='1' stop-color='#4af'/>"
        "    </linearGradient>"
        "  </defs>"
        "  <rect x='20' y='20' width='150' height='90' fill='url(#lg)'/>"
        "</svg>";

    svg_interpreter_ctx_t interp;
    g_forbid_heap = true;
    svg_interpreter_init(&interp, ir, sizeof(ir));
    assert(svg_interpreter_compile_svg(&interp, svg_lg, strlen(svg_lg)));
    assert(interp.out_len > 0u);

    int max_dr5 = 0, max_dg6 = 0, max_db5 = 0;
    for (int aa = 0; aa <= 1; ++aa) {
        svg_renderer_init(&g_rend, fb_a, 190, 130);
        svg_renderer_set_antialias(&g_rend, aa != 0);
        assert(svg_renderer_render_ir(&g_rend, ir, interp.out_len, 0x0000u));

        for (int y = 21; y < 109; ++y) {
            for (int x = 21; x < 169; ++x) {
                float t = (((float)x + 0.5f) - 20.0f) / 150.0f;
                if (t < 0.0f) t = 0.0f;
                if (t > 1.0f) t = 1.0f;
                int er = (int)(255.0f + (68.0f  - 255.0f) * t + 0.5f);
                int eg = (int)(68.0f  + (170.0f - 68.0f)  * t + 0.5f);
                int eb = (int)(51.0f  + (255.0f - 51.0f)  * t + 0.5f);
                uint16_t exp565 = pack_rgb565((uint8_t)er, (uint8_t)eg, (uint8_t)eb);
                uint16_t got565 = fb_a[y * 190 + x];

                int dr5 = abs((int)(got565 >> 11) - (int)(exp565 >> 11));
                int dg6 = abs((int)((got565 >> 5) & 0x3Fu) - (int)((exp565 >> 5) & 0x3Fu));
                int db5 = abs((int)(got565 & 0x1Fu) - (int)(exp565 & 0x1Fu));
                if (dr5 > max_dr5) max_dr5 = dr5;
                if (dg6 > max_dg6) max_dg6 = dg6;
                if (db5 > max_db5) max_db5 = db5;
            }
        }
        assert(max_dr5 <= 1 && max_dg6 <= 1 && max_db5 <= 1);
        /* 矩形外は黒 */
        assert(fb_a[10 * 190 + 95] == 0x0000u);
        assert(fb_a[60 * 190 + 10] == 0x0000u);

        /* バンドレンダリングとビット完全一致 */
        for (uint16_t by = 0; by < 130; by = (uint16_t)(by + 16u)) {
            uint16_t bh = (uint16_t)((by + 16u <= 130u) ? 16u : (130u - by));
            assert(svg_renderer_render_ir_band(&g_rend, ir, interp.out_len,
                                               fb_band + (size_t)by * 190u, by, bh, 190u, 0x0000u));
        }
        assert(memcmp(fb_a, fb_band, sizeof(fb_a)) == 0);
    }

    /* 2. 3 ストップ垂直 (% 座標) + userSpaceOnUse + stop-opacity + clip-path 併用 */
    const char *svg_multi =
        "<svg viewBox='0 0 190 130'>"
        "  <defs>"
        "    <linearGradient id='v3' x1='0%' y1='0%' x2='0%' y2='100%'>"
        "      <stop offset='0%' stop-color='#ff0000'/>"
        "      <stop offset='50%' stop-color='#00ff00'/>"
        "      <stop offset='100%' stop-color='#0000ff'/>"
        "    </linearGradient>"
        "    <linearGradient id='usu' gradientUnits='userSpaceOnUse' x1='100' y1='20' x2='180' y2='20'>"
        "      <stop offset='0' stop-color='#ffffff' stop-opacity='1'/>"
        "      <stop offset='1' stop-color='#ffffff' stop-opacity='0'/>"
        "    </linearGradient>"
        "    <clipPath id='cp'><circle cx='140' cy='65' r='30'/></clipPath>"
        "  </defs>"
        "  <rect x='10' y='15' width='70' height='100' fill='url(#v3)'/>"
        "  <rect x='100' y='20' width='80' height='90' fill='url(#usu)' clip-path='url(#cp)'/>"
        "</svg>";

    svg_interpreter_init(&interp, ir, sizeof(ir));
    assert(svg_interpreter_compile_svg(&interp, svg_multi, strlen(svg_multi)));
    svg_renderer_init(&g_rend, fb_a, 190, 130);
    svg_renderer_set_antialias(&g_rend, true);
    assert(svg_renderer_render_ir(&g_rend, ir, interp.out_len, 0x0000u));

    uint8_t r, g, b;
    /* v3: 上端=赤, 中央=緑, 下端=青 */
    rgb565_to_rgb888(fb_a[16 * 190 + 45], &r, &g, &b);
    assert(r > 230 && g < 30 && b < 30);
    rgb565_to_rgb888(fb_a[65 * 190 + 45], &r, &g, &b);
    assert(g > 230 && r < 30 && b < 30);
    rgb565_to_rgb888(fb_a[113 * 190 + 45], &r, &g, &b);
    assert(b > 230 && r < 30 && g < 30);
    /* usu + clip-path: 円内左 (118, 65) は明るく、円内右 (162, 65) は暗め、円外 (105, 25) は黒 */
    uint8_t rl, gl, bl, rr, gr, br;
    rgb565_to_rgb888(fb_a[65 * 190 + 118], &rl, &gl, &bl);
    rgb565_to_rgb888(fb_a[65 * 190 + 162], &rr, &gr, &br);
    assert(rl > rr + 80 && gl > gr + 80 && bl > br + 80);
    assert(fb_a[25 * 190 + 105] == 0x0000u);

    /* 3. 不正 IR ガード: 切り詰め / stop_count < 2 / stop_count > IR_MAX_GRAD_STOPS */
    uint8_t bad_trunc[] = { IR_OP_SET_FILL_GRAD, 0, 0, 0 };
    assert(!svg_renderer_render_ir(&g_rend, bad_trunc, sizeof(bad_trunc), 0x0000u));
    uint8_t bad_cnt1[27];
    memset(bad_cnt1, 0, sizeof(bad_cnt1));
    bad_cnt1[0] = IR_OP_SET_FILL_GRAD;
    bad_cnt1[18] = 1u;
    assert(!svg_renderer_render_ir(&g_rend, bad_cnt1, sizeof(bad_cnt1), 0x0000u));
    bad_cnt1[18] = (uint8_t)(IR_MAX_GRAD_STOPS + 1u);
    assert(!svg_renderer_render_ir(&g_rend, bad_cnt1, sizeof(bad_cnt1), 0x0000u));
    g_forbid_heap = false;

    printf("[PASS] 19. Issue #21 linearGradient (multi-stop/%%/%s, max RGB565 diff=%d/%d/%d <= 1, AA+clip+bands+zero-heap) verified.\n",
           "userSpaceOnUse", max_dr5, max_dg6, max_db5);
}


static void test_radial_gradient_and_color_features(void) {
    static uint8_t ir[16384];
    static uint16_t fb_a[200 * 140];
    static uint16_t fb_band[200 * 140];

    /* 1. 中心 radialGradient (白 -> 青) の厳密精度検証 (RGB565 最大誤差 <= 1) */
    const char *svg_rad =
        "<svg viewBox='0 0 200 140'>"
        "  <defs>"
        "    <radialGradient id='rg' cx='50%' cy='50%' r='50%'>"
        "      <stop offset='0%' stop-color='#ffffff'/>"
        "      <stop offset='100%' stop-color='#0000ff'/>"
        "    </radialGradient>"
        "  </defs>"
        "  <circle cx='100' cy='70' r='50' fill='url(#rg)'/>"
        "</svg>";

    svg_interpreter_ctx_t interp;
    g_forbid_heap = true;
    svg_interpreter_init(&interp, ir, sizeof(ir));
    assert(svg_interpreter_compile_svg(&interp, svg_rad, strlen(svg_rad)));
    svg_renderer_init(&g_rend, fb_a, 200, 140);
    svg_renderer_set_antialias(&g_rend, true);
    assert(svg_renderer_render_ir(&g_rend, ir, interp.out_len, 0x0000u));

    int max_dr5 = 0, max_dg6 = 0, max_db5 = 0;
    for (int y = 20; y < 120; ++y) {
        for (int x = 50; x < 150; ++x) {
            float dx = ((float)x + 0.5f) - 100.0f;
            float dy = ((float)y + 0.5f) - 70.0f;
            float dist = sqrtf(dx * dx + dy * dy);
            if (dist >= 48.0f) continue;
            float t = dist / 50.0f;
            int er = (int)(255.0f * (1.0f - t) + 0.5f);
            int eg = (int)(255.0f * (1.0f - t) + 0.5f);
            int eb = 255;
            uint16_t exp565 = pack_rgb565((uint8_t)er, (uint8_t)eg, (uint8_t)eb);
            uint16_t got565 = fb_a[y * 200 + x];
            int dr5 = abs((int)(got565 >> 11) - (int)(exp565 >> 11));
            int dg6 = abs((int)((got565 >> 5) & 0x3Fu) - (int)((exp565 >> 5) & 0x3Fu));
            int db5 = abs((int)(got565 & 0x1Fu) - (int)(exp565 & 0x1Fu));
            if (dr5 > max_dr5) max_dr5 = dr5;
            if (dg6 > max_dg6) max_dg6 = dg6;
            if (db5 > max_db5) max_db5 = db5;
        }
    }
    assert(max_dr5 <= 1 && max_dg6 <= 1 && max_db5 <= 1);

    /* バンド描画とのビット完全一致 */
    for (uint16_t by = 0; by < 140; by = (uint16_t)(by + 16u)) {
        uint16_t bh = (uint16_t)((by + 16u <= 140u) ? 16u : (140u - by));
        assert(svg_renderer_render_ir_band(&g_rend, ir, interp.out_len,
                                           fb_band + (size_t)by * 200u, by, bh, 200u, 0x0000u));
    }
    assert(memcmp(fb_a, fb_band, sizeof(fb_a)) == 0);

    /* 2. focal radialGradient + spreadMethod(reflect/repeat) + gradientTransform + xlink:href + currentColor + rgb(%) */
    const char *svg_ext =
        "<svg viewBox='0 0 200 140'>"
        "  <defs>"
        "    <linearGradient id='base'>"
        "      <stop offset='0' stop-color='#ff0000'/>"
        "      <stop offset='1' stop-color='#0000ff'/>"
        "    </linearGradient>"
        "    <linearGradient id='rep' xlink:href='#base' x1='0' y1='0' x2='0.5' y2='0' spreadMethod='reflect'/>"
        "    <linearGradient id='rot' xlink:href='#base' gradientTransform='rotate(90, 0.5, 0.5)'/>"
        "    <radialGradient id='foc' cx='0.5' cy='0.5' r='0.5' fx='0.25' fy='0.5'>"
        "      <stop offset='0' stop-color='#ffffff'/>"
        "      <stop offset='1' stop-color='#000000'/>"
        "    </radialGradient>"
        "  </defs>"
        "  <rect x='10' y='10' width='80' height='40' fill='url(#rep)'/>"
        "  <rect x='110' y='10' width='80' height='40' fill='url(#rot)'/>"
        "  <rect x='10' y='60' width='80' height='60' fill='url(#foc)'/>"
        "  <g color='#00cc88'>"
        "    <rect x='110' y='60' width='35' height='60' fill='currentColor'/>"
        "  </g>"
        "  <rect x='155' y='60' width='35' height='60' fill='rgb(100%, 50%, 0%)'/>"
        "</svg>";

    svg_interpreter_init(&interp, ir, sizeof(ir));
    assert(svg_interpreter_compile_svg(&interp, svg_ext, strlen(svg_ext)));
    svg_renderer_init(&g_rend, fb_a, 200, 140);
    svg_renderer_set_antialias(&g_rend, true);
    assert(svg_renderer_render_ir(&g_rend, ir, interp.out_len, 0x0000u));

    uint8_t r, g, b;
    /* reflect (x2=0.5): x=11 は赤, x=50 (t=1.0) は青, x=88 (t≈2.0 -> 0.0) は再び赤 */
    rgb565_to_rgb888(fb_a[30 * 200 + 11], &r, &g, &b); assert(r > 220 && b < 40);
    rgb565_to_rgb888(fb_a[30 * 200 + 50], &r, &g, &b); assert(b > 220 && r < 40);
    rgb565_to_rgb888(fb_a[30 * 200 + 88], &r, &g, &b); assert(r > 220 && b < 40);

    /* rotate(90, 0.5, 0.5): 上端 y=11 は赤, 下端 y=48 は青 */
    rgb565_to_rgb888(fb_a[11 * 200 + 150], &r, &g, &b); assert(r > 220 && b < 40);
    rgb565_to_rgb888(fb_a[48 * 200 + 150], &r, &g, &b); assert(b > 220 && r < 40);

    /* focal point fx=0.25 -> 左寄り x=30 が白に近く、右寄り x=75 より明るい */
    uint8_t rf, gf, bf, rr, gr, br;
    rgb565_to_rgb888(fb_a[90 * 200 + 30], &rf, &gf, &bf);
    rgb565_to_rgb888(fb_a[90 * 200 + 75], &rr, &gr, &br);
    assert(rf > 220 && rf > rr + 100);

    /* currentColor = #00cc88 */
    assert(fb_a[90 * 200 + 125] == pack_rgb565(0x00u, 0xCCu, 0x88u));
    /* rgb(100%, 50%, 0%) = (255, 128, 0) */
    rgb565_to_rgb888(fb_a[90 * 200 + 170], &r, &g, &b);
    assert(r > 240 && g > 115 && g < 140 && b < 10);

    /* 3. 不正 IR ガード (IR_OP_SET_FILL_RADIAL_GRAD 切り詰め) */
    uint8_t bad_rad[] = { IR_OP_SET_FILL_RADIAL_GRAD, 0, 0, 0 };
    assert(!svg_renderer_render_ir(&g_rend, bad_rad, sizeof(bad_rad), 0x0000u));
    g_forbid_heap = false;

    printf("[PASS] 20. radialGradient (focal/spreadMethod/gradientTransform/href, max diff=%d/%d/%d <= 1) + currentColor/rgb(%%) verified.\n",
           max_dr5, max_dg6, max_db5);
}


static void test_svg_mask_arbitrary_shapes(void) {
    static uint8_t ir[16384];
    static uint16_t fb_a[200 * 120];
    static uint16_t fb_band[200 * 120];

    /* 1. 白地 + 黒丸くり抜きマスク + グラデーションソフトフェードマスク */
    const char *svg_mask =
        "<svg viewBox='0 0 200 120'>"
        "  <defs>"
        "    <mask id='cutout'>"
        "      <rect x='10' y='10' width='80' height='100' fill='#ffffff'/>"
        "      <circle cx='50' cy='60' r='22' fill='#000000'/>"
        "    </mask>"
        "    <linearGradient id='fade' x1='0' y1='0' x2='1' y2='0'>"
        "      <stop offset='0' stop-color='#ffffff'/>"
        "      <stop offset='1' stop-color='#000000'/>"
        "    </linearGradient>"
        "    <mask id='soft'>"
        "      <rect x='110' y='10' width='80' height='100' fill='url(#fade)'/>"
        "    </mask>"
        "  </defs>"
        "  <rect x='0' y='0' width='200' height='120' fill='#ff0000' mask='url(#cutout)'/>"
        "  <rect x='110' y='10' width='80' height='100' fill='#00ff00' style='mask: url(#soft)'/>"
        "</svg>";

    svg_interpreter_ctx_t interp;
    g_forbid_heap = true;
    svg_interpreter_init(&interp, ir, sizeof(ir));
    assert(svg_interpreter_compile_svg(&interp, svg_mask, strlen(svg_mask)));

    for (int aa = 0; aa <= 1; ++aa) {
        svg_renderer_init(&g_rend, fb_a, 200, 120);
        svg_renderer_set_antialias(&g_rend, aa != 0);
        assert(svg_renderer_render_ir(&g_rend, ir, interp.out_len, 0x0000u));

        /* cutout: 白領域 (20, 20) は赤、黒丸内 (50, 60) とマスク外 (5, 60) は黒 */
        assert(fb_a[20 * 200 + 20] == pack_rgb565(255u, 0u, 0u));
        assert(fb_a[60 * 200 + 50] == 0x0000u);
        assert(fb_a[60 * 200 + 5]  == 0x0000u);

        /* soft fade: 左端 (112, 60) は明るい緑、中央 (150, 60) は中間緑、右端 (188, 60) は暗い緑 */
        uint8_t r1, g1, b1, r2, g2, b2, r3, g3, b3;
        rgb565_to_rgb888(fb_a[60 * 200 + 112], &r1, &g1, &b1);
        rgb565_to_rgb888(fb_a[60 * 200 + 150], &r2, &g2, &b2);
        rgb565_to_rgb888(fb_a[60 * 200 + 188], &r3, &g3, &b3);
        assert(g1 > 220 && g2 > 95 && g2 < 160 && g3 < 35);

        /* バンド描画とのビット完全一致 (band_h=12 > STRIP_H=8 も含めて検証) */
        for (uint16_t by = 0; by < 120; by = (uint16_t)(by + 12u)) {
            uint16_t bh = (uint16_t)((by + 12u <= 120u) ? 12u : (120u - by));
            assert(svg_renderer_render_ir_band(&g_rend, ir, interp.out_len,
                                               fb_band + (size_t)by * 200u, by, bh, 200u, 0x0000u));
        }
        assert(memcmp(fb_a, fb_band, sizeof(fb_a)) == 0);
    }

    /* 2. 不正 IR ガード: PUSH_MASK 切り詰め・長さ超過 */
    uint8_t bad_m1[] = { IR_OP_PUSH_MASK, 0x10 };
    assert(!svg_renderer_render_ir(&g_rend, bad_m1, sizeof(bad_m1), 0x0000u));
    uint8_t bad_m2[] = { IR_OP_PUSH_MASK, 0xFF, 0x00, 0x00 };
    assert(!svg_renderer_render_ir(&g_rend, bad_m2, sizeof(bad_m2), 0x0000u));
    g_forbid_heap = false;

    printf("[PASS] 21. Arbitrary-shape <mask> (cutout/gradient-fade/style, AA+bands+zero-heap) verified.\n");
}

/* =========================================================================
 * Test 22: Issue #39 (id 付き線の stroke-width スケール) + Issue #43 (上限超過通知 & <use> 内 animate)
 * ========================================================================= */
static bool single_anim_sink(const uint8_t *pkt, size_t pkt_len, void *user_arg) {
    return svg_renderer_apply_packet((svg_renderer_ctx_t *)user_arg, pkt, pkt_len);
}

static void load_scene_into_renderer(svg_renderer_ctx_t *r, uint8_t *slot_a, uint8_t *slot_b, size_t slot_cap,
                                     const uint8_t *ir, size_t ir_len) {
    static uint8_t pkt_buf[20480];
    svg_renderer_attach_ir_buffers(r, slot_a, slot_b, slot_cap);
    size_t plen = svg_interpreter_build_scene_packet(pkt_buf, sizeof(pkt_buf), ir, ir_len);
    assert(plen > 0 && svg_renderer_apply_packet(r, pkt_buf, plen));
    plen = ir_packet_pack(pkt_buf, sizeof(pkt_buf), IR_PKT_FRAME_COMMIT, 0, NULL, 0);
    assert(plen > 0 && svg_renderer_apply_packet(r, pkt_buf, plen));
}

static void test_issues_39_43_stroke_scale_and_anim_limits(void) {
    static uint8_t ir_a[16384], ir_b[16384], slot_a[16384], slot_b[16384];
    static uint16_t fb_a[200 * 120], fb_b[200 * 120];
    static svg_anim_timeline_t tl;
    uint8_t pkt_scratch[128];

    /* 1. Issue #39: id のあり・なしで拡大/回転/非等方拡大の線幅が完全一致 */
    const char *pairs[2][2] = {
        {
            "<svg viewBox='0 0 200 120'>"
            "<g transform='scale(2)'><path d='M20 30H80' stroke='#FFCC33' stroke-width='7' fill='none'/></g>"
            "</svg>",
            "<svg viewBox='0 0 200 120'>"
            "<g transform='scale(2)'><path id='p' d='M20 30H80' stroke='#FFCC33' stroke-width='7' fill='none'/></g>"
            "</svg>"
        },
        {
            "<svg viewBox='0 0 200 120'>"
            "<g transform='translate(40,20) rotate(25) scale(1.5,2.5)'>"
            "<path d='M0 10 L50 10' stroke='#33CCFF' stroke-width='5' fill='none'/>"
            "</g></svg>",
            "<svg viewBox='0 0 200 120'>"
            "<g transform='translate(40,20) rotate(25) scale(1.5,2.5)'>"
            "<path id='p2' d='M0 10 L50 10' stroke='#33CCFF' stroke-width='5' fill='none'/>"
            "</g></svg>"
        }
    };
    for (int pi = 0; pi < 2; ++pi) {
        svg_interpreter_ctx_t ia, ib;
        svg_interpreter_init(&ia, ir_a, sizeof(ir_a));
        svg_interpreter_init(&ib, ir_b, sizeof(ir_b));
        g_forbid_heap = true;
        assert(svg_interpreter_compile_svg(&ia, pairs[pi][0], strlen(pairs[pi][0])));
        assert(svg_interpreter_compile_svg(&ib, pairs[pi][1], strlen(pairs[pi][1])));
        svg_renderer_init(&g_rend, fb_a, 200, 120);
        svg_renderer_set_antialias(&g_rend, true);
        assert(svg_renderer_render_ir(&g_rend, ir_a, ia.out_len, 0x0000u));
        svg_renderer_init(&g_rend, fb_b, 200, 120);
        svg_renderer_set_antialias(&g_rend, true);
        assert(svg_renderer_render_ir(&g_rend, ir_b, ib.out_len, 0x0000u));
        g_forbid_heap = false;
        int diff_px = 0, max_ch = 0;
        for (size_t i = 0; i < 200u * 120u; ++i) {
            if (fb_a[i] != fb_b[i]) {
                diff_px++;
                uint8_t r0, g0, b0, r1, g1, b1;
                rgb565_to_rgb888(fb_a[i], &r0, &g0, &b0);
                rgb565_to_rgb888(fb_b[i], &r1, &g1, &b1);
                int dr = abs((int)r0 - (int)r1), dg = abs((int)g0 - (int)g1), db = abs((int)b0 - (int)b1);
                if (dr > max_ch) max_ch = dr;
                if (dg > max_ch) max_ch = dg;
                if (db > max_ch) max_ch = db;
            }
        }
        assert(diff_px <= 2 && max_ch <= 8);
    }

    /* 2. Issue #39: <animateTransform type='scale'> で線幅も図形と一緒に太くなり二重掛けされない */
    {
        const char *svg_anim_sc =
            "<svg viewBox='0 0 200 120'>"
            "<path id='sc' d='M20 30H60' stroke='#FF0000' stroke-width='4' fill='none'>"
            "  <animateTransform attributeName='transform' type='scale' from='1' to='3' dur='1s' fill='freeze'/>"
            "</path></svg>";
        const char *svg_static_sc =
            "<svg viewBox='0 0 200 120'>"
            "<path d='M20 30H60' transform='scale(3)' stroke='#FF0000' stroke-width='4' fill='none'/>"
            "</svg>";
        svg_interpreter_ctx_t ia, ib;
        svg_interpreter_init(&ia, ir_a, sizeof(ir_a));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ia, &tl);
        assert(svg_interpreter_compile_svg(&ia, svg_anim_sc, strlen(svg_anim_sc)));
        svg_renderer_init(&g_rend, fb_a, 200, 120);
        svg_renderer_set_antialias(&g_rend, true);
        load_scene_into_renderer(&g_rend, slot_a, slot_b, sizeof(slot_a), ir_a, ia.out_len);
        int sent = svg_anim_step(&tl, 1000.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend);
        assert(sent > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));

        svg_interpreter_init(&ib, ir_b, sizeof(ir_b));
        assert(svg_interpreter_compile_svg(&ib, svg_static_sc, strlen(svg_static_sc)));
        svg_renderer_init(&g_rend, fb_b, 200, 120);
        svg_renderer_set_antialias(&g_rend, true);
        assert(svg_renderer_render_ir(&g_rend, ir_b, ib.out_len, 0x0000u));
        assert(memcmp(fb_a, fb_b, sizeof(fb_a)) == 0);
    }

    /* 3. Issue #43: 動く円が 40 個 -> dropped_nodes == 8, dropped_tracks == 8 */
    {
        static char svg40[8192];
        size_t pos = (size_t)snprintf(svg40, sizeof(svg40), "<svg viewBox='0 0 200 120'>");
        for (int i = 0; i < 40; ++i) {
            pos += (size_t)snprintf(svg40 + pos, sizeof(svg40) - pos,
                "<circle cx='%d' cy='20' r='3' fill='#f00'>"
                "<animate attributeName='cx' from='%d' to='%d' dur='1s'/></circle>",
                i * 4, i * 4, i * 4 + 10);
        }
        pos += (size_t)snprintf(svg40 + pos, sizeof(svg40) - pos, "</svg>");
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir_a, sizeof(ir_a));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        assert(svg_interpreter_compile_svg(&ic, svg40, pos));
        assert(tl.node_count == SVG_ANIM_MAX_NODES);
        assert(tl.dropped_nodes == 40u - SVG_ANIM_MAX_NODES);
        assert(tl.dropped_tracks == 40u - SVG_ANIM_MAX_NODES);
    }

    /* 4. Issue #43: values が 16 個 (> 12) -> dropped_keys == 4, dropped_tracks == 1, トラック破棄 */
    {
        const char *svg_v16 =
            "<svg viewBox='0 0 200 120'>"
            "<circle cx='10' cy='60' r='8' fill='#0f0'>"
            "  <animate attributeName='cx' dur='1s' values='10;20;30;40;50;60;70;80;90;100;110;120;130;140;150;160'/>"
            "</circle></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir_a, sizeof(ir_a));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        assert(svg_interpreter_compile_svg(&ic, svg_v16, strlen(svg_v16)));
        assert(tl.dropped_keys == 4u);
        assert(tl.dropped_tracks == 1u);
        assert(tl.track_count == 0u);
    }

    /* 4b. keyTimes と values の個数が違う動きは、SVG 1.1 のとおり無効。同じなら動く */
    {
        static const struct { const char *times; bool ok; } k[] = {
            { "0;.2;1", true }, { "0;.2;1;", true }, { "0;1", false }, { "0;.2;.5;1", false },
            { "0;1' calcMode='paced", true },
        };
        for (size_t i = 0u; i < sizeof(k) / sizeof(k[0]); ++i) {
            char svg[256];
            const int n = snprintf(svg, sizeof(svg), "<svg viewBox='0 0 200 120'><circle cx='10' cy='60' r='8' fill='#0f0'>"
                "<animate attributeName='opacity' dur='1s' values='0;1;0' keyTimes='%s'/></circle></svg>", k[i].times);
            svg_interpreter_ctx_t ic;
            svg_interpreter_init(&ic, ir_a, sizeof(ir_a));
            svg_anim_timeline_reset(&tl);
            svg_interpreter_set_anim_timeline(&ic, &tl);
            assert(svg_interpreter_compile_svg(&ic, svg, (size_t)n));
            assert(tl.track_count == (k[i].ok ? 1u : 0u) && tl.dropped_tracks == (k[i].ok ? 0u : 1u));
        }
    }

    /* 5. Issue #43: id だけの静的部品が 40 個あっても、動く部品 1 個が動く (dropped_nodes == 0) */
    {
        static char svg_id40[4096];
        size_t pos = (size_t)snprintf(svg_id40, sizeof(svg_id40), "<svg viewBox='0 0 200 120'>");
        for (int i = 0; i < 40; ++i) {
            pos += (size_t)snprintf(svg_id40 + pos, sizeof(svg_id40) - pos,
                "<rect id='s%d' x='%d' y='5' width='3' height='3' fill='#444'/>", i, i * 4);
        }
        pos += (size_t)snprintf(svg_id40 + pos, sizeof(svg_id40) - pos,
            "<circle id='mover' cx='20' cy='60' r='10' fill='#00FF00'>"
            "<animate attributeName='cx' from='20' to='150' dur='1s' fill='freeze'/></circle></svg>");
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir_a, sizeof(ir_a));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        assert(svg_interpreter_compile_svg(&ic, svg_id40, pos));
        assert(tl.dropped_nodes == 0u);
        assert(tl.node_count == 1u);
        assert(tl.track_count == 1u);
        svg_renderer_init(&g_rend, fb_a, 200, 120);
        load_scene_into_renderer(&g_rend, slot_a, slot_b, sizeof(slot_a), ir_a, ic.out_len);
        assert(svg_anim_step(&tl, 1000.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        assert(fb_a[60u * 200u + 150u] == 0x07E0u); /* 緑が x=150 に移動 */
        assert(fb_a[60u * 200u + 20u] == 0x0000u);  /* 元の x=20 は背景 */
    }

    /* 6. Issue #43: <use> の中の <animateTransform> が動作する */
    {
        const char *svg_use_anim =
            "<svg viewBox='0 0 200 120'>"
            "<defs><circle id='dot' cx='20' cy='60' r='10' fill='#0000FF'/></defs>"
            "<use href='#dot'>"
            "  <animateTransform attributeName='transform' type='translate' from='0 0' to='120 0' dur='1s' fill='freeze'/>"
            "</use></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir_a, sizeof(ir_a));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        g_forbid_heap = true;
        assert(svg_interpreter_compile_svg(&ic, svg_use_anim, strlen(svg_use_anim)));
        assert(tl.node_count == 1u && tl.track_count == 1u && tl.dropped_nodes == 0u);
        svg_renderer_init(&g_rend, fb_a, 200, 120);
        load_scene_into_renderer(&g_rend, slot_a, slot_b, sizeof(slot_a), ir_a, ic.out_len);
        assert(svg_anim_step(&tl, 1000.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        g_forbid_heap = false;
        assert(fb_a[60u * 200u + 140u] == 0x001Fu); /* 青が x=20+120=140 に移動 */
        assert(fb_a[60u * 200u + 20u] == 0x0000u);
    }

    printf("[PASS] 22. Issues #39/#43 (id stroke-width scale, anim dropped counters, values>12 discard, 40 static ids & <use> animate) verified.\n");
}

/* =========================================================================
 * Test 23: Issue #40 (<g> の opacity/visibility/fill アニメ、親 opacity 継承、入れ子 <g> 乗算)
 * ========================================================================= */
static void test_issue_40_group_style_animation(void) {
    static uint8_t ir[16384], slot_a[16384], slot_b[16384];
    static uint16_t fb[200 * 120];
    static svg_anim_timeline_t tl;
    uint8_t pkt_scratch[128];
    uint8_t r, g, b;

    /* 1. <g> の opacity アニメで子の赤・緑が黒にならず、色相を保ったまま薄くなる */
    {
        const char *svg =
            "<svg viewBox='0 0 200 120'>"
            "<g>"
            "  <circle cx='60' cy='60' r='30' fill='#FF0000'/>"
            "  <circle cx='140' cy='60' r='30' fill='#00FF00'/>"
            "  <animate attributeName='opacity' values='1;0.5' dur='1s' fill='freeze'/>"
            "</g></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        g_forbid_heap = true;
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        svg_renderer_init(&g_rend, fb, 200, 120);
        load_scene_into_renderer(&g_rend, slot_a, slot_b, sizeof(slot_a), ir, ic.out_len);
        assert(svg_anim_step(&tl, 1000.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        g_forbid_heap = false;
        rgb565_to_rgb888(fb[60u * 200u + 60u], &r, &g, &b);
        assert(r >= 115 && r <= 140 && g < 10 && b < 10);
        rgb565_to_rgb888(fb[60u * 200u + 140u], &r, &g, &b);
        assert(g >= 115 && g <= 140 && r < 10 && b < 10);
    }

    /* 2. <g> の visibility アニメで子の赤・緑が黒にならず点滅する */
    {
        const char *svg =
            "<svg viewBox='0 0 200 120'>"
            "<g>"
            "  <circle cx='60' cy='60' r='30' fill='#FF0000'/>"
            "  <circle cx='140' cy='60' r='30' fill='#00FF00'/>"
            "  <animate attributeName='visibility' values='hidden;visible' dur='1s' fill='freeze'/>"
            "</g></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        svg_renderer_init(&g_rend, fb, 200, 120);
        load_scene_into_renderer(&g_rend, slot_a, slot_b, sizeof(slot_a), ir, ic.out_len);
        assert(svg_anim_step(&tl, 0.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        assert(fb[60u * 200u + 60u] == 0x0000u && fb[60u * 200u + 140u] == 0x0000u);
        assert(svg_anim_step(&tl, 800.0f, false, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        assert(fb[60u * 200u + 60u] == 0xF800u && fb[60u * 200u + 140u] == 0x07E0u);
    }

    /* 3. <g> の fill アニメ: 自分の fill を持つ子は変わらず、継承する子だけ変わる */
    {
        const char *svg =
            "<svg viewBox='0 0 200 120'>"
            "<g fill='#FF0000'>"
            "  <circle cx='60' cy='60' r='30' fill='#00FF00'/>"
            "  <circle cx='140' cy='60' r='30'/>"
            "  <animate attributeName='fill' from='#FF0000' to='#0000FF' dur='1s' fill='freeze'/>"
            "</g></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        svg_renderer_init(&g_rend, fb, 200, 120);
        load_scene_into_renderer(&g_rend, slot_a, slot_b, sizeof(slot_a), ir, ic.out_len);
        assert(svg_anim_step(&tl, 1000.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        assert(fb[60u * 200u + 60u] == 0x07E0u);
        assert(fb[60u * 200u + 140u] == 0x001Fu);
    }

    /* 4. 静的 <g opacity='0.5'> の中の円が opacity アニメしても親の 0.5 が掛かる */
    {
        const char *svg =
            "<svg viewBox='0 0 200 120'>"
            "<g opacity='0.5'>"
            "  <circle cx='100' cy='60' r='30' fill='#FF0000'>"
            "    <animate attributeName='opacity' from='1' to='0.5' dur='1s' fill='freeze'/>"
            "  </circle>"
            "</g></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        svg_renderer_init(&g_rend, fb, 200, 120);
        load_scene_into_renderer(&g_rend, slot_a, slot_b, sizeof(slot_a), ir, ic.out_len);
        assert(svg_anim_step(&tl, 1000.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        rgb565_to_rgb888(fb[60u * 200u + 100u], &r, &g, &b);
        assert(r >= 52 && r <= 76 && g < 10 && b < 10);
    }

    /* 5. 入れ子 <g> で親子の両方が opacity を動かすと乗算になる (0.5 * 0.5 = 0.25) */
    {
        const char *svg =
            "<svg viewBox='0 0 200 120'>"
            "<g>"
            "  <animate attributeName='opacity' from='1' to='0.5' dur='1s' fill='freeze'/>"
            "  <g>"
            "    <animate attributeName='opacity' from='1' to='0.5' dur='1s' fill='freeze'/>"
            "    <circle cx='100' cy='60' r='30' fill='#00FF00'/>"
            "  </g>"
            "</g></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        svg_renderer_init(&g_rend, fb, 200, 120);
        load_scene_into_renderer(&g_rend, slot_a, slot_b, sizeof(slot_a), ir, ic.out_len);
        assert(svg_anim_step(&tl, 1000.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        rgb565_to_rgb888(fb[60u * 200u + 100u], &r, &g, &b);
        assert(g >= 52 && g <= 76 && r < 10 && b < 10);
    }

    printf("[PASS] 23. Issue #40 (<g> opacity/visibility/fill anim, parent opacity inheritance & nested <g> multiply) verified.\n");
}

/* =========================================================================
 * Test 24: Issue #41 (begin 連鎖/前方参照/循環/リスト、repeatDur、accumulate="sum"、読めない begin)
 * ========================================================================= */
static void test_issue_41_anim_timing(void) {
    static uint8_t ir[16384], slot_a[16384], slot_b[16384];
    static uint16_t fb[200 * 120];
    static svg_anim_timeline_t tl;
    uint8_t pkt_scratch[128];

    /* 1. begin="a1.end+0.5s" + 前方参照 (b が後ろの行の a1 を指す) */
    {
        const char *svg =
            "<svg viewBox='0 0 200 120'>"
            "<circle id='b_c' cx='20' cy='80' r='8' fill='#00FF00'>"
            "  <animate id='b1' attributeName='cx' from='20' to='120' begin='a1.end+0.5s' dur='1s' fill='freeze'/>"
            "</circle>"
            "<circle id='a_c' cx='20' cy='30' r='8' fill='#FF0000'>"
            "  <animate id='a1' attributeName='cx' from='20' to='120' begin='0s' dur='1s' fill='freeze'/>"
            "</circle></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        assert(tl.track_count == 2u);
        assert(tl.tracks[0].begin_count == 1u && fabsf(tl.tracks[0].begin_times[0] - 1500.0f) < 1e-2f);
        svg_renderer_init(&g_rend, fb, 200, 120);
        load_scene_into_renderer(&g_rend, slot_a, slot_b, sizeof(slot_a), ir, ic.out_len);
        /* t=1000ms: a1 は 120 到達済み、b1 はまだ開始前 (20) */
        assert(svg_anim_step(&tl, 1000.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        assert(fb[30u * 200u + 120u] == 0xF800u);
        assert(fb[80u * 200u + 20u] == 0x07E0u);
        /* t=2500ms: b1 も 120 到達 */
        assert(svg_anim_step(&tl, 2500.0f, false, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        assert(fb[80u * 200u + 120u] == 0x07E0u);
    }

    /* 2. begin="0s;2s" (2 秒でもう一度動く) */
    {
        const char *svg =
            "<svg viewBox='0 0 200 120'>"
            "<circle cx='20' cy='60' r='8' fill='#0000FF'>"
            "  <animate attributeName='cx' from='20' to='120' begin='0s;2s' dur='1s'/>"
            "</circle></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        assert(tl.tracks[0].begin_count == 2u);
        ir_matrix2d_t xf;
        /* t=1500ms: 1 回目終了済み(fill=remove)なので 0 変位 */
        assert(svg_anim_eval_node(&tl, 0, 1500.0f, &xf, NULL));
        assert(fabsf(Q16_16_TO_FLOAT(xf.tx)) < 1e-2f);
        /* t=2500ms: 2 回目の真ん中 (+50px) */
        assert(svg_anim_eval_node(&tl, 0, 2500.0f, &xf, NULL));
        assert(fabsf(Q16_16_TO_FLOAT(xf.tx) - 50.0f) < 0.5f);
    }

    /* 3. repeatDur="3s" + accumulate="sum" */
    {
        const char *svg =
            "<svg viewBox='0 0 200 120'>"
            "<circle cx='10' cy='60' r='5' fill='#FF0000'>"
            "  <animateTransform attributeName='transform' type='translate' from='0 0' to='30 0' dur='1s' repeatDur='3s' accumulate='sum' fill='freeze'/>"
            "</circle></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        ir_matrix2d_t xf;
        /* t=1500ms (2周目半分): 30 + 15 = 45 */
        assert(svg_anim_eval_node(&tl, 0, 1500.0f, &xf, NULL));
        assert(fabsf(Q16_16_TO_FLOAT(xf.tx) - 45.0f) < 0.5f);
        /* t=3500ms (3秒終了後 freeze): 90 */
        assert(svg_anim_eval_node(&tl, 0, 3500.0f, &xf, NULL));
        assert(fabsf(Q16_16_TO_FLOAT(xf.tx) - 90.0f) < 0.5f);
    }

    /* 4. 読めない begin="click" や循環 begin は開始しない */
    {
        const char *svg =
            "<svg viewBox='0 0 200 120'>"
            "<circle cx='20' cy='30' r='5' fill='#F00'>"
            "  <animate attributeName='cx' from='20' to='100' begin='click' dur='1s' fill='freeze'/>"
            "</circle>"
            "<circle cx='20' cy='60' r='5' fill='#0F0'>"
            "  <animate id='c1' attributeName='cx' from='20' to='100' begin='c2.end' dur='1s' fill='freeze'/>"
            "</circle>"
            "<circle cx='20' cy='90' r='5' fill='#00F'>"
            "  <animate id='c2' attributeName='cx' from='20' to='100' begin='c1.end' dur='1s' fill='freeze'/>"
            "</circle></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        assert(tl.track_count == 3u);
        for (size_t i = 0; i < 3u; ++i) {
            assert(tl.tracks[i].begin_count == 0u);
            ir_matrix2d_t xf;
            assert(svg_anim_eval_node(&tl, i, 500.0f, &xf, NULL));
            assert(fabsf(Q16_16_TO_FLOAT(xf.tx)) < 1e-2f);
        }
    }

    printf("[PASS] 24. Issue #41 (begin chains/forward-ref/cycles/lists, repeatDur, accumulate=sum & unparseable begin) verified.\n");
}


/* =========================================================================
 * Test 25: Issue #42 (<animateMotion path/mpath/rotate=auto>, SVG 1.1 合成順,
 *                     <circle r>, <rect width/height>)
 * ========================================================================= */
static void test_issue_42_motion_and_geom_animation(void) {
    static uint8_t ir[16384], slot_a[16384], slot_b[16384];
    static uint16_t fb[100 * 100];
    static svg_anim_timeline_t tl;
    uint8_t pkt_scratch[128];

    /* 1. <animateMotion path="M10,10 L90,50"> 斜め配線に沿う電子移動 */
    {
        const char *svg =
            "<svg viewBox='0 0 100 100'>"
            "<circle cx='0' cy='0' r='5' fill='#00FF00'>"
            "  <animateMotion path='M10,10 L90,50' dur='1s' fill='freeze'/>"
            "</circle></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        g_forbid_heap = true;
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        assert(tl.node_count == 1u && tl.track_count == 1u && tl.motion_path_count == 1u);
        svg_renderer_init(&g_rend, fb, 100, 100);
        load_scene_into_renderer(&g_rend, slot_a, slot_b, sizeof(slot_a), ir, ic.out_len);

        assert(svg_anim_step(&tl, 0.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        assert(fb[10u * 100u + 10u] == 0x07E0u);
        assert(fb[30u * 100u + 50u] == 0x0000u);

        assert(svg_anim_step(&tl, 500.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        assert(fb[30u * 100u + 50u] == 0x07E0u);
        assert(fb[10u * 100u + 10u] == 0x0000u);

        assert(svg_anim_step(&tl, 1000.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        assert(fb[50u * 100u + 90u] == 0x07E0u);
        g_forbid_heap = false;
    }

    /* 2. <mpath href="#curve"/> + rotate="auto" (曲線上の位置と接線回転) */
    {
        const char *svg =
            "<svg viewBox='0 0 100 100'>"
            "<defs><path id='curve' d='M20,80 Q50,20 80,80'/></defs>"
            "<rect x='-6' y='-2' width='12' height='4' fill='#FF0000'>"
            "  <animateMotion dur='1s' rotate='auto' fill='freeze'>"
            "    <mpath href='#curve'/>"
            "  </animateMotion>"
            "</rect></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        assert(tl.node_count == 1u && tl.track_count == 1u && tl.motion_path_count == 1u);

        ir_matrix2d_t xf0, xf5, xf10;
        assert(svg_anim_eval_node(&tl, 0, 0.0f, &xf0, NULL));
        assert(svg_anim_eval_node(&tl, 0, 500.0f, &xf5, NULL));
        assert(svg_anim_eval_node(&tl, 0, 1000.0f, &xf10, NULL));
        /* t=0: (20, 80) で右上向き (b = sin < -0.5) */
        assert(fabsf(Q16_16_TO_FLOAT(xf0.tx) - 20.0f) < 1.0f);
        assert(fabsf(Q16_16_TO_FLOAT(xf0.ty) - 80.0f) < 1.0f);
        assert(Q16_16_TO_FLOAT(xf0.b) < -0.5f);
        /* t=500ms: 頂点 (50, 50) 付近で水平 (a = cos > 0.9, |b| < 0.3) */
        assert(fabsf(Q16_16_TO_FLOAT(xf5.tx) - 50.0f) < 2.0f);
        assert(fabsf(Q16_16_TO_FLOAT(xf5.ty) - 50.0f) < 2.0f);
        assert(Q16_16_TO_FLOAT(xf5.a) > 0.9f && fabsf(Q16_16_TO_FLOAT(xf5.b)) < 0.3f);
        /* t=1000ms: (80, 80) で右下向き (b = sin > 0.5) */
        assert(fabsf(Q16_16_TO_FLOAT(xf10.tx) - 80.0f) < 1.0f);
        assert(fabsf(Q16_16_TO_FLOAT(xf10.ty) - 80.0f) < 1.0f);
        assert(Q16_16_TO_FLOAT(xf10.b) > 0.5f);
    }

    /* 3. SVG 1.1 §19.2.12 合成順: animateMotion が先に出ても animateTransform に右乗算される */
    {
        const char *svg =
            "<svg viewBox='0 0 100 100'>"
            "<rect x='-2' y='-2' width='4' height='4' fill='#0000FF'>"
            "  <animateMotion path='M0,0 L40,0' dur='1s' fill='freeze'/>"
            "  <animateTransform attributeName='transform' type='rotate' from='90' to='90' dur='1s' fill='freeze'/>"
            "</rect></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        ir_matrix2d_t xf;
        assert(svg_anim_eval_node(&tl, 0, 1000.0f, &xf, NULL));
        /* Rotate(90) * Translate(40, 0) => tx = 0, ty = 40 */
        assert(fabsf(Q16_16_TO_FLOAT(xf.tx) - 0.0f) < 0.5f);
        assert(fabsf(Q16_16_TO_FLOAT(xf.ty) - 40.0f) < 0.5f);
    }

    /* 4. <circle r> 拡大波 & <rect width/height> 電圧・電池バー (width=0 起点含む) */
    {
        const char *svg =
            "<svg viewBox='0 0 100 100'>"
            "<circle cx='40' cy='40' r='5' fill='#FF0000'>"
            "  <animate attributeName='r' from='5' to='20' dur='1s' fill='freeze'/>"
            "</circle>"
            "<rect x='10' y='70' width='0' height='12' fill='#00FF00'>"
            "  <animate attributeName='width' from='0' to='60' dur='1s' fill='freeze'/>"
            "</rect>"
            "<rect x='85' y='20' width='10' height='10' fill='#0000FF'>"
            "  <animate attributeName='height' from='10' to='40' dur='1s' fill='freeze'/>"
            "</rect></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        g_forbid_heap = true;
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        assert(tl.node_count == 3u && tl.track_count == 3u);
        svg_renderer_init(&g_rend, fb, 100, 100);
        load_scene_into_renderer(&g_rend, slot_a, slot_b, sizeof(slot_a), ir, ic.out_len);

        /* t=0: circle r=5, rect width=0, rect height=10 */
        assert(svg_anim_step(&tl, 0.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        assert(fb[40u * 100u + 40u] == 0xF800u);
        assert(fb[40u * 100u + 55u] == 0x0000u);
        assert(fb[76u * 100u + 15u] == 0x0000u);
        assert(fb[25u * 100u + 90u] == 0x001Fu);
        assert(fb[50u * 100u + 90u] == 0x0000u);

        /* t=500ms: rect width=30 (x=10..40) */
        assert(svg_anim_step(&tl, 500.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        assert(fb[76u * 100u + 35u] == 0x07E0u);
        assert(fb[76u * 100u + 45u] == 0x0000u);

        /* t=1000ms: circle r=20 (center 40,40 -> x=20..60), rect width=60 (x=10..70), rect height=40 (y=20..60) */
        assert(svg_anim_step(&tl, 1000.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        assert(fb[40u * 100u + 55u] == 0xF800u);
        assert(fb[40u * 100u + 62u] == 0x0000u);
        assert(fb[76u * 100u + 65u] == 0x07E0u);
        assert(fb[76u * 100u + 75u] == 0x0000u);
        assert(fb[76u * 100u + 8u]  == 0x0000u);
        assert(fb[55u * 100u + 90u] == 0x001Fu);
        assert(fb[18u * 100u + 90u] == 0x0000u);
        g_forbid_heap = false;
    }

    printf("[PASS] 25. Issue #42 (<animateMotion path/mpath/rotate=auto>, SVG 1.1 order, <circle r> & <rect width/height>) verified.\n");
}


/* =========================================================================
 * Test 26: 動的 <clipPath> / <mask> アニメーション (ワイプ・スポットライト・
 *          帯分割等価・dirty-rect bit-exact・共有マスク重複防止・ゼロヒープ)
 * ========================================================================= */
static void test_animated_mask_and_clip_path(void) {
    static uint8_t ir[16384], slot_a[16384], slot_b[16384];
    static uint16_t fb_full[120 * 80], fb_dirty[120 * 80], fb_band[120 * 80];
    static svg_anim_timeline_t tl;
    uint8_t pkt_scratch[128];

    /* 1. 動的 <clipPath>: 横スライドするワイプ + 拡大スポットライト (<circle r>) */
    {
        const char *svg =
            "<svg viewBox='0 0 120 80'>"
            "<defs>"
            "  <clipPath id='wipe'>"
            "    <rect x='0' y='0' width='40' height='80'>"
            "      <animate attributeName='x' from='0' to='80' dur='1s' fill='freeze'/>"
            "    </rect>"
            "  </clipPath>"
            "</defs>"
            "<rect x='0' y='0' width='120' height='80' fill='#FF0000' clip-path='url(#wipe)'/>"
            "</svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        g_forbid_heap = true;
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        assert(tl.node_count == 1u && tl.track_count == 1u);

        svg_renderer_init(&g_rend, fb_dirty, 120, 80);
        svg_renderer_set_antialias(&g_rend, true);
        load_scene_into_renderer(&g_rend, slot_a, slot_b, sizeof(slot_a), ir, ic.out_len);

        /* t=0: x=0..40 が赤、x=100 は黒 */
        assert(svg_anim_step(&tl, 0.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_changes(&g_rend, 0x0000u, NULL));
        assert(fb_dirty[40u * 120u + 20u] == 0xF800u);
        assert(fb_dirty[40u * 120u + 100u] == 0x0000u);

        /* t=1000ms: x=80..120 が赤、x=20 は黒 (dirty-rect 更新と全画面描画が bit-exact) */
        assert(svg_anim_step(&tl, 1000.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        svg_rect_t dr;
        assert(svg_renderer_render_changes(&g_rend, 0x0000u, &dr));
        assert(dr.w > 0u && dr.h > 0u);
        assert(fb_dirty[40u * 120u + 20u] == 0x0000u);
        assert(fb_dirty[40u * 120u + 100u] == 0xF800u);

        /* 全画面フル描画と bit-exact 一致を確認 */
        g_rend.framebuffer = fb_full;
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        assert(memcmp(fb_dirty, fb_full, sizeof(fb_full)) == 0);

        /* 10px 帯分割レンダリングとの bit-exact 一致 */
        memset(fb_band, 0, sizeof(fb_band));
        for (uint16_t y = 0; y < 80; y = (uint16_t)(y + 10u)) {
            assert(svg_renderer_render_active_band(&g_rend, fb_band + (size_t)y * 120u, y, 10u, 120u, 0x0000u));
        }
        assert(memcmp(fb_band, fb_full, sizeof(fb_full)) == 0);
        g_forbid_heap = false;
    }

    /* 2. 動的 <mask>: 移動する白スポットライト + opacity フェード + 帯分割 & dirty-rect bit-exact */
    {
        const char *svg =
            "<svg viewBox='0 0 120 80'>"
            "<defs>"
            "  <mask id='spot'>"
            "    <rect x='0' y='0' width='120' height='80' fill='#000000'/>"
            "    <circle id='hole' cx='25' cy='40' r='18' fill='#FFFFFF'>"
            "      <animate attributeName='cx' from='25' to='95' dur='1s' fill='freeze'/>"
            "      <animate attributeName='opacity' from='1' to='0.5' dur='1s' fill='freeze'/>"
            "    </circle>"
            "  </mask>"
            "</defs>"
            "<rect x='0' y='0' width='120' height='80' fill='#00FF00' mask='url(#spot)'/>"
            "</svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        g_forbid_heap = true;
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        assert(tl.node_count == 1u && tl.track_count == 2u);

        svg_renderer_init(&g_rend, fb_dirty, 120, 80);
        svg_renderer_set_antialias(&g_rend, true);
        load_scene_into_renderer(&g_rend, slot_a, slot_b, sizeof(slot_a), ir, ic.out_len);

        /* t=0: (25, 40) が純緑、(95, 40) は黒 */
        assert(svg_anim_step(&tl, 0.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_changes(&g_rend, 0x0000u, NULL));
        assert(fb_dirty[40u * 120u + 25u] == 0x07E0u);
        assert(fb_dirty[40u * 120u + 95u] == 0x0000u);

        /* t=1000ms: (25, 40) は黒、(95, 40) は半輝度の緑 (opacity=0.5) */
        assert(svg_anim_step(&tl, 1000.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        svg_rect_t dr;
        assert(svg_renderer_render_changes(&g_rend, 0x0000u, &dr));
        assert(dr.w > 0u && dr.h > 0u);
        assert(fb_dirty[40u * 120u + 25u] == 0x0000u);
        uint8_t r, g, b;
        rgb565_to_rgb888(fb_dirty[40u * 120u + 95u], &r, &g, &b);
        assert(r < 10u && g > 110u && g < 145u && b < 10u);

        /* 全画面フル描画 & 10px 帯分割と bit-exact 一致 */
        g_rend.framebuffer = fb_full;
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        assert(memcmp(fb_dirty, fb_full, sizeof(fb_full)) == 0);

        memset(fb_band, 0, sizeof(fb_band));
        for (uint16_t y = 0; y < 80; y = (uint16_t)(y + 10u)) {
            assert(svg_renderer_render_active_band(&g_rend, fb_band + (size_t)y * 120u, y, 10u, 120u, 0x0000u));
        }
        assert(memcmp(fb_band, fb_full, sizeof(fb_full)) == 0);
        g_forbid_heap = false;
    }

    /* 3. 同一 id 付きアニメ <mask> を 2 要素で共有してもトラック重複しない */
    {
        const char *svg =
            "<svg viewBox='0 0 120 80'>"
            "<defs>"
            "  <mask id='shared_m'>"
            "    <rect id='mbar' x='0' y='0' width='20' height='80' fill='#FFFFFF'>"
            "      <animate attributeName='x' from='0' to='80' dur='1s' fill='freeze'/>"
            "    </rect>"
            "  </mask>"
            "</defs>"
            "<rect x='0' y='0' width='120' height='40' fill='#FF0000' mask='url(#shared_m)'/>"
            "<rect x='0' y='40' width='120' height='40' fill='#0000FF' mask='url(#shared_m)'/>"
            "</svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_anim_timeline_reset(&tl);
        svg_interpreter_set_anim_timeline(&ic, &tl);
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        assert(tl.node_count == 1u && tl.track_count == 1u);
        svg_renderer_init(&g_rend, fb_full, 120, 80);
        load_scene_into_renderer(&g_rend, slot_a, slot_b, sizeof(slot_a), ir, ic.out_len);
        assert(svg_anim_step(&tl, 1000.0f, true, true, pkt_scratch, sizeof(pkt_scratch), single_anim_sink, &g_rend) > 0);
        assert(svg_renderer_render_active(&g_rend, 0x0000u));
        assert(fb_full[20u * 120u + 90u] == 0xF800u);
        assert(fb_full[60u * 120u + 90u] == 0x001Fu);
        assert(fb_full[20u * 120u + 10u] == 0x0000u);
        assert(fb_full[60u * 120u + 10u] == 0x0000u);
    }

    printf("[PASS] 26. Animated <clipPath> & <mask> (wipe/spotlight/opacity, shared mask, AA+bands+dirty-rect+zero-heap) verified.\n");
}


/* =========================================================================
 * Test 27: Issue #49 (横長図形での斜め objectBoundingBox linearGradient /
 *                     異方性 gradientTransform での等色線直交補正)
 * ========================================================================= */
static void test_issue_49_obbox_diagonal_linear_gradient(void) {
    static uint8_t ir[8192];
    static uint16_t fb[400 * 240];
    uint8_t r, g, b;

    /* 1. 横長 340x180 矩形に (0,0)->(1,1) の斜め linearGradient (0:#F00, 0.5:#FF0, 1:#00F) */
    {
        const char *svg =
            "<svg viewBox='0 0 400 240'>"
            "<defs><linearGradient id='g' x1='0' y1='0' x2='1' y2='1'>"
            "  <stop offset='0' stop-color='#FF0000'/>"
            "  <stop offset='0.5' stop-color='#FFFF00'/>"
            "  <stop offset='1' stop-color='#0000FF'/>"
            "</linearGradient></defs>"
            "<rect x='30' y='30' width='340' height='180' fill='url(#g)'/>"
            "</svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        svg_renderer_init(&g_rend, fb, 400, 240);
        g_forbid_heap = true;
        assert(svg_renderer_render_ir(&g_rend, ir, ic.out_len, 0x0000u));
        g_forbid_heap = false;

        /* 左上角付近 (32, 32): t ≈ 0 -> 赤 (#FF0000) */
        rgb565_to_rgb888(fb[32u * 400u + 32u], &r, &g, &b);
        assert(r > 230u && g < 30u && b < 20u);

        /* 右上角付近 (368, 32): 対角線上 (t ≈ 0.5) -> 黄色 (#FFFF00) になるべき */
        rgb565_to_rgb888(fb[32u * 400u + 368u], &r, &g, &b);
        assert(r > 230u && g > 230u && b < 25u);

        /* 左下角付近 (32, 208): 対角線上 (t ≈ 0.5) -> 黄色 (#FFFF00) になるべき */
        rgb565_to_rgb888(fb[208u * 400u + 32u], &r, &g, &b);
        assert(r > 230u && g > 230u && b < 25u);

        /* 右下角付近 (368, 208): t ≈ 1 -> 青 (#0000FF) */
        rgb565_to_rgb888(fb[208u * 400u + 368u], &r, &g, &b);
        assert(r < 25u && g < 25u && b > 230u);
    }

    /* 2. userSpaceOnUse + gradientTransform="scale(2, 0.5)" の異方性スケール */
    {
        const char *svg =
            "<svg viewBox='0 0 400 240'>"
            "<defs><linearGradient id='gu' gradientUnits='userSpaceOnUse' "
            "  x1='0' y1='0' x2='100' y2='100' gradientTransform='scale(3, 1)'>"
            "  <stop offset='0' stop-color='#FF0000'/>"
            "  <stop offset='0.5' stop-color='#00FF00'/>"
            "  <stop offset='1' stop-color='#0000FF'/>"
            "</linearGradient></defs>"
            "<rect x='0' y='0' width='300' height='100' fill='url(#gu)'/>"
            "</svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        svg_renderer_init(&g_rend, fb, 400, 240);
        assert(svg_renderer_render_ir(&g_rend, ir, ic.out_len, 0x0000u));

        /* (298, 2) は変換前 (99.3, 2) -> t ≈ 0.506 -> 緑 (#00FF00) */
        rgb565_to_rgb888(fb[2u * 400u + 298u], &r, &g, &b);
        assert(r < 25u && g > 230u && b < 25u);
        /* (2, 98) は変換前 (0.67, 98) -> t ≈ 0.493 -> 緑 (#00FF00) */
        rgb565_to_rgb888(fb[98u * 400u + 2u], &r, &g, &b);
        assert(r < 25u && g > 230u && b < 25u);
    }

    printf("[PASS] 27. Issue #49 (objectBoundingBox & anisotropic gradientTransform diagonal linearGradient) verified.\n");
}


/* =========================================================================
 * Test 28: Issue #50 (<use> + <symbol> の viewBox と width/height 適用)
 * ========================================================================= */
static void test_issue_50_use_symbol_viewbox(void) {
    static uint8_t ir[8192];
    static uint16_t fb[400 * 240];

    /* 1. 正方形 symbol (0 0 10 10) を x=200 y=60 width=100 height=100 で配置 */
    {
        const char *svg =
            "<svg viewBox='0 0 400 240'>"
            "<defs>"
            "  <symbol id='s' viewBox='0 0 10 10'>"
            "    <rect x='0' y='0' width='10' height='10' fill='#FF9933'/>"
            "  </symbol>"
            "</defs>"
            "<use href='#s' x='200' y='60' width='100' height='100'/>"
            "</svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        svg_renderer_init(&g_rend, fb, 400, 240);
        g_forbid_heap = true;
        assert(svg_renderer_render_ir(&g_rend, ir, ic.out_len, 0x0000u));
        g_forbid_heap = false;

        /* 100x100 の範囲内 (205..295, 65..155) が塗られ、外は黒 */
        assert(fb[65u * 400u + 205u] != 0x0000u);
        assert(fb[155u * 400u + 295u] != 0x0000u);
        assert(fb[65u * 400u + 195u] == 0x0000u);
        assert(fb[165u * 400u + 250u] == 0x0000u);
    }

    /* 2. 非正方形 symbol (viewBox='10 20 10 20') を width=100 height=100 で xMidYMid meet 配置 */
    {
        const char *svg =
            "<svg viewBox='0 0 400 240'>"
            "<defs>"
            "  <symbol id='tall' viewBox='10 20 10 20'>"
            "    <rect x='10' y='20' width='10' height='20' fill='#00FF00'/>"
            "  </symbol>"
            "</defs>"
            "<use href='#tall' x='50' y='40' width='100' height='100'/>"
            "</svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        svg_renderer_init(&g_rend, fb, 400, 240);
        assert(svg_renderer_render_ir(&g_rend, ir, ic.out_len, 0x0000u));

        /* s = 5 -> 50x100 が (50+25, 40) = (75..125, 40..140) に配置される */
        assert(fb[90u * 400u + 100u] == 0x07E0u);
        assert(fb[90u * 400u + 60u]  == 0x0000u);
        assert(fb[90u * 400u + 140u] == 0x0000u);
        assert(fb[45u * 400u + 100u] == 0x07E0u);
        assert(fb[135u * 400u + 100u] == 0x07E0u);
    }

    printf("[PASS] 28. Issue #50 (<use> with <symbol> viewBox & width/height xMidYMid meet) verified.\n");
}


/* =========================================================================
 * Test 29: Issue #51 (<marker> 矢印: marker-start/mid/end, orient=auto/auto-start-reverse)
 * ========================================================================= */
static void test_issue_51_svg_marker(void) {
    static uint8_t ir[16384];
    static uint16_t fb[400 * 240];

    /* 1. Issue #51 代表例: marker-end="url(#m)" orient="auto" markerUnits="strokeWidth" */
    {
        const char *svg =
            "<svg viewBox='0 0 400 240'>"
            "<defs>"
            "  <marker id='m' markerWidth='6' markerHeight='6' refX='5' refY='3' orient='auto'>"
            "    <path d='M0 0 L6 3 L0 6 Z' fill='#00FF00'/>"
            "  </marker>"
            "</defs>"
            "<path d='M40 120 H300' stroke='#FFCC33' stroke-width='10' fill='none' marker-end='url(#m)'/>"
            "</svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        svg_renderer_init(&g_rend, fb, 400, 240);
        g_forbid_heap = true;
        assert(svg_renderer_render_ir(&g_rend, ir, ic.out_len, 0x0000u));
        g_forbid_heap = false;

        /* 先端 (300 + 1*10 = 310, 120) 手前 (304, 120) が緑、根元 (260, 100) 付近も緑 */
        assert(fb[120u * 400u + 305u] == 0x07E0u);
        assert(fb[102u * 400u + 260u] == 0x07E0u);
        assert(fb[138u * 400u + 260u] == 0x07E0u);
        /* 矢印先端より右 (315, 120) は黒 */
        assert(fb[120u * 400u + 315u] == 0x0000u);
    }

    /* 2. auto-start-reverse: 上向き縦線 (200,180)->(200,60) の両端が逆向き矢印 */
    {
        const char *svg =
            "<svg viewBox='0 0 400 240'>"
            "<defs>"
            "  <marker id='arr' viewBox='0 0 10 10' refX='5' refY='5' "
            "          markerWidth='4' markerHeight='4' orient='auto-start-reverse'>"
            "    <path d='M0 0 L10 5 L0 10 Z' fill='#FF0000'/>"
            "  </marker>"
            "</defs>"
            "<line x1='200' y1='180' x2='200' y2='60' stroke='#FFFFFF' stroke-width='6' "
            "      marker-start='url(#arr)' marker-end='url(#arr)'/>"
            "</svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        svg_renderer_init(&g_rend, fb, 400, 240);
        assert(svg_renderer_render_ir(&g_rend, ir, ic.out_len, 0x0000u));

        /* 上端 (200, 60) より上 (200, 52) が赤、下端 (200, 180) より下 (200, 188) も赤 */
        assert(fb[52u * 400u + 200u] == 0xF800u);
        assert(fb[188u * 400u + 200u] == 0xF800u);
    }

    printf("[PASS] 29. Issue #51 (<marker> start/end, orient=auto/auto-start-reverse, viewBox & refX/refY) verified.\n");
}


/* =========================================================================
 * Test 30: Issue #56 (<text> SVG 2 inline-size 自動折り返し・禁則・英単語・&#10;・tspan)
 * ========================================================================= */
static bool dummy_wrap_glyph_provider(
    uint32_t cp, float font_size,
    const svg_glyph_sink_t *sink, void *sink_arg,
    float *out_advance, void *user_arg
) {
    (void)user_arg;
    float w = (cp >= 0x80u) ? font_size : (cp == ' ' ? font_size * 0.35f : font_size * 0.55f);
    if (out_advance) *out_advance = w;
    if (sink) {
        /* ベースライン上方に小さな矩形グリフを描く */
        float h = font_size * 0.7f;
        sink->move_to(sink_arg, 0.0f, -h);
        sink->line_to(sink_arg, w * 0.8f, -h);
        sink->line_to(sink_arg, w * 0.8f, 0.0f);
        sink->line_to(sink_arg, 0.0f, 0.0f);
        sink->close_path(sink_arg);
    }
    return true;
}

static bool has_red_pixel_in_rect(const uint16_t *fb, uint16_t stride,
                                  int x0, int y0, int x1, int y1,
                                  uint8_t min_r, uint8_t max_g, uint8_t min_b) {
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            uint8_t r, g, b;
            rgb565_to_rgb888(fb[(size_t)y * stride + (size_t)x], &r, &g, &b);
            if (r >= min_r && g <= max_g && b >= min_b) return true;
        }
    }
    return false;
}

static void test_issue_56_text_inline_size(void) {
    static uint8_t ir[16384];
    static uint16_t fb[300 * 200];

    /* 1. 日本語折り返し + 禁則処理 (行頭に「。」が来ない) + &#10; 改行 + line-height */
    {
        const char *svg =
            "<svg viewBox='0 0 300 200'>"
            "<text x='20' y='40' font-size='20' inline-size='85' line-height='30' fill='#FFFFFF'>"
            "あいうえ。かき&#10;さし"
            "</text></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_interpreter_set_glyph_provider(&ic, dummy_wrap_glyph_provider, NULL);
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        svg_renderer_init(&g_rend, fb, 300, 200);
        g_forbid_heap = true;
        assert(svg_renderer_render_ir(&g_rend, ir, ic.out_len, 0x0000u));
        g_forbid_heap = false;

        /* inline-size=85 (1文字20px -> 最大4文字だが5文字目「。」が禁則のため3文字で折返し) */
        /* 1行目 y=40 (描画 y=26..40): x=20..80 に「あいう」、x=85以降は黒 */
        assert(has_red_pixel_in_rect(fb, 300, 20, 28, 75, 38, 200, 255, 200));
        assert(!has_red_pixel_in_rect(fb, 300, 82, 28, 120, 38, 200, 255, 200));
        /* 2行目 y=70 (描画 y=56..70): 「え。かき」 */
        assert(has_red_pixel_in_rect(fb, 300, 20, 58, 95, 68, 200, 255, 200));
        /* 3行目 y=100 (&#10;後): 「さし」 */
        assert(has_red_pixel_in_rect(fb, 300, 20, 88, 55, 98, 200, 255, 200));
    }

    /* 2. 英単語・単位 (330Ω) は途中で切らず手前で折り返し、tspan の色が次行でも続く */
    {
        const char *svg =
            "<svg viewBox='0 0 300 200'>"
            "<text x='20' y='40' font-size='20' style='inline-size: 95; line-height: 1.5;' fill='#FFFFFF'>"
            "値は<tspan fill='#FF0000'>330Ωの値</tspan></text></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_interpreter_set_glyph_provider(&ic, dummy_wrap_glyph_provider, NULL);
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        svg_renderer_init(&g_rend, fb, 300, 200);
        assert(svg_renderer_render_ir(&g_rend, ir, ic.out_len, 0x0000u));

        /* 1行目: 「値は」(40px) の後ろに 330Ω (4*11+20=64px -> 計104px > 95) は入らないので次行へ */
        /* 2行目 y=70 (y=56..70): 赤色の「330Ωの値」が描画される */
        assert(has_red_pixel_in_rect(fb, 300, 20, 58, 80, 68, 200, 30, 0));
    }

    /* 3. text-anchor="middle" が行ごとに効く */
    {
        const char *svg =
            "<svg viewBox='0 0 300 200'>"
            "<text x='150' y='40' font-size='20' inline-size='65' line-height='30' text-anchor='middle' fill='#00FF00'>"
            "あいうえおか"
            "</text></svg>";
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_interpreter_set_glyph_provider(&ic, dummy_wrap_glyph_provider, NULL);
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        svg_renderer_init(&g_rend, fb, 300, 200);
        assert(svg_renderer_render_ir(&g_rend, ir, ic.out_len, 0x0000u));

        /* 各行 3文字(60px) が x=150 中心 -> x=120..180 に緑 */
        assert(has_red_pixel_in_rect(fb, 300, 122, 28, 175, 38, 0, 255, 0));
        assert(has_red_pixel_in_rect(fb, 300, 122, 58, 175, 68, 0, 255, 0));
    }

    printf("[PASS] 30. Issue #56 (<text> inline-size wrap, kinsoku, word-keep, &#10;, tspan & text-anchor) verified.\n");
}


/* =========================================================================
 * Test 31: Issue #55 (グラデーション描画高速化: 垂直/不透明/radial 8px補間)
 * ========================================================================= */
static void test_issue_55_gradient_fastpath(void) {
    static uint16_t fb_full[400u * 240u];
    static uint16_t fb_band[400u * 240u];
    uint8_t ir[4096];
    svg_interpreter_ctx_t ic;

    /* 1) 垂直 linearGradient + 半透明 radialGradient (Issue #55 シーン構成) + AA + バンド一致 */
    {
        const char *svg =
            "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 400 240'>"
            "<defs>"
            "  <linearGradient id='vbg' x1='0' y1='0' x2='0' y2='1'>"
            "    <stop offset='0%' stop-color='#001040'/>"
            "    <stop offset='100%' stop-color='#FF4000'/>"
            "  </linearGradient>"
            "  <radialGradient id='blink' cx='50%' cy='50%' r='50%'>"
            "    <stop offset='0%' stop-color='#FFFFFF' stop-opacity='1'/>"
            "    <stop offset='60%' stop-color='#00FF80' stop-opacity='0.7'/>"
            "    <stop offset='100%' stop-color='#000000' stop-opacity='0'/>"
            "  </radialGradient>"
            "  <clipPath id='cp'><rect x='20' y='20' width='360' height='200'/></clipPath>"
            "</defs>"
            "<rect x='0' y='0' width='400' height='240' fill='url(#vbg)' clip-path='url(#cp)'/>"
            "<circle cx='200' cy='120' r='90' fill='url(#blink)'/>"
            "</svg>";

        svg_interpreter_init(&ic, ir, sizeof(ir));
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));

        svg_renderer_init(&g_rend, fb_full, 400, 240);
        svg_renderer_set_antialias(&g_rend, true);
        assert(svg_renderer_render_ir(&g_rend, ir, ic.out_len, 0x0000u));

        /* クリップ外は黒、垂直背景上端は青系、下端は赤系 */
        assert(fb_full[5u * 400u + 5u] == 0x0000u);
        uint16_t top_px = fb_full[25u * 400u + 40u];
        uint16_t bot_px = fb_full[215u * 400u + 40u];
        assert((top_px & 0x1Fu) > ((top_px >> 11) & 0x1Fu));
        assert(((bot_px >> 11) & 0x1Fu) > (bot_px & 0x1Fu));
        /* 同一行の水平方向（radial 円外）は完全に一定色 */
        assert(fb_full[30u * 400u + 40u] == fb_full[30u * 400u + 350u]);
        /* 中心は白に近い */
        uint16_t ctr_px = fb_full[120u * 400u + 200u];
        assert(((ctr_px >> 11) & 0x1Fu) >= 28u && ((ctr_px >> 5) & 0x3Fu) >= 56u && (ctr_px & 0x1Fu) >= 28u);

        /* バンド描画とビット単位で一致 */
        svg_renderer_init(&g_rend, NULL, 400, 240);
        svg_renderer_set_antialias(&g_rend, true);
        for (uint16_t by = 0; by < 240u; by += 40u) {
            assert(svg_renderer_render_ir_band(&g_rend, ir, ic.out_len,
                                               &fb_band[by * 400u], by, 40u, 400u, 0x0000u));
        }
        assert(memcmp(fb_full, fb_band, sizeof(fb_full)) == 0);
    }

    /* 2) 不透明 linearGradient (repeat / reflect) Q24 + RGB565 LUT 精度・単調性・バンド一致 */
    {
        const char *svg =
            "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 256 64'>"
            "<defs>"
            "  <linearGradient id='rep' x1='0' y1='0' x2='0.25' y2='0' spreadMethod='repeat'>"
            "    <stop offset='0%' stop-color='#000000'/>"
            "    <stop offset='100%' stop-color='#FFFFFF'/>"
            "  </linearGradient>"
            "  <linearGradient id='ref' x1='0' y1='0' x2='0.25' y2='0' spreadMethod='reflect'>"
            "    <stop offset='0%' stop-color='#FF0000'/>"
            "    <stop offset='100%' stop-color='#0000FF'/>"
            "  </linearGradient>"
            "</defs>"
            "<rect x='0' y='0' width='256' height='32' fill='url(#rep)'/>"
            "<rect x='0' y='32' width='256' height='32' fill='url(#ref)'/>"
            "</svg>";

        svg_interpreter_init(&ic, ir, sizeof(ir));
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));

        svg_renderer_init(&g_rend, fb_full, 256, 64);
        assert(svg_renderer_render_ir(&g_rend, ir, ic.out_len, 0x0000u));

        /* repeat: x=2 と x=66 (周期64) がほぼ一致し、単調増加区間がある */
        uint16_t p2 = fb_full[16u * 256u + 2u];
        uint16_t p60 = fb_full[16u * 256u + 60u];
        uint16_t p66 = fb_full[16u * 256u + 66u];
        assert((p60 >> 11) > (p2 >> 11));
        assert(p2 == p66);

        /* reflect: x=2 は赤系、x=62 は青系、x=126 は赤系に戻る */
        uint16_t r2 = fb_full[48u * 256u + 2u];
        uint16_t r62 = fb_full[48u * 256u + 62u];
        uint16_t r126 = fb_full[48u * 256u + 126u];
        assert(((r2 >> 11) & 0x1Fu) > (r2 & 0x1Fu));
        assert((r62 & 0x1Fu) > ((r62 >> 11) & 0x1Fu));
        assert(((r126 >> 11) & 0x1Fu) > (r126 & 0x1Fu));
    }

    printf("[PASS] 31. Issue #55 (vertical/opaque/radial gradient fast paths, AA & bands) verified.\n");
}

/* 動く SVG を時刻 t_ms で描いた絵が、その瞬間の値を直接書いた静止 SVG と同じになることを確かめる。
 * 補間・16 bit への丸め・破線の刻み方の差だけを許すので、大きくずれた画素の数で判定する。 */
static svg_anim_timeline_t g_mtl;

static void render_moment(const char *svg, float t_ms, uint16_t *fb, uint16_t w, uint16_t h) {
    static uint8_t ir[IR_MAX_BUFFER_BYTES];
    uint8_t scratch[128];
    svg_interpreter_ctx_t ic;
    svg_interpreter_init(&ic, ir, sizeof(ir));
    svg_interpreter_set_anim_timeline(&ic, &g_mtl);
    g_forbid_heap = true;
    assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
    svg_renderer_init(&g_rend, fb, w, h);
    svg_renderer_set_antialias(&g_rend, true);
    load_scene_into_renderer(&g_rend, g_slot_a, g_slot_b, sizeof(g_slot_a), ir, ic.out_len);
    assert(svg_anim_step(&g_mtl, t_ms, true, true, scratch, sizeof(scratch), single_anim_sink, &g_rend) >= 0);
    assert(svg_renderer_render_active(&g_rend, 0x0000u));
    g_forbid_heap = false;
}

static size_t count_far_pixels(const uint16_t *a, const uint16_t *b, size_t n, int tol) {
    size_t far = 0;
    for (size_t i = 0; i < n; ++i) {
        uint8_t ar, ag, ab, br, bg, bb;
        rgb565_to_rgb888(a[i], &ar, &ag, &ab);
        rgb565_to_rgb888(b[i], &br, &bg, &bb);
        if (abs(ar - br) > tol || abs(ag - bg) > tol || abs(ab - bb) > tol) far++;
    }
    return far;
}

static size_t count_lit(const uint16_t *a, size_t n) {
    size_t lit = 0;
    for (size_t i = 0; i < n; ++i) lit += (a[i] != 0u);
    return lit;
}

static void expect_moment(const char *what, const char *moving, float t_ms, const char *still, int tol, size_t max_far) {
    static uint16_t fb_still[320 * 240];
    const size_t n = 320u * 240u;
    render_moment(still, 0.0f, fb_still, 320, 240);
    render_moment(moving, t_ms, g_fb_320, 320, 240);
    size_t far = count_far_pixels(g_fb_320, fb_still, n, tol);
    if (far > max_far || count_lit(fb_still, n) < 40u) {
        fprintf(stderr, "[FAIL] %s at %.0f ms: %zu pixels differ (lit %zu)\n", what, (double)t_ms, far, count_lit(fb_still, n));
        assert(0 && "moving SVG does not match the still SVG");
    }
}

#define SVG320(body) "<svg viewBox='0 0 320 240'>" body "</svg>"

static void test_path_shape_animation(void) {
    /* d: 直線と曲線。値 3 つ、keyTimes つき */
    const char *d_anim = SVG320(
        "<path d='M20 120 L100 120 C140 120 180 120 220 120 Z' fill='#F80' stroke='#FFF' stroke-width='3'>"
        "<animate attributeName='d' dur='4s' keyTimes='0;0.25;1' values='"
        "M20 120 L100 120 C140 120 180 120 220 120 Z;"
        "M20 40 l80 160 c40 -80 80 -160 120 0 z;"
        "M60 40 L100 200 C140 220 180 20 300 200 Z'/></path>");
    expect_moment("d, first key", d_anim, 0.0f, SVG320("<path d='M20 120 L100 120 C140 120 180 120 220 120 Z' fill='#F80' stroke='#FFF' stroke-width='3'/>"), 8, 0);
    assert(g_mtl.track_count == 1u && g_mtl.dropped_tracks == 0u);
    expect_moment("d, halfway 1-2", d_anim, 500.0f, SVG320("<path d='M20 80 L100 160 C140 120 180 80 220 160 Z' fill='#F80' stroke='#FFF' stroke-width='3'/>"), 12, 2);
    expect_moment("d, on key 2", d_anim, 1000.0f, SVG320("<path d='M20 40 L100 200 C140 120 180 40 220 200 Z' fill='#F80' stroke='#FFF' stroke-width='3'/>"), 12, 2);
    expect_moment("d, halfway 2-3", d_anim, 2500.0f, SVG320("<path d='M40 40 L100 200 C140 170 180 30 260 200 Z' fill='#F80' stroke='#FFF' stroke-width='3'/>"), 12, 2);
    /* fill='remove': 終わったら元の形へ戻る */
    expect_moment("d, after the end", d_anim, 5000.0f, SVG320("<path d='M20 120 L100 120 C140 120 180 120 220 120 Z' fill='#F80' stroke='#FFF' stroke-width='3'/>"), 8, 0);

    /* 波形の合成: 1 次の波に 3 次の波を足していく途中 (0.4 倍) は、点どうしの足し算と同じ */
    {
        static char a[6000], b[6000];
        char w1[1200], w13[1200], mid[1200];
        size_t p1 = 0, p3 = 0, pm = 0;
        for (int i = 0; i <= 60; ++i) {
            double t = 6.283185307 * i / 60.0, s1 = 60.0 * sin(t), s3 = 20.0 * sin(3.0 * t);
            const char *c = i ? "L" : "M";
            p1 += (size_t)snprintf(w1 + p1, sizeof(w1) - p1, "%s%d %.2f", c, 10 + i * 5, 120.0 - s1);
            p3 += (size_t)snprintf(w13 + p3, sizeof(w13) - p3, "%s%d %.2f", c, 10 + i * 5, 120.0 - s1 - s3);
            pm += (size_t)snprintf(mid + pm, sizeof(mid) - pm, "%s%d %.2f", c, 10 + i * 5, 120.0 - s1 - 0.4 * s3);
        }
        snprintf(a, sizeof(a), "<svg viewBox='0 0 320 240'><path d='%s' fill='none' stroke='#0F0' stroke-width='4'>"
                 "<animate attributeName='d' from='%s' to='%s' dur='1s' fill='freeze'/></path></svg>", w1, w1, w13);
        snprintf(b, sizeof(b), "<svg viewBox='0 0 320 240'><path d='%s' fill='none' stroke='#0F0' stroke-width='4'/></svg>", mid);
        expect_moment("wave synthesis", a, 400.0f, b, 16, 4);
    }

    /* to だけ / set / discrete / 別要素から href で指定 / transform つきグループの中 */
    const char *tri0 = SVG320("<polygon points='20,200 160,200 160,100' fill='#0FF'/>");
    const char *tri_half = SVG320("<polygon points='20,200 160,200 190,60' fill='#0FF'/>");
    const char *tri1 = SVG320("<polygon points='20,200 160,200 220,20' fill='#0FF'/>");
    expect_moment("points, to only", SVG320("<polygon points='20,200 160,200 160,100' fill='#0FF'><animate attributeName='points' to='20,200 160,200 220,20' dur='2s' fill='freeze'/></polygon>"), 1000.0f, tri_half, 12, 2);
    expect_moment("points, set", SVG320("<polygon points='20,200 160,200 160,100' fill='#0FF'><set attributeName='points' to='20,200 160,200 220,20' begin='1s'/></polygon>"), 1500.0f, tri1, 12, 2);
    expect_moment("points, before set", SVG320("<polygon points='20,200 160,200 160,100' fill='#0FF'><set attributeName='points' to='20,200 160,200 220,20' begin='1s'/></polygon>"), 500.0f, tri0, 8, 0);
    expect_moment("points, discrete", SVG320("<polygon points='0,0 1,0 1,1' fill='#0FF'><animate attributeName='points' calcMode='discrete' values='20,200 160,200 160,100;20,200 160,200 220,20' dur='2s'/></polygon>"), 1900.0f, tri1, 12, 2);
    expect_moment("points, href", SVG320("<polygon id='t' points='20,200 160,200 160,100' fill='#0FF'/><animate href='#t' attributeName='points' to='20,200 160,200 220,20' dur='2s'/>"), 1000.0f, tri_half, 12, 2);
    expect_moment("points, in a group", SVG320("<g transform='translate(20 100) scale(2)'><polygon points='0,50 70,50 70,0' fill='#0FF'><animate attributeName='points' to='0,50 70,50 100,-40' dur='2s'/></polygon></g>"), 1000.0f, tri_half, 12, 2);
    expect_moment("points, two animations, later wins", SVG320("<polygon points='0,0 9,0 9,9' fill='#0FF'><animate attributeName='points' to='20,200 160,200 160,100' dur='1ms' fill='freeze'/><animate attributeName='points' begin='1s' from='20,200 160,200 160,100' to='20,200 160,200 220,20' dur='2s'/></polygon>"), 2000.0f, tri_half, 12, 2);

    /* 円弧は角度が変わってもつながったまま動く。90 度 <-> 270 度で命令の並びが変わらないこと */
    const char *arc = SVG320("<path d='M160 40 A80 80 0 0 1 240 120' fill='none' stroke='#FF0' stroke-width='6'><animate attributeName='d' values='M160 40 A80 80 0 0 1 240 120;M160 40 A80 80 0 1 1 80 120' dur='2s' fill='freeze'/></path>");
    expect_moment("arc, end", arc, 2000.0f, SVG320("<path d='M160 40 A80 80 0 1 1 80 120' fill='none' stroke='#FF0' stroke-width='6'/>"), 60, 0); /* 折れ線への分け方だけが違う。真円との差は両方とも平均 0.005 未満 */
    assert(g_mtl.track_count == 1u && g_mtl.dropped_tracks == 0u);

    /* 命令の並びが違う形へは動かせない (SVG 1.1)。元の形のまま残り、捨てた数に出る */
    expect_moment("d, different commands", SVG320("<path d='M20 200 L160 200 L160 100 Z' fill='#0FF'><animate attributeName='d' to='M20 200 L160 200 Z' dur='2s'/></path>"), 1000.0f, tri0, 8, 0);
    assert(g_mtl.track_count == 0u && g_mtl.dropped_tracks == 1u);

    /* x1..y2 は別々の長さで同時に動く。rx / ry も */
    expect_moment("line ends", SVG320("<line x1='20' y1='20' x2='20' y2='200' stroke='#FFF' stroke-width='4'><animate attributeName='x2' from='20' to='220' dur='4s'/><animate attributeName='y2' values='200;100' dur='2s'/><animate attributeName='x1' by='40' dur='2s'/></line>"), 1000.0f,
                  SVG320("<line x1='40' y1='20' x2='70' y2='150' stroke='#FFF' stroke-width='4'/>"), 12, 2);
    expect_moment("ellipse radii", SVG320("<ellipse cx='160' cy='120' rx='20' ry='60' fill='#F0F'><animate attributeName='rx' values='20;120' dur='2s'/><animate attributeName='ry' values='60;20' dur='4s'/></ellipse>"), 1000.0f,
                  SVG320("<ellipse cx='160' cy='120' rx='70' ry='50' fill='#F0F'/>"), 12, 2);
    expect_moment("ellipse from zero", SVG320("<ellipse cx='160' cy='120' rx='0' ry='0' fill='#F0F'><animate attributeName='rx' to='140' dur='2s'/><animate attributeName='ry' to='100' dur='2s'/></ellipse>"), 1000.0f,
                  SVG320("<ellipse cx='160' cy='120' rx='70' ry='50' fill='#F0F'/>"), 12, 2);

    /* 円の r を動かしても線の太さは変わらない。半径 0 からでも同じ */
    const char *ring = SVG320("<circle cx='160' cy='120' r='60' fill='#024' stroke='#FF0' stroke-width='6'/>");
    expect_moment("ring radius", SVG320("<circle cx='160' cy='120' r='20' fill='#024' stroke='#FF0' stroke-width='6'><animate attributeName='r' to='100' dur='2s'/></circle>"), 1000.0f, ring, 12, 2);
    expect_moment("ring from zero", SVG320("<circle cx='160' cy='120' r='0' fill='#024' stroke='#FF0' stroke-width='6'><animate attributeName='r' values='0;120' dur='2s'/></circle>"), 1000.0f, ring, 12, 2);
    expect_moment("ring from zero, href", SVG320("<circle id='c' cx='160' cy='120' r='0' fill='#024' stroke='#FF0' stroke-width='6'/><animate href='#c' attributeName='r' values='0;120' dur='2s'/>"), 1000.0f, ring, 12, 2);
    expect_moment("still zero circle in a moving group", SVG320("<circle cx='160' cy='120' r='60' fill='#024' stroke='#FF0' stroke-width='6'/><g><animate attributeName='opacity' values='1;1' dur='2s'/><circle cx='30' cy='30' r='0' stroke='#FFF' stroke-width='9'/><circle cx='30' cy='30' r='0' fill='#FFF'/></g>"), 1000.0f, ring, 12, 2);
    expect_moment("ring, centre and radius", SVG320("<circle cx='100' cy='120' r='0' fill='#024' stroke='#FF0' stroke-width='6'><animate attributeName='cx' to='220' dur='2s'/><animate attributeName='r' values='0;120' dur='2s'/></circle>"), 1000.0f, ring, 12, 2);
    expect_moment("disc from zero", SVG320("<circle cx='160' cy='120' r='0' fill='#FF0'><animate attributeName='r' values='0;120' dur='2s'/></circle>"), 1000.0f, SVG320("<circle cx='160' cy='120' r='60' fill='#FF0'/>"), 12, 2);

    /* 差分再描画・帯描画でも全画面描画と同じ絵 */
    {
        static uint16_t fb_full[320 * 240], band[320 * 16];
        uint8_t scratch[128];
        const char *scene = SVG320("<rect width='320' height='240' fill='#123'/><path d='M20 200 C60 20 120 20 160 200' fill='none' stroke='#0F0' stroke-width='8' stroke-dasharray='20 12'>"
                                   "<animate attributeName='d' to='M20 40 C60 220 120 220 300 60' dur='2s'/><animate attributeName='stroke-dashoffset' to='64' dur='2s'/></path><circle cx='200' cy='100' r='30' fill='#F00'/>");
        render_moment(scene, 0.0f, g_fb_320, 320, 240);
        svg_rect_t ch;
        assert(svg_renderer_render_changes(&g_rend, 0u, &ch));
        for (int i = 1; i <= 8; ++i) {
            assert(svg_anim_step(&g_mtl, (float)i * 230.0f, false, true, scratch, sizeof(scratch), single_anim_sink, &g_rend) == 2);
            g_forbid_heap = true;
            assert(svg_renderer_render_changes(&g_rend, 0u, &ch));
            g_forbid_heap = false;
            assert(ch.w > 0u && ch.h > 0u);
            g_rend.framebuffer = fb_full;
            assert(svg_renderer_render_active(&g_rend, 0u));
            g_rend.framebuffer = g_fb_320;
            assert(memcmp(fb_full, g_fb_320, sizeof(fb_full)) == 0);
            for (uint16_t y = 0; y < 240u; y = (uint16_t)(y + 16u)) {
                assert(svg_renderer_render_active_band(&g_rend, band, y, 16, 320, 0u));
                assert(memcmp(band, fb_full + (size_t)y * 320u, sizeof(band)) == 0);
            }
        }
    }
    printf("[PASS] 32. Shape animation (d / points / x1..y2 / rx,ry): interpolation, timing, dirty rect & bands verified.\n");
}

static void test_dashoffset_pathlength_use_animation(void) {
    /* Issue #68: 線が描かれていく動き */
    const char *draw = SVG320("<path d='M20 120 H300' fill='none' stroke='#FFF' stroke-width='6' stroke-dasharray='280' stroke-dashoffset='280'><animate attributeName='stroke-dashoffset' from='280' to='0' dur='4s' fill='freeze'/></path>");
    expect_moment("draw-on, quarter", draw, 1000.0f, SVG320("<path d='M20 120 H90' fill='none' stroke='#FFF' stroke-width='6'/>"), 12, 2);
    expect_moment("draw-on, end", draw, 4000.0f, SVG320("<path d='M20 120 H300' fill='none' stroke='#FFF' stroke-width='6'/>"), 12, 2);
    /* 曲線と閉じた図形: 動かした途中が、その位相の静止した破線と同じ */
    expect_moment("dash phase on a curve", SVG320("<path d='M20 200 C60 0 260 0 300 200 Z' fill='#024' stroke='#FF0' stroke-width='5' stroke-dasharray='30 10 5'><animate attributeName='stroke-dashoffset' values='0;90' dur='3s'/></path>"), 1000.0f,
                  SVG320("<path d='M20 200 C60 0 260 0 300 200 Z' fill='#024' stroke='#FF0' stroke-width='5' stroke-dasharray='30 10 5' stroke-dashoffset='30'/>"), 60, 60);
    /* 次の図形に破線が漏れない */
    expect_moment("dash does not leak", SVG320("<path d='M20 60 H300' fill='none' stroke='#FFF' stroke-width='6' stroke-dasharray='9'><animate attributeName='stroke-dashoffset' values='0;0' dur='3s'/></path><path d='M20 120 H300' fill='none' stroke='#FFF' stroke-width='6'/>"), 1000.0f,
                  SVG320("<path d='M20 60 H300' fill='none' stroke='#FFF' stroke-width='6' stroke-dasharray='9'/><path d='M20 120 H300' fill='none' stroke='#FFF' stroke-width='6'/>"), 24, 4);
    /* pathLength: 長さを測らずに「全長 = 1」で書ける。静止した破線でも同じ */
    /* 最初の線が破線でも、丸い端が付く */
    expect_moment("round caps on dashes", SVG320("<path d='M20 120 H300' fill='none' stroke='#FFF' stroke-width='16' stroke-linecap='round' stroke-dasharray='40 80'/>"), 0.0f,
                  SVG320("<path d='M20 120 H60 M140 120 H180 M260 120 H300' fill='none' stroke='#FFF' stroke-width='16' stroke-linecap='round'/>"), 8, 0u);
    expect_moment("pathLength, still", SVG320("<path d='M20 120 H300' fill='none' stroke='#FFF' stroke-width='6' pathLength='4' stroke-dasharray='1 1'/>"), 0.0f,
                  SVG320("<path d='M20 120 H90 M160 120 H230' fill='none' stroke='#FFF' stroke-width='6'/>"), 12, 2);
    expect_moment("pathLength, animated", SVG320("<g transform='scale(2)'><path d='M10 60 H150' fill='none' stroke='#FFF' stroke-width='3' pathLength='1' stroke-dasharray='1' stroke-dashoffset='1'><animate attributeName='stroke-dashoffset' to='0' dur='4s'/></path></g>"), 1000.0f,
                  SVG320("<path d='M20 120 H90' fill='none' stroke='#FFF' stroke-width='6'/>"), 12, 2);

    /* Issue #69: defs の中の動きが写しごとに動き、<use> の x/y は animateTransform で消えない */
    const char *uses = SVG320("<defs><path id='w' d='M0 0 H60 V40 Z' fill='#0F0'><animate attributeName='d' to='M0 0 H60 V80 Z' dur='2s'/></path></defs><use href='#w' x='20' y='20'/><use href='#w' x='200' y='120'/>");
    expect_moment("animated use copies", uses, 1000.0f, SVG320("<path d='M20 20 H80 V80 Z M200 120 H260 V180 Z' fill='#0F0'/>"), 12, 2);
    assert(g_mtl.node_count == 2u && g_mtl.track_count == 2u);
    expect_moment("use x/y with animateTransform", SVG320("<defs><rect id='r' width='40' height='30' fill='#0FF'/></defs><use href='#r' x='100' y='60'><animateTransform attributeName='transform' type='translate' values='0 0;80 40' dur='2s'/></use>"), 1000.0f,
                  SVG320("<rect x='140' y='80' width='40' height='30' fill='#0FF'/>"), 8, 0);

    /* Issue #70: 回転した図形の objectBoundingBox グラデーション。原点から離れていても位置がずれない */
    expect_moment("gradient on a rotated shape", SVG320("<defs><linearGradient id='g'><stop offset='0' stop-color='#F00'/><stop offset='1' stop-color='#00F'/></linearGradient></defs><rect x='200' y='-200' width='80' height='100' fill='url(#g)' transform='rotate(90)'/>"), 0.0f,
                  SVG320("<defs><linearGradient id='g' x2='0' y2='1'><stop offset='0' stop-color='#F00'/><stop offset='1' stop-color='#00F'/></linearGradient></defs><rect x='100' y='200' width='100' height='80' fill='url(#g)'/>"), 12, 0);

    /* 壊れた修飾命令・パケットは拒否する */
    {
        static uint16_t fb[64 * 64];
        uint8_t bad1[] = { IR_OP_PATH_MORPH, 2u, 0u, 0xFFu, 0xFFu, 1u, 2u };
        uint8_t bad2[] = { IR_OP_PATH_MORPH, 1u, 17u, 0u, 0u };
        uint8_t bad3[] = { IR_OP_PATH_DASH, 3u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u };
        uint8_t bad4[] = { IR_OP_PATH_DASH, 2u, 0u, 0u, 0u, 0u, 0u };
        svg_renderer_init(&g_rend, fb, 64, 64);
        assert(!svg_renderer_render_ir(&g_rend, bad1, sizeof(bad1), 0u));
        assert(!svg_renderer_render_ir(&g_rend, bad2, sizeof(bad2), 0u));
        assert(!svg_renderer_render_ir(&g_rend, bad3, sizeof(bad3), 0u));
        assert(!svg_renderer_render_ir(&g_rend, bad4, sizeof(bad4), 0u));
        uint8_t endless[64];
        {
            /* 線 0・隙間 1/65536 の破線で 30000 の直線を引く: 描く物はないが、必ず終わること */
            q16_16_t gap[3] = { 0, 0, 1 }, xy[4] = { 0, 0, FLOAT_TO_Q16_16(30000.0f), FLOAT_TO_Q16_16(9.0f) };
            size_t n = 0;
            const uint32_t white = 0xFFFFFFFFu;
            const q16_16_t sw = Q16_16_ONE;
            endless[n++] = IR_OP_SET_STROKE;
            memcpy(endless + n, &white, 4); n += 4;
            memcpy(endless + n, &sw, 4); n += 4;
            endless[n++] = IR_OP_PATH_DASH;
            endless[n++] = 2u;
            memcpy(endless + n, gap, 12); n += 12;
            endless[n++] = IR_OP_MOVE_TO;
            memcpy(endless + n, xy, 8); n += 8;
            endless[n++] = IR_OP_LINE_TO;
            memcpy(endless + n, xy + 2, 8); n += 8;
            endless[n++] = IR_OP_DRAW_PATH;
            assert(n <= sizeof(endless));
            assert(svg_renderer_render_ir(&g_rend, endless, n, 0u));
        }
        uint8_t pkt[64];
        ir_node_path_payload_t pp;
        memset(&pp, 0, sizeof(pp));
        pp.node_id = 3u;
        pp.term_count = IR_MORPH_MAX_TERMS + 1u;
        assert(!svg_renderer_apply_packet(&g_rend, pkt, ir_packet_pack(pkt, sizeof(pkt), IR_PKT_NODE_PATH, 0u, (const uint8_t *)&pp, sizeof(pp))));
        pp.term_count = 0u;
        for (uint16_t i = 1u; i <= SVG_RENDER_MAX_PATH_NODES + 1u; ++i) {
            pp.node_id = i;
            bool ok = svg_renderer_apply_packet(&g_rend, pkt, ir_packet_pack(pkt, sizeof(pkt), IR_PKT_NODE_PATH, 0u, (const uint8_t *)&pp, sizeof(pp)));
            assert(ok == (i <= SVG_RENDER_MAX_PATH_NODES));
        }
    }
    printf("[PASS] 33. Issues #68/#69/#70 (dashoffset, pathLength, animated <use>, rotated gradient) verified.\n");
}

/* ---------------------------------------------------------
 * Test 34: <style> の規則・transform-origin・単位・文字の揃え・入れ子の svg・色の名前
 * どれも「同じ絵になるはずの、以前から使えた書き方」と画素ごとに比べる
 * --------------------------------------------------------- */
static uint32_t std_svg_hash(const char *svg) {
    static uint8_t ir[16384];
    static uint16_t fb[320 * 240];
    svg_interpreter_ctx_t ic;
    svg_interpreter_init(&ic, ir, sizeof(ir));
    svg_interpreter_set_glyph_provider(&ic, test_box_glyph_provider, NULL);
    assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
    svg_renderer_init(&g_rend, fb, 320, 240);
    assert(svg_renderer_render_ir(&g_rend, ir, ic.out_len, 0u));
    assert(count_non_bg(fb, 320u * 240u, 0u) > 20u);
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < 320u * 240u; ++i) h = (h ^ fb[i]) * 16777619u;
    return h;
}

static void test_standard_svg_coverage(void) {
#define V "<svg viewBox='0 0 320 240'>"
    static const struct { const char *name, *a, *b; } k[] = {
        { "class rule",
          V "<style>.hot{fill:#FF0000;stroke:#00FF00;stroke-width:4}</style><rect class='hot' x='20' y='20' width='90' height='60'/></svg>",
          V "<rect fill='#FF0000' stroke='#00FF00' stroke-width='4' x='20' y='20' width='90' height='60'/></svg>" },
        { "cascade: inline > id > class > tag > attribute, comments, lists, CDATA",
          V "<style><![CDATA[/* x > y */ rect , circle { fill : blue } .a{fill:lime} #k{fill:red} rect.a.b{stroke:#FFFFFF}]]></style>"
            "<rect fill='#123456' x='5' y='5' width='30' height='30'/><rect class='a' x='45' y='5' width='30' height='30'/>"
            "<rect id='k' class='b a' x='85' y='5' width='30' height='30'/><rect id='j' class='a' style='fill:yellow' x='125' y='5' width='30' height='30'/></svg>",
          V "<rect fill='#0000FF' x='5' y='5' width='30' height='30'/><rect fill='#00FF00' x='45' y='5' width='30' height='30'/>"
            "<rect fill='#FF0000' stroke='#FFFFFF' x='85' y='5' width='30' height='30'/><rect fill='#FFFF00' x='125' y='5' width='30' height='30'/></svg>" },
        { "descendant, pseudo and at-rules are skipped whole",
          V "<style>@import url(x); @keyframes q{from{fill:red}to{fill:lime}} g rect{fill:red} rect:hover{fill:red} rect{fill:#00FFFF}</style><rect x='5' y='5' width='30' height='30'/></svg>",
          V "<rect fill='#00FFFF' x='5' y='5' width='30' height='30'/></svg>" },
        { "clip-path from a rule",
          V "<style>.c{clip-path:url(#q)}</style><clipPath id='q'><circle cx='50' cy='50' r='30'/></clipPath><rect class='c' fill='red' width='99' height='99'/></svg>",
          V "<clipPath id='q'><circle cx='50' cy='50' r='30'/></clipPath><rect clip-path='url(#q)' fill='red' width='99' height='99'/></svg>" },
        { "opacity is replaced, not multiplied, by the rule",
          V "<style>rect{opacity:.5}</style><rect opacity='.5' fill='red' width='99' height='99'/></svg>",
          V "<rect opacity='.5' fill='red' width='99' height='99'/></svg>" },
        { "transform-origin px",
          V "<rect x='60' y='60' width='80' height='20' fill='red' transform='rotate(90)' transform-origin='100 70'/></svg>",
          V "<rect x='60' y='60' width='80' height='20' fill='red' transform='rotate(90 100 70)'/></svg>" },
        { "transform-origin words and % with CSS transform",
          V "<rect x='60' y='60' width='80' height='20' fill='red' style='transform-origin:50% bottom;transform:scale(.5) rotate(.25turn)'/></svg>",
          V "<rect x='60' y='60' width='80' height='20' fill='red' transform='translate(160 240) scale(.5) rotate(90) translate(-160 -240)'/></svg>" },
        { "translateX/scaleY",
          V "<rect width='80' height='20' fill='red' style='transform:translateX(30px) translateY(12px) scaleX(2) scaleY(3)'/></svg>",
          V "<rect width='80' height='20' fill='red' transform='translate(30 12) scale(2 3)'/></svg>" },
        { "units",
          V "<rect x='1in' y='10mm' width='10pt' height='2em' fill='red'/></svg>",
          V "<rect x='96' y='37.795276' width='13.333333' height='32' fill='red'/></svg>" },
        { "em in text",
          V "<text x='20' y='40' font-size='20' fill='red'>ab<tspan x='20' dy='1.5em' font-size='2em'>c</tspan></text></svg>",
          V "<text x='20' y='40' font-size='20' fill='red'>ab<tspan x='20' dy='60' font-size='40'>c</tspan></text></svg>" },
        { "anchor over several tspans",
          V "<text x='160' y='90' font-size='20' text-anchor='middle' fill='red'>ab<tspan font-size='40' fill='lime'>c</tspan>d</text></svg>",
          V "<text x='130' y='90' font-size='20' fill='red'>ab<tspan font-size='40' fill='lime'>c</tspan>d</text></svg>" },
        { "anchor restarts at a tspan with x",
          V "<text x='160' y='50' font-size='20' text-anchor='end' fill='red'>\n  ab\n  <tspan x='160' dy='30'>cde</tspan>\n</text></svg>",
          V "<text x='136' y='50' font-size='20' fill='red'>ab</text><text x='124' y='80' font-size='20' fill='red'>cde</text></svg>" },
        { "white space is collapsed, also across tags",
          V "<text x='20' y='50' font-size='20' fill='red'>  a \n  b <tspan> c</tspan></text></svg>",
          V "<text x='20' y='50' font-size='20' fill='red'>a</text><text x='44' y='50' font-size='20' fill='red'>b</text><text x='68' y='50' font-size='20' fill='red'>c</text></svg>" },
        { "letter-spacing",
          V "<text x='20' y='50' font-size='20' letter-spacing='.4em' fill='red'>ab</text></svg>",
          V "<text x='20' y='50' font-size='20' fill='red'>a</text><text x='40' y='50' font-size='20' fill='red'>b</text></svg>" },
        { "dominant-baseline and baseline-shift",
          V "<text x='20' y='50' font-size='20' dominant-baseline='central' fill='red'>a<tspan baseline-shift='5'>b</tspan></text></svg>",
          V "<text x='20' y='57' font-size='20' fill='red'>a<tspan dy='-5'>b</tspan></text></svg>" },
        { "nested svg",
          V "<svg x='40' y='20' width='100' height='50' viewBox='0 0 10 10'><rect width='10' height='10' fill='red'/></svg><rect width='9' height='9' fill='lime'/></svg>",
          V "<rect x='65' y='20' width='50' height='50' fill='red'/><rect width='9' height='9' fill='lime'/></svg>" },
        { "colour names",
          V "<rect width='50' height='50' fill='rebeccapurple'/><rect x='60' width='50' height='50' fill='LightGoldenRodYellow'/><rect y='60' width='50' height='50' fill='midnightblue'/></svg>",
          V "<rect width='50' height='50' fill='#663399'/><rect x='60' width='50' height='50' fill='#fafad2'/><rect y='60' width='50' height='50' fill='#191970'/></svg>" },
    };
#undef V
    for (size_t i = 0; i < sizeof(k) / sizeof(k[0]); ++i) {
        if (std_svg_hash(k[i].a) != std_svg_hash(k[i].b)) {
            printf("[FAIL] 34. %s\n", k[i].name);
            assert(false);
        }
    }

    /* 動く transform も transform-origin のまわりで動く。0.5 s 目の絵を rotate(45 cx cy) と比べる */
    static uint8_t ir[2][4096];
    static uint16_t fb[2][320 * 240];
    static svg_anim_timeline_t tl[2];
    static const char *const anim[2] = {
        "<svg viewBox='0 0 320 240'><rect x='60' y='60' width='80' height='20' fill='red' transform-origin='100 70'>"
        "<animateTransform attributeName='transform' type='rotate' from='0' to='90' dur='1s'/></rect></svg>",
        "<svg viewBox='0 0 320 240'><rect x='60' y='60' width='80' height='20' fill='red'>"
        "<animateTransform attributeName='transform' type='rotate' from='0 100 70' to='90 100 70' dur='1s'/></rect></svg>"
    };
    for (int i = 0; i < 2; ++i) {
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir[i], sizeof(ir[i]));
        svg_interpreter_set_anim_timeline(&ic, &tl[i]);
        assert(svg_interpreter_compile_svg(&ic, anim[i], strlen(anim[i])));
        svg_renderer_init(&g_rend, fb[i], 320, 240);
        uint8_t scratch[512];
        dual_sink_ctx_t ds = { &g_rend, &g_rend };
        svg_anim_step(&tl[i], 500.0f, true, true, scratch, sizeof(scratch), anim_dual_sink, &ds);
        assert(svg_renderer_render_ir(&g_rend, ir[i], ic.out_len, 0u));
        assert(count_non_bg(fb[i], 320u * 240u, 0u) > 1000u);
    }
    assert(memcmp(fb[0], fb[1], sizeof(fb[0])) == 0);
    printf("[PASS] 34. Standard SVG coverage (<style>, transform-origin, units, text alignment, nested svg, colour names) verified.\n");
}

/* ---------------------------------------------------------
 * Test 35: 線と文字のグラデーション、ディザ (Issue #65)
 * --------------------------------------------------------- */
static void test_stroke_text_gradient_and_dither(void) {
#define G "<svg viewBox='0 0 320 240'><defs><linearGradient id='u' gradientUnits='userSpaceOnUse' x1='20' x2='220' y1='0' y2='0'>" \
          "<stop stop-color='red'/><stop offset='1' stop-color='blue'/></linearGradient>" \
          "<linearGradient id='b'><stop stop-color='red'/><stop offset='1' stop-color='blue'/></linearGradient>" \
          "<radialGradient id='r' gradientUnits='userSpaceOnUse' cx='120' cy='50' r='100'><stop stop-color='white'/><stop offset='1' stop-color='lime'/></radialGradient></defs>"
    static const struct { const char *name, *a, *b; } k[] = {
        { "linear stroke = the same band as a filled rect",
          G "<line x1='20' y1='50' x2='220' y2='50' stroke='url(#u)' stroke-width='20'/></svg>",
          G "<rect x='20' y='40' width='200' height='20' fill='url(#u)'/></svg>" },
        { "objectBoundingBox on a flat line runs along the line",
          G "<line x1='20' y1='50' x2='220' y2='50' stroke='url(#b)' stroke-width='20'/></svg>",
          G "<rect x='20' y='40' width='200' height='20' fill='url(#u)'/></svg>" },
        { "radial stroke, opacity",
          G "<path d='M20 50H220' stroke='url(#r)' stroke-opacity='.5' stroke-width='20'/></svg>",
          G "<rect x='20' y='40' width='200' height='20' fill='url(#r)' fill-opacity='.5'/></svg>" },
        { "dashed stroke next to a filled shape",
          G "<path d='M20 50H220' fill='lime' stroke='url(#u)' stroke-width='20' stroke-dasharray='40'/><rect y='100' width='9' height='9' stroke='white' stroke-width='3'/></svg>",
          G "<rect x='20' y='40' width='40' height='20' fill='url(#u)'/><rect x='100' y='40' width='40' height='20' fill='url(#u)'/><rect x='180' y='40' width='40' height='20' fill='url(#u)'/><rect y='100' width='9' height='9' stroke='white' stroke-width='3'/></svg>" },
        { "text fill in user space",
          G "<text x='40' y='90' font-size='60' fill='url(#u)'>ab</text></svg>",
          G "<rect x='43' y='45' width='27' height='45' fill='url(#u)'/><rect x='79' y='45' width='27' height='45' fill='url(#u)'/></svg>" },
        { "text fill over the box of the whole line",
          G "<text x='120' y='90' font-size='83.333333' text-anchor='middle' fill='url(#b)'>a<tspan>bcd</tspan></text></svg>",
          G "<text x='20' y='90' font-size='83.333333' fill='url(#u)'>abcd</text></svg>" },
    };
#undef G
    for (size_t i = 0; i < sizeof(k) / sizeof(k[0]); ++i) {
        if (std_svg_hash(k[i].a) != std_svg_hash(k[i].b)) {
            printf("[FAIL] 35. %s\n", k[i].name);
            assert(false);
        }
    }

    /* 切り詰めた命令は断る */
    uint8_t bad[] = { IR_OP_SET_STROKE_GRAD, 0, 0, 0 };
    svg_renderer_init(&g_rend, g_fb_320, 320, 240);
    assert(!svg_renderer_render_ir(&g_rend, bad, sizeof(bad), 0u));
    bad[0] = IR_OP_SET_STROKE_RADIAL_GRAD;
    assert(!svg_renderer_render_ir(&g_rend, bad, sizeof(bad), 0u));

    /* ディザ: 8x8 の平均が元の色に近い。帯で描いてもバイト順を変えても同じ絵 */
    static const char *const dsvg[3] = {
        "<svg viewBox='0 0 320 240'><defs><linearGradient id='g' x2='0' y2='1'><stop stop-color='#1B1030'/><stop offset='1' stop-color='#33143A'/></linearGradient></defs>"
        "<rect width='320' height='240' fill='url(#g)'/></svg>",
        "<svg viewBox='0 0 320 240'><defs><linearGradient id='g' x2='1' y2='.6'><stop stop-color='#1B1030'/><stop offset='1' stop-color='#33143A'/></linearGradient></defs>"
        "<rect width='320' height='240' fill='url(#g)'/></svg>",
        "<svg viewBox='0 0 320 240'><defs><radialGradient id='g'><stop stop-color='#FF8040' stop-opacity='.3'/><stop offset='1' stop-color='#FF8040' stop-opacity='0'/></radialGradient></defs>"
        "<rect width='320' height='240' fill='#101830'/><circle cx='160' cy='120' r='110' fill='url(#g)'/></svg>"
    };
    static uint16_t full[320 * 240], other[320 * 240];
    for (int v = 0; v < 3; ++v) {
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, g_ir_buf, sizeof(g_ir_buf));
        assert(svg_interpreter_compile_svg(&ic, dsvg[v], strlen(dsvg[v])));
        svg_renderer_init(&g_rend, full, 320, 240);
        svg_renderer_set_dither(&g_rend, true);
        assert(svg_renderer_render_ir(&g_rend, g_ir_buf, ic.out_len, 0u));
        for (uint16_t y = 0; y < 240u; y = (uint16_t)(y + 24u)) {
            assert(svg_renderer_render_ir_band(&g_rend, g_ir_buf, ic.out_len, other + (size_t)y * 320u, y, 24u, 320u, 0u));
        }
        assert(memcmp(full, other, sizeof(full)) == 0);
        svg_renderer_init(&g_rend, other, 320, 240);
        svg_renderer_set_dither(&g_rend, true);
        svg_renderer_set_byte_swap(&g_rend, true);
        assert(svg_renderer_render_ir(&g_rend, g_ir_buf, ic.out_len, 0u));
        for (size_t i = 0; i < 320u * 240u; ++i) {
            assert(full[i] == (uint16_t)((other[i] << 8) | (other[i] >> 8)));
        }
        for (int by = 0; by < 240; by += 8) {
            for (int bx = 0; bx < 320; bx += 8) {
                float m[3] = { 0, 0, 0 }, want[3];
                for (int i = 0; i < 64; ++i) {
                    uint16_t p = full[(by + i / 8) * 320 + bx + i % 8];
                    m[0] += (float)(p >> 11) * 255.0f / 31.0f / 64.0f;
                    m[1] += (float)((p >> 5) & 63u) * 255.0f / 63.0f / 64.0f;
                    m[2] += (float)(p & 31u) * 255.0f / 31.0f / 64.0f;
                }
                float px = (float)bx + 4.0f, py = (float)by + 4.0f, t;
                if (v == 2) {
                    float dx = px - 160.0f, dy = py - 120.0f;
                    t = sqrtf(dx * dx + dy * dy) / 110.0f;
                    float a = (t < 1.0f) ? 0.3f * (1.0f - t) : 0.0f;
                    /* 下地は単色なのでディザされず、RGB565 に切り捨てた値 */
                    want[0] = 255.0f * a + 2.0f * 255.0f / 31.0f * (1.0f - a);
                    want[1] = 128.0f * a + 6.0f * 255.0f / 63.0f * (1.0f - a);
                    want[2] = 64.0f * a + 6.0f * 255.0f / 31.0f * (1.0f - a);
                } else {
                    t = (v == 0) ? py / 240.0f : (px / 320.0f + 0.6f * py / 240.0f) / 1.36f;
                    if (t > 1.0f) t = 1.0f;
                    want[0] = 27.0f + 24.0f * t; want[1] = 16.0f + 4.0f * t; want[2] = 48.0f + 10.0f * t;
                }
                for (int c = 0; c < 3; ++c) {
                    if (fabsf(m[c] - want[c]) > 1.6f) {
                        printf("[FAIL] 35. dither %d at %d,%d ch %d: %f, want %f\n", v, bx, by, c, (double)m[c], (double)want[c]);
                        assert(false);
                    }
                }
            }
        }
    }
    svg_renderer_set_byte_swap(&g_rend, false);
    svg_renderer_set_dither(&g_rend, false);
    printf("[PASS] 35. Stroke & text gradients, dithered gradients (Issue #65) verified.\n");
}

/* 差分描画の範囲を分けて返す入口 (Issue #33, #36)。
 * 乱数で動く 24 個の部品を、2 つの作業場所・分けた範囲・逆の順で描き、全部描いた絵と画素まで比べる */
static svg_rect_t lerp_rect_rows(svg_rect_t r, uint16_t from, uint16_t rows) {
    r.y = (uint16_t)(r.y + from);
    r.h = (uint16_t)((from + rows > r.h) ? r.h - from : rows);
    return r;
}

static void test_changes_by_rects(void) {
    enum { W = 320, H = 240, PARTS = 24 };
    static svg_renderer_ctx_t inc, ref;
    static svg_render_scratch_t other;
    static uint8_t ir[16384], slots[4][16384], pkt[16500];
    static uint16_t fb_inc[W * H], fb_ref[W * H];
    static uint8_t painted[W * H];
    static char svg[16384];
    uint32_t rng = 0x2036u;
    size_t n = (size_t)snprintf(svg, sizeof(svg),
        "<svg viewBox='0 0 320 240'><defs><linearGradient id='g'><stop offset='0' stop-color='#f80'/>"
        "<stop offset='1' stop-color='#08f' stop-opacity='.4'/></linearGradient>"
        "<clipPath id='c'><circle cx='160' cy='120' r='100'/></clipPath>"
        "<mask id='m'><rect width='320' height='240' fill='url(#g)'/></mask></defs>"
        "<rect width='320' height='240' fill='#123'/><path d='M0 200 C80 150 240 250 320 180' stroke='#fff' fill='none'/>"
        "<circle cx='60' cy='60' r='50' fill='url(#g)'/>");
    for (int i = 0; i < PARTS; ++i) {
        static const char *const SHAPE[4] = {
            "<circle r='7' fill='url(#g)'/>", "<path d='M-9 0C-4 -9 4 9 9 0' stroke='#9f9' stroke-width='3' fill='none' stroke-dasharray='5 2'/>",
            "<rect x='-6' y='-4' width='12' height='8' fill='#f48' opacity='.6'/>", "<path d='M0 -9L8 7H-8Z' fill='#ff8' stroke='#000'/>"
        };
        const char *wrap = (i % 8 == 5) ? " clip-path='url(#c)'" : (i == 11) ? " mask='url(#m)'" : "";
        n += (size_t)snprintf(svg + n, sizeof(svg) - n, "<g%s><g id='p%d' transform='translate(%d %d)'>%s</g></g>",
                              wrap, i, 20 + (i * 53) % 280, 20 + (i * 37) % 200, SHAPE[i % 4]);
    }
    snprintf(svg + n, sizeof(svg) - n, "</svg>");
    svg_interpreter_ctx_t interp;
    svg_interpreter_init(&interp, ir, sizeof(ir));
    assert(svg_interpreter_compile_svg(&interp, svg, strlen(svg)));
    uint16_t id[PARTS];
    for (int i = 0; i < PARTS; ++i) {
        char name[8];
        snprintf(name, sizeof(name), "p%d", i);
        id[i] = svg_interpreter_find_node_id(&interp, name);
        assert(id[i] > 0);
    }
    for (int aa = 0; aa < 2; ++aa) {
        svg_renderer_init(&inc, fb_inc, W, H);
        svg_renderer_init(&ref, fb_ref, W, H);
        svg_renderer_attach_ir_buffers(&inc, slots[0], slots[1], sizeof(slots[0]));
        svg_renderer_attach_ir_buffers(&ref, slots[2], slots[3], sizeof(slots[0]));
        svg_renderer_set_antialias(&inc, aa != 0);
        svg_renderer_set_antialias(&ref, aa != 0);
        svg_renderer_set_dither(&inc, aa != 0);
        svg_renderer_set_dither(&ref, aa != 0);
        size_t len = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_SCENE_FULL, 1, ir, interp.out_len);
        assert(len && svg_renderer_apply_packet(&inc, pkt, len) && svg_renderer_apply_packet(&ref, pkt, len));
        len = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_FRAME_COMMIT, 2, NULL, 0);
        assert(len && svg_renderer_apply_packet(&inc, pkt, len) && svg_renderer_apply_packet(&ref, pkt, len));
        size_t most = 0;
        for (int step = 0; step < 120; ++step) {
            const size_t cap = 1u + (size_t)step % 12u;
            svg_rect_t rects[12];
            size_t count = 99;
            g_forbid_heap = true;
            assert(svg_renderer_render_active(&ref, 0u));
            assert(svg_renderer_begin_changes(&inc, 0u, rects, cap, &count));
            assert(count <= cap);
            if (count > most) most = count;
            memset(painted, 0, sizeof(painted));
            for (size_t k = 0; k < count; ++k) {
                const svg_rect_t r = rects[count - 1u - k];
                for (int y = r.y; y < r.y + r.h; ++y) for (int x = r.x; x < r.x + r.w; ++x) {
                    assert(!painted[y * W + x]); /* 重ならない */
                    painted[y * W + x] = 1;
                }
                for (uint16_t y = 0; y < r.h; y = (uint16_t)(y + 37)) {
                    assert(svg_renderer_render_rect(&inc, (y / 37 + k) % 2u ? &other : NULL, lerp_rect_rows(r, y, 37)));
                    if (step % 3 == 0) { /* 途中で届いた動きは、このフレームには出ない */
                        ir_node_xform_payload_t late = { .node_id = id[step % PARTS], .transform = { Q16_16_ONE, 0, 0, Q16_16_ONE, FLOAT_TO_Q16_16(160.0f), FLOAT_TO_Q16_16(120.0f) } };
                        len = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_NODE_XFORM, 3, (const uint8_t *)&late, sizeof(late));
                        assert(len && svg_renderer_apply_packet(&inc, pkt, len) && svg_renderer_apply_packet(&ref, pkt, len));
                    }
                }
            }
            g_forbid_heap = false;
            if (memcmp(fb_inc, fb_ref, sizeof(fb_inc)) != 0) {
                size_t at = 0;
                while (fb_inc[at] == fb_ref[at]) at++;
                printf("[FAIL] 36. aa %d step %d cap %u at %u,%u\n", aa, step, (unsigned)cap, (unsigned)(at % W), (unsigned)(at / W));
                fflush(stdout);
                assert(false);
            }
            if (step % 10 == 9) { /* 別の画面が上書きした */
                memset(fb_inc, 0x55, sizeof(fb_inc));
                svg_renderer_invalidate(&inc);
            }
            const int moves = (int)(rng >> 28) % 7;
            for (int m = 0; m < moves; ++m) {
                rng = rng * 1664525u + 1013904223u;
                const float a = (float)(rng >> 24) * 0.0245f;
                ir_node_xform_payload_t xf = { .node_id = id[(rng >> 8) % PARTS],
                    .transform = { FLOAT_TO_Q16_16(cosf(a)), FLOAT_TO_Q16_16(sinf(a)), FLOAT_TO_Q16_16(-sinf(a)), FLOAT_TO_Q16_16(cosf(a)),
                                   FLOAT_TO_Q16_16((float)((rng >> 3) % 360u) - 20.0f), FLOAT_TO_Q16_16((float)((rng >> 13) % 280u) - 20.0f) } };
                len = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_NODE_XFORM, 4, (const uint8_t *)&xf, sizeof(xf));
                assert(len && svg_renderer_apply_packet(&inc, pkt, len) && svg_renderer_apply_packet(&ref, pkt, len));
            }
            rng = rng * 1664525u + 1013904223u;
        }
        assert(most >= 4);
    }
    /* 離れた小さな部品 2 つ: 描き直す広さは、前後の範囲の合計を超えない */
    svg_rect_t rects[8];
    size_t count;
    assert(svg_renderer_begin_changes(&inc, 0u, rects, 8, &count));
    for (size_t k = 0; k < count; ++k) assert(svg_renderer_render_rect(&inc, NULL, rects[k]));
    for (int pass = 0; pass < 2; ++pass) {
        for (int m = 0; m < 2; ++m) {
            ir_node_xform_payload_t xf = { .node_id = id[m * 4], .transform = { Q16_16_ONE, 0, 0, Q16_16_ONE,
                FLOAT_TO_Q16_16((float)(m ? 290 : 20 + pass * 4)), FLOAT_TO_Q16_16((float)(m ? 210 + pass * 4 : 20)) } };
            size_t len = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_NODE_XFORM, 5, (const uint8_t *)&xf, sizeof(xf));
            assert(len && svg_renderer_apply_packet(&inc, pkt, len));
        }
        assert(svg_renderer_begin_changes(&inc, 0u, rects, 8, &count));
        for (size_t k = 0; k < count; ++k) assert(svg_renderer_render_rect(&inc, NULL, rects[k]));
    }
    size_t area = 0;
    for (size_t k = 0; k < count; ++k) area += (size_t)rects[k].w * rects[k].h;
    assert(count == 2 && area <= 2u * 24u * 24u);
    printf("[PASS] 36. Changed regions as disjoint rects, two scratch areas, packets during a frame (Issue #33, #36) verified.\n");
}

/* 速い塗り方 (8 画素まとめて直線で結ぶ、範囲の外の辺を捨てる) でも、絵が変わらないこと */
static void test_fast_paths_keep_the_picture(void) {
    /* 混ぜる計算: 1 画素ずつ、同じ色の帯、両端が同じ色の直線は、同じ値になる */
    uint32_t seed = 7u;
    for (int round = 0; round < 64; ++round) {
        uint16_t SVG_PIE_ALIGN16 from[16], line[16], flat[16];
        for (int i = 0; i < 16; ++i) {
            seed = seed * 1103515245u + 12345u;
            from[i] = line[i] = flat[i] = (uint16_t)(seed >> 16);
        }
        const uint32_t w = (seed >> 8) % 129u;
        const svg_mix_t mix = { (uint16_t)(128u - w), (uint16_t)((seed % 32u) * w * 16u),
                                (uint16_t)(((seed >> 5) % 64u) * w / 4u), (uint16_t)(((seed >> 11) % 32u) * w) };
        const uint16_t *ends[3] = { mix, mix, mix };
        svg_mix_flat_t f;
        svg_pie_mix_flat_set(&f, mix, (uint32_t)round, true);
        svg_pie_mix_flat(flat, 0, 16, &f);
        svg_pie_mix_line(line, 2u, ends, (uint32_t)round, false);
        for (int i = 0; i < 16; ++i) {
            const uint16_t want = svg_pie_mix_pixel(from[i], mix, (uint32_t)i, (uint32_t)round);
            assert(flat[i] == want);
            /* 直線は、掛け算の端数を 2 回捨てる分だけ、1 段まで小さくなってよい */
            assert((want >> 11) - (line[i] >> 11) <= 1 && (want >> 11) >= (line[i] >> 11));
            assert(((want >> 5) & 63) - ((line[i] >> 5) & 63) <= 1 && ((want >> 5) & 63) >= ((line[i] >> 5) & 63));
            assert((want & 31) - (line[i] & 31) <= 1 && (want & 31) >= (line[i] & 31));
        }
    }

    static const char *const svg[3] = {
        /* 縁だけが明るい輪: 色の折れ目が 8 画素の途中に来る */
        "<svg viewBox='0 0 320 240'><defs><radialGradient id='g'><stop stop-color='#205080'/><stop offset='.86' stop-color='#205080'/>"
        "<stop offset='.93' stop-color='#FFE0A0'/><stop offset='1' stop-color='#205080'/></radialGradient></defs>"
        "<rect width='320' height='240' fill='#205080'/><circle cx='160' cy='120' r='60' fill='url(#g)'/></svg>",
        /* 横のグラデーションの中の細い線 */
        "<svg viewBox='0 0 320 240'><defs><linearGradient id='g'><stop stop-color='#203040'/><stop offset='.5' stop-color='#203040'/>"
        "<stop offset='.53' stop-color='#FFFFFF'/><stop offset='.56' stop-color='#203040'/></linearGradient></defs>"
        "<rect width='320' height='240' fill='url(#g)'/></svg>",
        /* 太くてとがった角、丸い角、閉じた線。半分は帯の外から先だけが入る */
        "<svg viewBox='0 0 320 240' fill='none' stroke-width='18'><path d='M20 200 L60 60 L100 200' stroke='#F80' stroke-miterlimit='12'/>"
        "<path d='M130 40 C150 260 190 260 210 40 Z' stroke='#0AF' stroke-linejoin='round'/>"
        "<path d='M240 200 L270 30 L300 200' stroke='#5D5' stroke-linecap='square' stroke-linejoin='bevel'/></svg>"
    };
    static uint16_t full[320 * 240], other[320 * 240];
    for (int v = 0; v < 3; ++v) {
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, g_ir_buf, sizeof(g_ir_buf));
        assert(svg_interpreter_compile_svg(&ic, svg[v], strlen(svg[v])));
        svg_renderer_init(&g_rend, full, 320, 240);
        svg_renderer_set_antialias(&g_rend, true);
        svg_renderer_set_dither(&g_rend, true);
        assert(svg_renderer_render_ir(&g_rend, g_ir_buf, ic.out_len, 0u));
        for (uint16_t y = 0; y < 240u; y = (uint16_t)(y + 8u)) {
            assert(svg_renderer_render_ir_band(&g_rend, g_ir_buf, ic.out_len, other + (size_t)y * 320u, y, 8u, 320u, 0u));
        }
        assert(memcmp(full, other, sizeof(full)) == 0);
        svg_renderer_init(&g_rend, other, 320, 240);
        svg_renderer_set_antialias(&g_rend, true);
        assert(svg_renderer_render_ir(&g_rend, g_ir_buf, ic.out_len, 0u));
        int worst = 0;
        for (size_t i = 0; i < 320u * 240u; ++i) {
            const int r = abs((full[i] >> 11) - (other[i] >> 11)), g = abs(((full[i] >> 5) & 63) - ((other[i] >> 5) & 63));
            const int b = abs((full[i] & 31) - (other[i] & 31));
            if (r > worst) worst = r;
            if (b > worst) worst = b;
            if (g / 2 > worst) worst = g / 2;
        }
        if (worst > 3) {
            printf("[FAIL] 37. picture %d differs by %d/31 from the plain one\n", v, worst);
            assert(false);
        }
    }
    printf("[PASS] 37. Fast gradient spans, off-band edges and round joins keep the picture verified.\n");
}

/* 不透明度のまとめ掛け、ぼかし、影、ゆがみ、linearRGB の色を、式で求めた値と比べる */
#define FX_T_W 120
#define FX_T_H 80
static uint8_t fx_t_memory[256 * 1024];
static bool apply_fx_packet(const uint8_t *pkt, size_t len, void *arg) {
    return svg_renderer_apply_packet((svg_renderer_ctx_t *)arg, pkt, len);
}

static void fx_render(const char *body, uint16_t *fb, size_t memory, svg_anim_timeline_t *tl, float t_ms) {
    static uint8_t ir[8192], slot[2][8192], pkt[8400];
    static svg_interpreter_ctx_t ic;
    static svg_renderer_ctx_t rc;
    static char svg[4096];
    const int n = snprintf(svg, sizeof(svg), "<svg viewBox='0 0 120 80'>%s</svg>", body);
    assert(n > 0 && (size_t)n < sizeof(svg));
    svg_interpreter_init(&ic, ir, sizeof(ir));
    if (tl) svg_interpreter_set_anim_timeline(&ic, tl);
    assert(svg_interpreter_compile_svg(&ic, svg, (size_t)n));
    svg_renderer_init(&rc, fb, FX_T_W, FX_T_H);
    svg_renderer_attach_ir_buffers(&rc, slot[0], slot[1], sizeof(slot[0]));
    svg_renderer_set_antialias(&rc, true);
    if (memory > 0u) svg_renderer_set_filter_memory(&rc, fx_t_memory, memory, NULL);
    g_forbid_heap = true;
    size_t len = svg_interpreter_build_scene_packet(pkt, sizeof(pkt), ir, ic.out_len);
    assert(len > 0u && svg_renderer_apply_packet(&rc, pkt, len));
    len = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_FRAME_COMMIT, 0, NULL, 0);
    assert(svg_renderer_apply_packet(&rc, pkt, len));
    if (tl) assert(svg_anim_step(tl, t_ms, true, true, pkt, sizeof(pkt), apply_fx_packet, &rc) >= 0);
    assert(svg_renderer_render_active(&rc, 0xFFFFu));
    g_forbid_heap = false;
}

static int fx_r(const uint16_t *fb, int x, int y) { return (fb[y * FX_T_W + x] >> 11) * 255 / 31; }
static int fx_g(const uint16_t *fb, int x, int y) { return ((fb[y * FX_T_W + x] >> 5) & 63) * 255 / 63; }
static int fx_b(const uint16_t *fb, int x, int y) { return (fb[y * FX_T_W + x] & 31) * 255 / 31; }
static bool fx_near(const uint16_t *fb, int x, int y, int r, int g, int b, int tol) {
    const bool ok = abs(fx_r(fb, x, y) - r) <= tol && abs(fx_g(fb, x, y) - g) <= tol && abs(fx_b(fb, x, y) - b) <= tol;
    if (!ok) printf("(%d,%d) is %d %d %d, expected %d %d %d\n", x, y, fx_r(fb, x, y), fx_g(fb, x, y), fx_b(fb, x, y), r, g, b);
    return ok;
}

static void test_opacity_groups_and_filters(void) {
    static uint16_t fb[FX_T_W * FX_T_H], fb2[FX_T_W * FX_T_H];
    static svg_anim_timeline_t tl;

    /* 重なる 2 つに opacity=.5: 重なった所に下の赤は透けない */
    fx_render("<g opacity='.5'><rect x='10' y='10' width='40' height='40' fill='#f00'/><rect x='30' y='10' width='40' height='40' fill='#00f'/></g>"
              "<circle cx='95' cy='30' r='15' fill='#0f0' stroke='#000' stroke-width='10' opacity='.5'/>", fb, 0u, NULL, 0.0f);
    assert(fx_near(fb, 20, 30, 255, 128, 128, 9) && fx_near(fb, 40, 30, 128, 128, 255, 9) && fx_near(fb, 60, 30, 128, 128, 255, 9));
    assert(fx_near(fb, 95, 30, 128, 255, 128, 9) && fx_near(fb, 95, 17, 128, 128, 128, 9)); /* 線の内側の半分に塗りが透けない */
    /* 動く不透明度も、まとめて掛かる */
    fx_render("<g opacity='1'><animate attributeName='opacity' from='1' to='0' dur='1s'/><rect x='10' y='10' width='40' height='40' fill='#f00'/>"
              "<rect x='30' y='10' width='40' height='40' fill='#00f'/></g>", fb, 0u, &tl, 500.0f);
    assert(fx_near(fb, 40, 30, 128, 128, 255, 9));

    /* ぼかした縁は、境目で半分になり、左右対称。離れれば元のまま */
    const char *blur = "<defs><filter id='b' x='-50%' y='-50%' width='200%' height='200%'><feGaussianBlur stdDeviation='4'/></filter></defs>"
                       "<rect x='40' y='20' width='40' height='40' filter='url(#b)'/>";
    fx_render(blur, fb, sizeof(fx_t_memory), NULL, 0.0f);
    assert(fx_near(fb, 60, 40, 0, 0, 0, 9) && fx_near(fb, 20, 40, 255, 255, 255, 9));
    const int edge = (fx_g(fb, 39, 40) + fx_g(fb, 40, 40)) / 2;
    assert(edge > 118 && edge < 138);
    assert(abs(fx_g(fb, 36, 40) - 255 * 809 / 1000) <= 12); /* 縁から 3.5 画素: 正規分布の 0.809 */
    for (int d = 0; d < 14; ++d) assert(abs(fx_g(fb, 39 - d, 40) - fx_g(fb, 80 + d, 40)) <= 12);
    /* 置き場所がなければ、ぼかさずに描く */
    fx_render(blur, fb2, 0u, NULL, 0.0f);
    assert(fx_near(fb2, 42, 40, 0, 0, 0, 0) && fx_near(fb2, 37, 40, 255, 255, 255, 0));
    /* 置き場所が小さければ、粗くして描く */
    fx_render(blur, fb2, 700u, NULL, 0.0f);
    assert(fx_near(fb2, 60, 40, 0, 0, 0, 40) && fx_g(fb2, 37, 40) < 250);

    /* 赤と緑をぼかした境目: 光の強さで混ぜる (初期値) と 188、画面の値のままだと 128 */
    for (int linear = 0; linear < 2; ++linear) {
        char s[400];
        snprintf(s, sizeof(s), "<filter id='b' color-interpolation-filters='%s'><feGaussianBlur stdDeviation='5'/></filter>"
                 "<g filter='url(#b)'><rect x='10' y='5' width='50' height='70' fill='#f00'/><rect x='60' y='5' width='50' height='70' fill='#0f0'/></g>",
                 linear ? "linearRGB" : "sRGB");
        fx_render(s, fb, sizeof(fx_t_memory), NULL, 0.0f);
        const int want = linear ? 188 : 128;
        assert(abs((fx_r(fb, 59, 40) + fx_r(fb, 60, 40)) / 2 - want) <= 14 && abs((fx_g(fb, 59, 40) + fx_g(fb, 60, 40)) / 2 - want) <= 14);
        /* グラデーションの中間も同じ */
        snprintf(s, sizeof(s), "<linearGradient id='g' color-interpolation='%s'><stop stop-color='#f00'/><stop offset='1' stop-color='#0f0'/></linearGradient>"
                 "<rect width='120' height='80' fill='url(#g)'/>", linear ? "linearRGB" : "sRGB");
        fx_render(s, fb, 0u, NULL, 0.0f);
        assert(fx_near(fb, 60, 40, want, want, 0, 9) && fx_near(fb, 0, 40, 255, 0, 0, linear ? 24 : 9));
    }

    /* 影: ずらした所に、指定した色と濃さで出る。元の絵は上に残る */
    fx_render("<rect x='20' y='20' width='40' height='30' fill='#ff0' filter='drop-shadow(10px 10px 0 rgba(0,0,255,.5))'/>", fb, sizeof(fx_t_memory), NULL, 0.0f);
    assert(fx_near(fb, 30, 30, 255, 255, 0, 4) && fx_near(fb, 65, 55, 128, 128, 255, 9) && fx_near(fb, 25, 55, 255, 255, 255, 0));

    /* らくがき: 線は動くが、scale の半分より遠くへは行かない。scale=0 は元のまま */
    const char *line = "<path d='M10 40H110' stroke='#000' stroke-width='2'/>";
    char s[512];
    fx_render(line, fb2, 0u, NULL, 0.0f);
    for (int scale = 0; scale <= 20; scale += 20) {
        snprintf(s, sizeof(s), "<filter id='w' filterUnits='userSpaceOnUse' x='0' y='0' width='120' height='80'><feTurbulence baseFrequency='.05' numOctaves='2' type='fractalNoise'/>"
                 "<feDisplacementMap in='SourceGraphic' scale='%d' xChannelSelector='R' yChannelSelector='G'/></filter><g filter='url(#w)'>%s</g>", scale, line);
        fx_render(s, fb, 0u, NULL, 0.0f);
        if (scale == 0) {
            assert(memcmp(fb, fb2, sizeof(fb)) == 0);
            continue;
        }
        assert(memcmp(fb, fb2, sizeof(fb)) != 0);
        size_t dark = 0u;
        for (int y = 0; y < FX_T_H; ++y) for (int x = 0; x < FX_T_W; ++x) {
            if (fx_g(fb, x, y) > 200) continue;
            dark++;
            assert(y >= 40 - 12 && y <= 40 + 12);
        }
        assert(dark > 150u);
    }

    /* 乱数表を残しておける数より多くの seed を使っても、1 つずつ描いたときと同じ形になる */
    enum { SEEDS = SVG_RENDER_NOISE_TABLES + 2u };
    static char all[4096], one[1024];
    size_t n_all = 0u;
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = 0; i < (int)SEEDS; ++i) {
            const int y = 8 + i * 12;
            snprintf(one, sizeof(one), "<filter id='w%d' filterUnits='userSpaceOnUse' x='0' y='0' width='120' height='80'><feTurbulence baseFrequency='.05' numOctaves='2' type='fractalNoise' seed='%d'/>"
                     "<feDisplacementMap in='SourceGraphic' scale='8' xChannelSelector='R' yChannelSelector='G'/></filter><path d='M10 %dH110' stroke='#000' stroke-width='2' filter='url(#w%d)'/>", i, i * 7, y, i);
            if (pass == 0) {
                n_all += (size_t)snprintf(all + n_all, sizeof(all) - n_all, "%s", one);
                continue;
            }
            fx_render(one, fb2, 0u, NULL, 0.0f);
            assert(memcmp(fb + (y - 6) * FX_T_W, fb2 + (y - 6) * FX_T_W, 12u * FX_T_W * sizeof(fb[0])) == 0);
        }
        if (pass == 0) fx_render(all, fb, 0u, NULL, 0.0f);
    }

    /* <animate> で stdDeviation を動かす */
    const char *grow = "<filter id='b' x='-1' y='-1' width='3' height='3'><feGaussianBlur stdDeviation='0'><animate attributeName='stdDeviation' from='0' to='8' dur='1s'/></feGaussianBlur></filter>"
                       "<rect x='50' y='30' width='20' height='20' filter='url(#b)'/>";
    fx_render(grow, fb, sizeof(fx_t_memory), &tl, 0.0f);
    assert(tl.dropped_tracks == 0u && tl.track_count == 1u);
    assert(fx_near(fb, 60, 40, 0, 0, 0, 0) && fx_near(fb, 44, 40, 255, 255, 255, 0));
    fx_render(grow, fb, sizeof(fx_t_memory), &tl, 999.0f);
    assert(fx_g(fb, 60, 40) > 60 && fx_g(fb, 44, 40) < 220);

    /* <animate> の後でも、線の端の形は正しく引き継ぐ: 丸い端の線の次の、平らな端の線 */
    fx_render("<path d='M20 20H60' stroke='#000' stroke-width='16' stroke-linecap='round'><animate attributeName='opacity' values='1;1' dur='1s'/></path>"
              "<path d='M20 60H60' stroke='#000' stroke-width='16'/>", fb, 0u, &tl, 0.0f);
    assert(fx_near(fb, 15, 20, 0, 0, 0, 0) && fx_near(fb, 15, 60, 255, 255, 255, 0));
    printf("[PASS] 38. Opacity groups, blur, shadow, displacement and linear-light colours verified.\n");
}

/* 取っておいた形を使っても、毎回計算した絵と同じ。横に長い形、自分と交わる形、別のシーンへの切り替え */
static void test_kept_shapes(void) {
    static uint32_t memory[SVG_RENDER_SHAPE_MIN_BYTES / 4u];
    static uint16_t fb_plain[320 * 240];
    static svg_renderer_ctx_t plain;
    static uint8_t ir[IR_MAX_BUFFER_BYTES], slots[2][IR_MAX_BUFFER_BYTES], pkt[IR_MAX_BUFFER_BYTES + 64u];
    svg_renderer_init(&g_rend, g_fb_320, 320, 240);
    svg_renderer_init(&plain, fb_plain, 320, 240);
    svg_renderer_attach_ir_buffers(&g_rend, g_slot_a, g_slot_b, sizeof(g_slot_a));
    svg_renderer_attach_ir_buffers(&plain, slots[0], slots[1], sizeof(slots[0]));
    svg_renderer_set_antialias(&g_rend, true);
    svg_renderer_set_antialias(&plain, true);
    assert(!svg_renderer_set_shape_memory(&g_rend, memory, sizeof(memory) - 4u));
    assert(svg_renderer_set_shape_memory(&g_rend, memory, sizeof(memory)));
    for (int scene = 0; scene < 4; ++scene) {
        char svg[1024];
        snprintf(svg, sizeof(svg), "<svg viewBox='0 0 320 240'><rect width='320' height='240' fill='#124'/>"
                 "<path d='M4 %d L316 60 L316 70 L4 190 L160 4 L%d 230 L4 60 L4 50 L300 200 L310 190 L20 200 L10 210 Z' fill='#e83' fill-rule='%s' stroke='#fff' stroke-width='%d'/>"
                 "<path d='M4 92 L80 94 L160 92 L316 94 L316 112 L160 114 L80 110 L4 112 L3 108 L2 104 L2 100 L3 96 Z' fill='#48f'/>"
                 "<circle cy='90' r='20' fill='#4f8'><animate attributeName='cx' values='20;300' dur='2s'/></circle></svg>",
                 40 + 9 * scene, 200 + 20 * scene, (scene & 1) ? "nonzero" : "evenodd", 3 + scene);
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        svg_interpreter_set_anim_timeline(&ic, &g_mtl);
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        size_t n = svg_interpreter_build_scene_packet(pkt, sizeof(pkt), ir, ic.out_len);
        assert(n && svg_renderer_apply_packet(&g_rend, pkt, n) && svg_renderer_apply_packet(&plain, pkt, n));
        n = ir_packet_pack(pkt, sizeof(pkt), IR_PKT_FRAME_COMMIT, 0u, NULL, 0u);
        assert(svg_renderer_apply_packet(&g_rend, pkt, n) && svg_renderer_apply_packet(&plain, pkt, n));
        for (int f = 0; f < 10; ++f) {
            uint8_t a[256];
            svg_rect_t r;
            assert(svg_anim_step(&g_mtl, (float)f * 210.0f, true, true, a, sizeof(a), single_anim_sink, &g_rend) >= 0);
            assert(svg_anim_step(&g_mtl, (float)f * 210.0f, true, true, a, sizeof(a), single_anim_sink, &plain) >= 0);
            assert(svg_renderer_render_changes(&g_rend, 0u, &r) && svg_renderer_render_changes(&plain, 0u, &r));
            assert(memcmp(g_fb_320, fb_plain, sizeof(fb_plain)) == 0);
        }
        assert(memory[1] == 2u); /* 取っておいた形の数 */
    }
    printf("[PASS] Kept shapes draw the same picture, across scenes too.\n");
}

static void test_link_nodes_and_pick(void) {
    /* 中を指す <a> だけがノードになり、文書の順に表に載る。外への URL・<defs> の中・<use> の href は数えない */
    static uint8_t ir[IR_MAX_BUFFER_BYTES];
    const char *svg = "<svg viewBox='0 0 320 240'><defs><a href='#x'><rect id='r' width='10' height='10'/></a></defs>"
                      "<a href='#left'><rect x='20' y='20' width='60' height='40' fill='#f00'/></a>"
                      "<a href='https://example.com'><rect x='100' y='20' width='60' height='40' fill='#0f0'/></a>"
                      "<use href='#r' x='200' y='20'/>"
                      "<a xlink:href='#right'><g><circle cx='260' cy='180' r='30' fill='#00f'/><text x='240' y='185'>ok</text></g></a></svg>";
    svg_interpreter_ctx_t ic;
    svg_interpreter_init(&ic, ir, sizeof(ir));
    assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
    assert(ic.link_count == 2u && ic.link_node[0] > 0u && ic.link_node[1] > 0u && ic.link_node[0] != ic.link_node[1]);
    svg_renderer_init(&g_rend, g_fb_320, 320, 240);
    assert(svg_renderer_render_ir(&g_rend, ir, ic.out_len, 0x0000u));
    assert(g_fb_320[40 * 320 + 50] != 0u && g_fb_320[180 * 320 + 260] != 0u); /* <a> の中身も描く */
    uint16_t ids[8];
    size_t n = svg_renderer_pick(&g_rend, 50, 40, 0, ids, 8);
    assert(n == 1u && ids[0] == ic.link_node[0]);
    n = svg_renderer_pick(&g_rend, 260, 180, 0, ids, 8);
    bool found = false;
    for (size_t i = 0; i < n; ++i) found = found || ids[i] == ic.link_node[1];
    assert(found);
    assert(svg_renderer_pick(&g_rend, 130, 40, 0, ids, 8) == 0u);     /* 外への URL はノードにならない */
    assert(svg_renderer_pick(&g_rend, 85, 40, 0, ids, 8) == 0u);      /* 少し外れると当たらない */
    assert(svg_renderer_pick(&g_rend, 85, 40, 8, ids, 8) == 1u);      /* 広げれば当たる */
    printf("[PASS] Local <a> links become nodes in document order; pick returns the touched nodes.\n");
}

/* 濃さに倍率を掛けて混ぜる: どの境界・長さ・倍率でも、1 画素ずつの式と同じになり、範囲の外には書かない */
static void test_blend_cover(void) {
    static uint16_t SVG_PIE_ALIGN16 from[176], dst[176];
    static uint8_t SVG_PIE_ALIGN16 alpha[176];
    uint32_t seed = 11u;
    g_forbid_heap = true;
    for (int round = 0; round < 6000; ++round) {
        for (int i = 0; i < 176; ++i) {
            seed = seed * 1103515245u + 12345u;
            from[i] = dst[i] = (uint16_t)(seed >> 16);
            seed = seed * 1103515245u + 12345u;
            alpha[i] = (seed >> 28) == 0u ? 0u : (seed >> 28) == 1u ? 255u : (uint8_t)(seed >> 16);
        }
        seed = seed * 1103515245u + 12345u;
        const uint32_t rgb = round == 0 ? 0xFFFFFF00u : round == 1 ? 0u : seed & 0xFFFFFF00u;
        const size_t off = (size_t)round % 8u, aoff = (round & 8) ? off : (size_t)(seed >> 3) % 8u, len = (size_t)(seed >> 9) % 161u;
        const uint32_t scale = round % 3 == 0 ? 255u : round % 3 == 1 ? (uint32_t)(round / 3) % 256u : (seed >> 20) % 256u;
        const bool swap = (round & 16) != 0;
        svg_pie_blend_cover_rgb565(dst + off, alpha + aoff, len, rgb, scale, swap);
        for (size_t i = 0; i < 176u; ++i) {
            uint16_t want = from[i];
            if (i >= off && i < off + len) {
                if (swap) want = (uint16_t)((want >> 8) | (want << 8));
                want = ref_blend_rgb565_native(want, (uint8_t)(rgb >> 24), (uint8_t)(rgb >> 16), (uint8_t)(rgb >> 8),
                                               (uint8_t)((alpha[i - off + aoff] * scale + 127u) / 255u));
                if (swap) want = (uint16_t)((want >> 8) | (want << 8));
            }
            assert(dst[i] == want);
        }
    }
    g_forbid_heap = false;
    printf("[PASS] Coverage with a scale blends like the formula at every alignment, length and scale.\n");
}

/* マスクの明るさ: 1 色のマスクを通した白が、明るさの式の濃さになる */
static void test_mask_brightness(void) {
    static uint8_t ir[2048];
    uint32_t seed = 5u;
    for (int round = 0; round < 600; ++round) {
        seed = seed * 1103515245u + 12345u;
        const uint32_t rgb = round == 0 ? 0u : round == 1 ? 0xFFFFFFu : seed >> 8;
        char svg[320];
        snprintf(svg, sizeof(svg), "<svg viewBox='0 0 16 16'><defs><mask id='m'><rect width='16' height='16' fill='#%06x'/></mask></defs>"
                 "<rect width='16' height='16' fill='#fff' mask='url(#m)'/></svg>", (unsigned)rgb);
        svg_interpreter_ctx_t ic;
        svg_interpreter_init(&ic, ir, sizeof(ir));
        assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
        svg_renderer_init(&g_rend, g_fb_128, 16, 16);
        svg_renderer_set_antialias(&g_rend, true);
        assert(svg_renderer_render_ir(&g_rend, ir, ic.out_len, 0u));
        uint32_t r = (rgb >> 19) & 31u, g = (rgb >> 10) & 63u, b = (rgb >> 3) & 31u; /* マスクの絵は RGB565 */
        r = (r << 3) | (r >> 2);
        g = (g << 2) | (g >> 4);
        b = (b << 3) | (b >> 2);
        const uint16_t want = ref_blend_rgb565_native(0u, 255u, 255u, 255u, (uint8_t)((54u * r + 183u * g + 19u * b + 128u) >> 8));
        for (int i = 0; i < 256; ++i) assert(g_fb_128[i] == want);
    }
    printf("[PASS] Mask brightness from tables matches the formula.\n");
}

/* 端も角も丸い線。距離の式から求めた濃さと比べ、帯に分けても同じ絵になることを確かめる */
static double segment_distance(double px, double py, const float *a, const float *b) {
    const double dx = (double)b[0] - a[0], dy = (double)b[1] - a[1], len = dx * dx + dy * dy;
    double t = len > 0.0 ? ((px - a[0]) * dx + (py - a[1]) * dy) / len : 0.0;
    t = t < 0.0 ? 0.0 : t > 1.0 ? 1.0 : t;
    return hypot(px - a[0] - t * dx, py - a[1] - t * dy);
}

static void check_round_stroke(float pt[][2], int points, float width) {
    enum { W = 160, H = 120 };
    static uint16_t full[W * H], bands[W * H];
    static char svg[64 * 1024];
    static svg_interpreter_ctx_t ic;
    size_t n = (size_t)snprintf(svg, sizeof(svg), "<svg viewBox='0 0 160 120'><path fill='none' stroke='#fff' stroke-linecap='round' stroke-linejoin='round' stroke-width='%g' d='", (double)width);
    for (int i = 0; i < points; ++i) n += (size_t)snprintf(svg + n, sizeof(svg) - n, "%c%.3f %.3f", i ? 'L' : 'M', (double)pt[i][0], (double)pt[i][1]);
    n += (size_t)snprintf(svg + n, sizeof(svg) - n, "'/></svg>");
    assert(n < sizeof(svg));
    svg_interpreter_init(&ic, g_ir_buf, sizeof(g_ir_buf));
    assert(svg_interpreter_compile_svg(&ic, svg, n));
    svg_renderer_init(&g_rend, full, W, H);
    svg_renderer_set_antialias(&g_rend, true);
    g_forbid_heap = true;
    assert(svg_renderer_render_ir(&g_rend, g_ir_buf, ic.out_len, 0u));
    for (uint16_t y = 0; y < H; y = (uint16_t)(y + 7u)) {
        const uint16_t h = (uint16_t)(H - y < 7 ? H - y : 7);
        assert(svg_renderer_render_ir_band(&g_rend, g_ir_buf, ic.out_len, bands + (size_t)y * W, y, h, W, 0u));
    }
    g_forbid_heap = false;
    assert(memcmp(full, bands, sizeof(full)) == 0);
    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            double d = 1e9;
            for (int i = 1; i < points; ++i) {
                const double v = segment_distance(x + 0.5, y + 0.5, pt[i - 1], pt[i]);
                if (v < d) d = v;
            }
            double c = width * 0.5 + 0.5 - d;
            c = c < 0.0 ? 0.0 : c > 1.0 ? 1.0 : c;
            const int want = (int)(c * 255.0 + 0.5) >> 2, got = (full[y * W + x] >> 5) & 63;
            if (abs(want - got) > 1) {
                printf("[FAIL] round stroke, %d points, width %g: %d,%d is %d, not %d (of 63)\n", points, (double)width, x, y, got, want);
                assert(false);
            }
        }
    }
}

static void test_round_strokes(void) {
    static float pt[1600][2];
    uint32_t seed = 2026u;
    for (int round = 0; round < 400; ++round) {
        const int points = 2 + round % 5, kind = round % 8;
        for (int i = 0; i < points; ++i) {
            for (int k = 0; k < 2; ++k) {
                seed = seed * 1103515245u + 12345u;
                pt[i][k] = (float)(seed >> 16) / 65536.0f * (k ? 160.0f : 200.0f) - 20.0f;
            }
            if (i > 0 && kind == 0) pt[i][1] = pt[0][1];                       /* 水平 */
            if (i > 0 && kind == 1) pt[i][0] = pt[0][0];                       /* 垂直 */
            if (i > 0 && kind == 2) pt[i][1] = pt[0][1] + (float)i * 0.01f;    /* ほぼ水平 */
            if (i > 0 && kind == 3) pt[i][0] = pt[0][0] + (float)i * 0.01f;    /* ほぼ垂直 */
            if (i > 0 && kind == 4) {                                          /* 短い */
                pt[i][0] = pt[0][0] + (float)(seed >> 20 & 7u) * 0.3f;
                pt[i][1] = pt[0][1] + (float)(seed >> 24 & 7u) * 0.3f;
            }
            if (i > 0 && kind == 5) pt[i][0] *= 60.0f;                         /* 画面のずっと外まで */
            for (int k = 0; k < 2; ++k) pt[i][k] = roundf(pt[i][k] * 1000.0f) / 1000.0f;
        }
        static const float WIDTH[6] = { 1.0f, 1.5f, 3.0f, 9.0f, 40.0f, 130.0f };
        check_round_stroke(pt, points, WIDTH[round / 8 % 6]);
    }
    /* 控えに入りきらない数の線分 */
    for (int i = 0; i < 1600; ++i) {
        pt[i][0] = roundf((80.0f + 0.045f * (float)i * cosf((float)i * 0.05f)) * 1000.0f) / 1000.0f;
        pt[i][1] = roundf((60.0f + 0.035f * (float)i * sinf((float)i * 0.05f)) * 1000.0f) / 1000.0f;
    }
    assert(1599u > SVG_RENDER_STROKE_PRE);
    check_round_stroke(pt, 1600, 2.5f);
    assert(sizeof(g_rend.scratch.stroke_pre) <= sizeof(g_rend.scratch.edges));
    printf("[PASS] Round strokes match the distance to the line, whole and in bands, with more segments than are kept.\n");
}

/* IR を 1 命令ずつ手で書く */
typedef struct { uint8_t buf[8192]; size_t len; } raw_ir_t;
static void raw_bytes(raw_ir_t *r, const void *d, size_t n) {
    assert(r->len + n <= sizeof(r->buf));
    if (n > 0u) memcpy(r->buf + r->len, d, n);
    r->len += n;
}
static void raw_op(raw_ir_t *r, uint8_t op, const void *d, size_t n) { raw_bytes(r, &op, 1u); raw_bytes(r, d, n); }
static void raw_xy(raw_ir_t *r, uint8_t op, q16_16_t x, q16_16_t y) { const q16_16_t p[2] = { x, y }; raw_op(r, op, p, sizeof(p)); }
static void raw_view(raw_ir_t *r, q16_16_t w, q16_16_t h) { const q16_16_t v[4] = { 0, 0, w, h }; raw_op(r, IR_OP_SET_VIEWBOX, v, sizeof(v)); }
static void raw_fill(raw_ir_t *r, uint32_t rgba) { uint8_t d[5] = { 0 }; memcpy(d, &rgba, 4u); raw_op(r, IR_OP_SET_FILL, d, sizeof(d)); }
static void raw_stroke(raw_ir_t *r, uint32_t rgba, q16_16_t width, uint8_t cap, uint8_t join) {
    uint8_t d[8], s[6] = { cap, join };
    const q16_16_t miter = Q16_16_ONE * 4;
    memcpy(d, &rgba, 4u);
    memcpy(d + 4, &width, 4u);
    memcpy(s + 2, &miter, 4u);
    raw_op(r, IR_OP_SET_STROKE, d, sizeof(d));
    raw_op(r, IR_OP_SET_STROKE_STYLE, s, sizeof(s));
}

/* ぼかしの命令 (IR_OP_FILTER から IR_OP_END_FILTER まで) を、コンパイルした IR から取り出す */
static void raw_take_filter(raw_ir_t *out) {
    static uint8_t ir[4096];
    const char *svg = "<svg viewBox='0 0 320 240'><filter id='b'><feGaussianBlur stdDeviation='6'/></filter>"
                      "<path d='M-90 -60 L320 200 L320 240 L-90 70 Z' fill='#4af' filter='url(#b)'/></svg>";
    svg_interpreter_ctx_t ic;
    svg_interpreter_init(&ic, ir, sizeof(ir));
    assert(svg_interpreter_compile_svg(&ic, svg, strlen(svg)));
    out->len = 0u;
    for (size_t i = 0u; i + 1u + sizeof(ir_filter_head_t) < ic.out_len && out->len == 0u; ++i) {
        ir_filter_head_t h;
        memcpy(&h, ir + i + 1u, sizeof(h));
        const size_t n = 1u + sizeof(h) + h.param_count * 4u + h.layer_count * sizeof(ir_filter_layer_t) + h.byte_len + 1u;
        if (ir[i] == IR_OP_FILTER && i + n <= ic.out_len && ir[i + n - 1u] == IR_OP_END_FILTER) raw_bytes(out, ir + i, n);
    }
    assert(out->len > 0u);
}

static void test_path_cut_by_nested_picture(void) {
    /* 壊れた IR では、パスの途中にマスクやフィルターが挟まることがある。中身の描画は同じ作業場所を使うので、
     * 途中のパスは捨てる。前は、上書きされた線分 (絵の画素) を座標として読み、配列の外に書いていた */
    static uint8_t mem[256 * 1024];
    static uint16_t fb_alone[320 * 240];
    static raw_ir_t mask, filter, cut, alone;
    const uint32_t white = 0xFFFFFFFFu, red = 0xFF4020FFu;

    mask.len = 0u;
    raw_fill(&mask, white);
    raw_stroke(&mask, white, Q16_16_ONE * 9, IR_LINECAP_ROUND, IR_LINEJOIN_ROUND);
    for (int i = 0; i < 40; ++i) raw_xy(&mask, i ? IR_OP_LINE_TO : IR_OP_MOVE_TO, (10 + 7 * i) * Q16_16_ONE, ((i & 1) ? 200 : 60) * Q16_16_ONE);
    raw_op(&mask, IR_OP_DRAW_PATH, NULL, 0u);
    const uint16_t mask_len = (uint16_t)mask.len;

    raw_take_filter(&filter);

    for (int k = 0; k < 24; ++k) {
        const bool by_mask = (k & 1) != 0;
        static const uint8_t joins[3] = { IR_LINEJOIN_MITER, IR_LINEJOIN_ROUND, IR_LINEJOIN_BEVEL };
        for (int with_path = 0; with_path < 2; ++with_path) {
            raw_ir_t *r = with_path ? &cut : &alone;
            r->len = 0u;
            raw_view(r, 320 * Q16_16_ONE, 240 * Q16_16_ONE);
            raw_fill(r, red);
            raw_stroke(r, 0x20FF4080u, Q16_16_ONE * 5, (k & 4) ? IR_LINECAP_ROUND : IR_LINECAP_BUTT, joins[k / 8]);
            for (int i = 0; with_path && i < 60; ++i) {
                raw_xy(r, i ? IR_OP_LINE_TO : IR_OP_MOVE_TO, (5 + 5 * i) * Q16_16_ONE, ((i % 3) * 90 + 20) * Q16_16_ONE);
            }
            if (with_path) raw_op(r, IR_OP_CLOSE_PATH, NULL, 0u);
            if (by_mask) {
                raw_op(r, IR_OP_PUSH_MASK, &mask_len, 2u);
                raw_bytes(r, mask.buf, mask.len);
            } else {
                raw_bytes(r, filter.buf, filter.len);
            }
            raw_op(r, IR_OP_DRAW_PATH, NULL, 0u);
            if (by_mask) { /* マスクは、次のパスに効く */
                raw_xy(r, IR_OP_MOVE_TO, 0, 0);
                raw_xy(r, IR_OP_LINE_TO, 320 * Q16_16_ONE, 0);
                raw_xy(r, IR_OP_LINE_TO, 320 * Q16_16_ONE, 240 * Q16_16_ONE);
                raw_op(r, IR_OP_DRAW_PATH, NULL, 0u);
                raw_op(r, IR_OP_POP_MASK, NULL, 0u);
            }
            svg_renderer_init(&g_rend, g_fb_320, 320, 240);
            svg_renderer_set_antialias(&g_rend, (k & 2) == 0);
            svg_renderer_set_filter_memory(&g_rend, mem, sizeof(mem), NULL);
            g_forbid_heap = true;
            assert(svg_renderer_render_ir(&g_rend, r->buf, r->len, 0x0000u));
            g_forbid_heap = false;
            if (!with_path) memcpy(fb_alone, g_fb_320, sizeof(fb_alone));
        }
        bool drawn = false;
        for (size_t i = 0u; i < 320u * 240u && !drawn; ++i) drawn = fb_alone[i] != 0u;
        assert(drawn);
        assert(memcmp(g_fb_320, fb_alone, sizeof(fb_alone)) == 0);
    }
    printf("[PASS] A path cut by a mask or a filter is dropped, not read back from reused memory.\n");
}

static void test_filter_between_viewboxes(void) {
    /* 壊れた IR では、フィルターの間で viewBox が変わることがある。用意した絵と描く先の倍率が大きく違っても、
     * 引き伸ばす刻みが 0 になって 0 で割ったり、あふれたりしない */
    static uint8_t mem[256 * 1024];
    static raw_ir_t filter, r;
    raw_take_filter(&filter);
    for (int a = 4; a < 31; ++a) {
        for (int b = 4; b < 31; ++b) {
            r.len = 0u;
            raw_view(&r, 1 << a, 1 << a);
            raw_bytes(&r, filter.buf, filter.len);
            raw_view(&r, 1 << b, 1 << b);
            raw_bytes(&r, filter.buf, filter.len);
            svg_renderer_init(&g_rend, g_fb_320, 320, 240);
            svg_renderer_set_antialias(&g_rend, true);
            svg_renderer_set_filter_memory(&g_rend, mem, sizeof(mem), NULL);
            assert(svg_renderer_render_ir(&g_rend, r.buf, r.len, 0x0000u));
        }
    }
    printf("[PASS] Blurred pictures survive a viewBox that changes between filters.\n");
}

static void test_coordinates_beyond_int32(void) {
    /* viewBox がとても小さいと、画面の座標は int32_t に入らない。それでも、画面を横切る形は描く */
    static raw_ir_t r;
    const q16_16_t vw = 128, vh = 96, far = INT32_MAX; /* 拡大率 = 320 / 128 * 65536。端は 5e9 画素の先 */
    for (int k = 0; k < 24; ++k) {
        const int kind = k / 8; /* 縦の線、横の線、塗り */
        const bool round = (k & 1) != 0, aa = (k & 2) != 0, back = (k & 4) != 0;
        r.len = 0u;
        raw_view(&r, vw, vh);
        raw_fill(&r, (kind == 2) ? 0xFFFFFFFFu : 0u);
        raw_stroke(&r, (kind == 2) ? 0u : 0xFFFFFFFFu, 16, round ? IR_LINECAP_ROUND : IR_LINECAP_BUTT, round ? IR_LINEJOIN_ROUND : IR_LINEJOIN_MITER);
        const q16_16_t a = back ? far : -far, b = -a;
        if (kind == 0) {
            raw_xy(&r, IR_OP_MOVE_TO, vw / 2, a);
            raw_xy(&r, IR_OP_LINE_TO, vw / 2, b);
        } else if (kind == 1) {
            raw_xy(&r, IR_OP_MOVE_TO, a, vh / 2);
            raw_xy(&r, IR_OP_LINE_TO, b, vh / 2);
        } else {
            raw_xy(&r, IR_OP_MOVE_TO, a, a);
            raw_xy(&r, IR_OP_LINE_TO, b, a);
            raw_xy(&r, IR_OP_LINE_TO, b, b);
            raw_xy(&r, IR_OP_LINE_TO, a, b);
            raw_op(&r, IR_OP_CLOSE_PATH, NULL, 0u);
        }
        raw_op(&r, IR_OP_DRAW_PATH, NULL, 0u);
        svg_renderer_init(&g_rend, g_fb_320, 320, 240);
        svg_renderer_set_antialias(&g_rend, aa);
        assert(svg_renderer_render_ir(&g_rend, r.buf, r.len, 0x0000u));
        /* 丸い線は点からの距離で描くので、これほど遠い端では float の桁が足りず、描けない。安全に終わればよい */
        if (kind == 2 || !round) assert(g_fb_320[120 * 320 + 160] == 0xFFFFu);
        if (kind != 2) assert(g_fb_320[10 * 320 + 10] == 0u);
    }

    /* ゆがみの模様: 整数に入らない座標や数でない座標でも、0..1 の値を返す */
    static svg_fx_noise_t noise;
    svg_fx_noise_init(&noise, 3.0f, 0u, 1u);
    const float odd[] = { 1e10f, -1e10f, 2147483648.0f, -2147483904.0f, 3e38f, INFINITY, -INFINITY, NAN };
    for (size_t i = 0u; i < sizeof(odd) / sizeof(odd[0]); ++i) {
        for (int k = 0; k < 4; ++k) {
            float out[2] = { -1.0f, -1.0f };
            svg_fx_noise(&noise, (k & 1) ? odd[i] : 0.5f, (k & 1) ? 0.25f : odd[i], 6u, (k & 2) != 0, out);
            assert(out[0] >= 0.0f && out[0] <= 1.0f && out[1] >= 0.0f && out[1] <= 1.0f);
        }
    }
    printf("[PASS] Shapes whose ends do not fit an int32 still cross the screen; noise stays in 0..1.\n");
}

int main(void) {
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("=== ESP32 Dual-Node SVG Renderer: Laboratory Harness v2 ===\n");
    test_protocol_and_framing();
    test_double_buffering();
    test_svg_primitives_rules_alpha_stroke();
    test_resolution_independence_and_animation();
    test_malformed_ir_invariants();
    test_issues_2_3_4_regressions();
    test_issue_5_antialias_and_bands();
    test_pie_simd_kernels();
    test_fast_svg_scanner_edge_cases();
    test_issue_16_hsl_colors();
    test_issues_7_8_9_13_renderer_optimizations();
    test_issues_11_12_bg_skip_and_band_cache();
    test_issues_17_18_dasharray_and_use();
    test_issue_10_dirty_rect_changes();
    test_issue_14_text_ir_compression();
    test_issue_29_svg_animate();
    test_issue_20_stroke_cap_join();
    test_issue_19_clip_path();
    test_issue_21_linear_gradient();
    test_radial_gradient_and_color_features();
    test_svg_mask_arbitrary_shapes();
    test_issues_39_43_stroke_scale_and_anim_limits();
    test_issue_40_group_style_animation();
    test_issue_41_anim_timing();
    test_issue_42_motion_and_geom_animation();
    test_animated_mask_and_clip_path();
    test_issue_49_obbox_diagonal_linear_gradient();
    test_issue_50_use_symbol_viewbox();
    test_issue_51_svg_marker();
    test_issue_56_text_inline_size();
    test_issue_55_gradient_fastpath();
    test_path_shape_animation();
    test_dashoffset_pathlength_use_animation();
    test_standard_svg_coverage();
    test_stroke_text_gradient_and_dither();
    test_changes_by_rects();
    test_fast_paths_keep_the_picture();
    test_opacity_groups_and_filters();
    test_kept_shapes();
    test_link_nodes_and_pick();
    test_blend_cover();
    test_mask_brightness();
    test_round_strokes();
    test_path_cut_by_nested_picture();
    test_filter_between_viewboxes();
    test_coordinates_beyond_int32();
    printf("=== ALL ORACLE CHECKS PASSED (Zero-Heap Verified!) ===\n");
    return 0;
}
