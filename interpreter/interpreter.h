#ifndef ESP32_SVG_INTERPRETER_H
#define ESP32_SVG_INTERPRETER_H

#include "ir_spec.h"
#include "ir_framing.h"
#include "svg_anim.h"
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SVG_MAX_ID_ENTRIES  64u
#define SVG_MAX_LINKS       16u   /* <a href="#..."> を覚える数 */
#define SVG_MAX_ID_NAME_LEN 32u
#define SVG_MAX_GLYPH_CACHE 64u

typedef enum {
    SVG_OK = 0,
    SVG_ERR_INVALID_ARG,
    SVG_ERR_EMPTY_SCENE,
    SVG_ERR_IR_OVERFLOW
} svg_compile_error_t;

typedef struct {
    char     name[SVG_MAX_ID_NAME_LEN];
    uint16_t node_id;
} svg_id_binding_t;

/**
 * Issue #4: <text> / <tspan> を公理1（Rendererは文字列を知らない）を保ったまま
 * パス輪郭へ展開するためのプラグイン式グリフプロバイダ I/F。
 * ライブラリ本体はフォントを持たず、呼び出し側（例: StackChan の mu_ttf）が
 * 文字コード -> 輪郭（ベースライン y=0, SVG座標系）と送り幅を供給する。
 */
typedef struct {
    bool (*move_to)(void *sink_ctx, float x, float y);
    bool (*line_to)(void *sink_ctx, float x, float y);
    bool (*quad_to)(void *sink_ctx, float qx, float qy, float x, float y);
    bool (*cubic_to)(void *sink_ctx, float x1, float y1, float x2, float y2, float x, float y);
    bool (*close_path)(void *sink_ctx);
} svg_glyph_sink_t;

/**
 * codepoint (UTF-8 デコード済み Unicode 符号点) と font_size に対し、
 * - sink != NULL のとき: ベースライン (0, 0) 基準・Y下向きの輪郭を sink へ出力する。
 * - sink == NULL のとき: 輪郭を出力せず送り幅 (*out_advance) だけを返す（text-anchor 計測用）。
 * 未定義グリフなら false を返す。
 */
typedef bool (*svg_glyph_provider_fn)(
    uint32_t codepoint,
    float font_size,
    const svg_glyph_sink_t *sink,
    void *sink_ctx,
    float *out_advance,
    void *user_arg
);

/* <filter> を読むあいだの作業場所 */
#define SVG_FX_MAX_RESULTS 10u /* result="..." で名前を付けられる数 */
#define SVG_FX_MAX_ANIMS   4u  /* <animate> を持つ部品の数 */
#define SVG_FX_ANIM_ATTRS  6u

typedef struct {
    const char       *name;
    uint16_t          name_len;
    uint8_t           count;
    bool              noise;   /* feTurbulence の結果。layer[0] に設定だけが入る */
    ir_filter_layer_t layer[IR_MAX_FILTER_LAYERS];
} svg_filter_result_t;

typedef struct {
    float               param[IR_MAX_FILTER_PARAMS];
    uint8_t             param_count;
    uint8_t             result_count;
    uint8_t             anim_count;
    svg_filter_result_t result[SVG_FX_MAX_RESULTS];
    svg_filter_result_t last;
    struct {
        const char *body;
        uint8_t     key[SVG_FX_ANIM_ATTRS];
    } anim[SVG_FX_MAX_ANIMS];
    const uint8_t      *anim_key;  /* NULL でなければ、部品の <animate> を読んでいる */
    int16_t             anim_node;
} svg_filter_work_t;

typedef struct {
    uint8_t *out_buf;
    size_t   out_cap;
    size_t   out_len;
    uint16_t next_node_id;
    svg_compile_error_t last_error;

    /* 任意のグリフ輪郭プロバイダ (NULL なら <text> は描画しない) */
    svg_glyph_provider_fn glyph_provider;
    void                 *glyph_user_arg;

    /* SVG id="..." -> IR node_id バインディング表 (動的アニメーション用) */
    svg_id_binding_t id_table[SVG_MAX_ID_ENTRIES];
    size_t           id_count;

    /* <a href="#..."> (同じ文書の中を指すリンク) を、文書の順に node_id にした表。触った所の node_id (svg_renderer_pick) を、
     * 何番目のリンクかに直すのに使う。番号を振れなかったリンクは 0。<defs>・<use> の中のものは数えない */
    uint16_t link_node[SVG_MAX_LINKS];
    uint8_t  link_count;

    /* Issue #14: 既出グリフのバイナリ IR 位置キャッシュ (IR_OP_REPLAY_PATH 用) */
    struct {
        uint32_t codepoint;
        q16_16_t font_size_q16;
        q16_16_t a, b, c, d;
        q16_16_t origin_x;
        q16_16_t origin_y;
        float    advance;
        uint16_t start_off;
        uint16_t byte_len;
    } glyph_cache[SVG_MAX_GLYPH_CACHE];
    size_t glyph_cache_count;

    /* Issue #29: 任意の SVG アニメーションタイムライン抽出先 (NULL なら無効) */
    svg_anim_timeline_t *anim_timeline;

    /* Issue #20: 直近発行済みストローク端・角スタイル (SVG デフォルト時は 0 バイト出力) */
    uint8_t  last_stroke_cap;
    uint8_t  last_stroke_join;
    q16_16_t last_miter_limit;

    /* 形のアニメーションの対象を出力している間だけ true: 円弧を常に 4 本の三次ベジェにして、
     * 角度が違っても命令の並びがそろうようにする */
    bool     arc_fixed_segs;
    float    vb_x; /* viewBox の原点 (transform-origin の % と語の基準) */
    float    vb_y;
    size_t   stroke_grad_off; /* 直前の塗り設定で書いた IR_OP_SET_STROKE_*GRAD の位置 (0 = なし) */
    svg_filter_work_t fx;
    /* 開いているグループとフィルター。閉じるときに長さを書き、線の端の形を戻す */
    struct {
        uint32_t group_body;
        uint32_t filter_body;
        q16_16_t miter;
        uint8_t  cap, join;
        uint8_t  filter_len_back; /* 中身の始まりから長さの欄まで戻るバイト数 */
    } effects[IR_MAX_PATH_DEPTH];
    uint8_t  effect_count;
    uint16_t filter_count;
    float    text_box[4];     /* 今の文字のまとまりの範囲 (x, y, 幅, 高さ)。文字のグラデーションの基準 */
} svg_interpreter_ctx_t;

void svg_interpreter_init(svg_interpreter_ctx_t *ctx, uint8_t *out_buf, size_t out_cap);

/**
 * <text> / <tspan> 用のグリフ輪郭プロバイダを登録する。
 */
/**
 * Issue #29: <animate> / <animateTransform> / <set> の抽出先タイムラインを登録する。
 */
void svg_interpreter_set_anim_timeline(
    svg_interpreter_ctx_t *ctx,
    svg_anim_timeline_t *timeline
);

void svg_interpreter_set_glyph_provider(
    svg_interpreter_ctx_t *ctx,
    svg_glyph_provider_fn provider,
    void *user_arg
);

/**
 * 生SVG XMLをパースし、絶対座標のCubic Bezier / LineベースのバイナリIRへコンパイルする。
 * viewBox・%座標・<defs>/非描画コンテナ除外・url(#grad)解決・<text>/<tspan>・
 * ネスト<g transform>・基本図形・全pathコマンドに対応。
 */
bool svg_interpreter_compile_svg(svg_interpreter_ctx_t *ctx, const char *svg_xml, size_t svg_len);

/**
 * コンパイル済みSVG内の id="..." から対応する node_id を検索する。未登録時は 0 を返す。
 */
uint16_t svg_interpreter_find_node_id(const svg_interpreter_ctx_t *ctx, const char *id_name);

/**
 * プロトコル検証用の最小サンプルシーンをコンパイルする。
 */
bool svg_interpreter_compile_sample_scene(svg_interpreter_ctx_t *ctx, uint16_t target_node_id);

/**
 * シーン全体バイナリIRパケット (IR_PKT_SCENE_FULL + CRC32) を生成する。
 */
size_t svg_interpreter_build_scene_packet(
    uint8_t *out_buf,
    size_t out_cap,
    const uint8_t *ir_data,
    size_t ir_len
);

/**
 * 動的アニメーション用の微小パケット（ノードアフィン変換更新 + CRC32）を生成する。
 */
size_t svg_interpreter_build_node_xform_packet(
    uint8_t *out_buf,
    size_t out_cap,
    uint16_t node_id,
    const ir_matrix2d_t *xform
);

/**
 * 動的スタイル変更パケット（色・線幅のみ更新 + CRC32）を生成する。
 */
size_t svg_interpreter_build_node_style_packet(
    uint8_t *out_buf,
    size_t out_cap,
    uint16_t node_id,
    uint16_t style_mask,
    uint32_t fill_rgba,
    uint32_t stroke_rgba,
    q16_16_t stroke_width
);

/**
 * フレーム確定・バッファフリップ指示パケット (IR_PKT_FRAME_COMMIT + CRC32) を生成する。
 */
size_t svg_interpreter_build_frame_commit_packet(
    uint8_t *out_buf,
    size_t out_cap
);

#ifdef __cplusplus
}
#endif

#endif /* ESP32_SVG_INTERPRETER_H */
