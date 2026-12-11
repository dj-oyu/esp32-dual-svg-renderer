#ifndef ESP32_SVG_INTERPRETER_H
#define ESP32_SVG_INTERPRETER_H

#include "ir_spec.h"
#include "ir_framing.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SVG_MAX_ID_ENTRIES  64u
#define SVG_MAX_ID_NAME_LEN 32u

typedef struct {
    char     name[SVG_MAX_ID_NAME_LEN];
    uint16_t node_id;
} svg_id_binding_t;

typedef struct {
    uint8_t *out_buf;
    size_t   out_cap;
    size_t   out_len;
    uint16_t next_node_id;

    /* SVG id="..." -> IR node_id バインディング表 (動的アニメーション用) */
    svg_id_binding_t id_table[SVG_MAX_ID_ENTRIES];
    size_t           id_count;
} svg_interpreter_ctx_t;

void svg_interpreter_init(svg_interpreter_ctx_t *ctx, uint8_t *out_buf, size_t out_cap);

/**
 * 生SVG XMLをパースし、絶対座標のCubic Bezier / LineベースのバイナリIRへコンパイルする。
 * viewBox、ネストされた<g transform>、基本図形、全pathコマンド(A/Q/T/S/C/L/H/V/M/Z)に対応。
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
