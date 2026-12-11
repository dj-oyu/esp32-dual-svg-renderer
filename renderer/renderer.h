#ifndef ESP32_SVG_RENDERER_H
#define ESP32_SVG_RENDERER_H

#include "ir_spec.h"
#include "ir_framing.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SVG_RENDER_MAX_EDGES     2048u
#define SVG_RENDER_MAX_CROSSINGS 256u
#define SVG_RENDER_MAX_SEGMENTS  2048u

typedef struct {
    float  x0, y0;
    float  x1, y1;
    int8_t dir; /* +1: downward, -1: upward */
} svg_render_edge_t;

typedef struct {
    float  x;
    int8_t dir;
} svg_render_crossing_t;

typedef struct {
    float x0, y0;
    float x1, y1;
} svg_render_seg_t;

/**
 * 公理4: 描画ループ中に動的メモリ確保 (malloc/free) を一切行わない。
 * すべての作業領域・フレームバッファ・A/Bダブルバッファは呼び出し側が静的/PSRAM事前確保して渡す。
 */
typedef struct {
    uint16_t *framebuffer;   /* RGB565 出力バッファ (width * height) */
    uint16_t  width;
    uint16_t  height;

    /* A/B ダブルバッファ (IR_PKT_SCENE_FULL / IR_PKT_FRAME_COMMIT 用) */
    uint8_t  *ir_slots[2];
    size_t    ir_slot_cap;
    size_t    ir_slot_len[2];
    uint8_t   active_slot;
    bool      pending_swap;

    /* 動的アニメーション用ノード変換・スタイルテーブル (静的確保) */
    ir_matrix2d_t           node_xforms[IR_MAX_NODES];
    bool                    node_xform_override[IR_MAX_NODES];
    ir_node_style_payload_t node_styles[IR_MAX_NODES];
    bool                    node_style_override[IR_MAX_NODES];

    /* ゼロヒープ・省スタック用スクラッチ領域 (スタック消費 < 1KB を保証) */
    svg_render_edge_t     edges[SVG_RENDER_MAX_EDGES];
    svg_render_crossing_t crossings[SVG_RENDER_MAX_CROSSINGS];
    svg_render_seg_t      stroke_segs[SVG_RENDER_MAX_SEGMENTS];
} svg_renderer_ctx_t;

void svg_renderer_init(svg_renderer_ctx_t *ctx, uint16_t *fb, uint16_t width, uint16_t height);

/**
 * A/B ダブルバッファ用の IR 格納領域を登録する。
 */
void svg_renderer_attach_ir_buffers(
    svg_renderer_ctx_t *ctx,
    uint8_t *buf_a,
    uint8_t *buf_b,
    size_t buf_cap
);

/**
 * 動的パラメータ更新パケット (IR_PKT_SCENE_FULL, NODE_XFORM, NODE_STYLE, FRAME_COMMIT) を
 * CRC32検証のうえ適用する。
 */
bool svg_renderer_apply_packet(svg_renderer_ctx_t *ctx, const uint8_t *pkt_buf, size_t pkt_len);

/**
 * COBS エンコード済みフレームを受信デコードし、パケットとして適用する。
 */
bool svg_renderer_apply_cobs_frame(
    svg_renderer_ctx_t *ctx,
    const uint8_t *cobs_buf,
    size_t cobs_len,
    uint8_t *scratch_pkt_buf,
    size_t scratch_cap
);

/**
 * バイナリIRストリームを解釈し、RGB565フレームバッファへゼロヒープで描画する。
 */
bool svg_renderer_render_ir(svg_renderer_ctx_t *ctx, const uint8_t *ir_buf, size_t ir_len, uint16_t clear_color);

/**
 * A/B ダブルバッファの現在アクティブなスロットを描画する。
 */
bool svg_renderer_render_active(svg_renderer_ctx_t *ctx, uint16_t clear_color);

#ifdef __cplusplus
}
#endif

#endif /* ESP32_SVG_RENDERER_H */
