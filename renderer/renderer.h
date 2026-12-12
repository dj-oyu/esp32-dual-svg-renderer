#ifndef ESP32_SVG_RENDERER_H
#define ESP32_SVG_RENDERER_H

#include "ir_spec.h"
#include "ir_framing.h"
#include "renderer_pie.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SVG_RENDER_MAX_EDGES     2048u
#define SVG_RENDER_MAX_CROSSINGS SVG_RENDER_MAX_EDGES
#define SVG_RENDER_MAX_SEGMENTS   2048u
#define SVG_RENDER_MAX_WIDTH      1024u
#define SVG_RENDER_MAX_BAND_PATHS 2048u
#define SVG_RENDER_MAX_CLIP_EDGES 512u
#define SVG_RENDER_MAX_CLIP_DEPTH 4u
#define SVG_RENDER_MASK_STRIP_H   8u
#define SVG_RENDER_MAX_MASK_DEPTH 2u

typedef struct {
    float  x0, y0;
    float  x1, y1;
    float  dxdy; /* (x1 - x0) / (y1 - y0) precomputed in pb_add_segment */
    int8_t dir;  /* +1: downward, -1: upward */
} svg_render_edge_t;

typedef struct {
    float  x;
    int8_t dir;
    uint16_t idx;
} svg_render_crossing_t;

#define SVG_SEG_FLAG_SUBPATH_START (1u << 0)
#define SVG_SEG_FLAG_SUBPATH_CLOSE (1u << 1)

typedef struct {
    float   x0, y0;
    float   x1, y1;
    uint8_t flags;
} svg_render_seg_t;

typedef struct {
    uint32_t start_off;
    uint32_t end_off;
    int16_t  y_min;
    int16_t  y_max;
} svg_band_path_entry_t;

typedef struct {
    uint16_t x;
    uint16_t y;
    uint16_t w;
    uint16_t h;
} svg_rect_t;

typedef struct {
    int16_t x0, y0, x1, y1; /* half-open [x0, x1) x [y0, y1) */
    bool    valid;
} svg_node_bbox_t;

/* 動的アニメーション用ノード変換・スタイル上書き表（A/B スロットごとに1枚）。
 * node_id はコンパイルごとに 1 から振り直されるため、シーンをまたいで共有しない。 */
typedef struct {
    ir_matrix2d_t           xforms[IR_MAX_NODES];
    bool                    xform_override[IR_MAX_NODES];
    ir_node_style_payload_t styles[IR_MAX_NODES];
    bool                    style_override[IR_MAX_NODES];
} svg_render_node_table_t;

/* 任意のロックフック（FreeRTOS mutex 等）。NULL なら単一タスク前提でロックしない。 */
typedef void (*svg_renderer_lock_fn)(void *arg);

/* Synchronous opaque fill. rect is relative to fb (band origin), rgba is
 * native RGBA8888. Finish DMA and cache maintenance before returning true.
 * Return false for CPU fallback. Byte-swapped targets bypass this hook. */
typedef bool (*svg_fill_rect_fn)(uint16_t *fb, uint16_t stride_px, svg_rect_t rect,
                                 uint32_t rgba, void *arg);

typedef struct {
    uint16_t node_id;
    ir_matrix2d_t xform;
} svg_render_stack_entry_t;

/* Issue #21 + 放射グラデーション: linear/radialGradient 用状態・LUT・スパン描画 (単色パス 0 オーバーヘッド) */
typedef struct {
    bool     active;
    bool     is_radial;
    uint8_t  spread;
    q16_16_t x0, y0, x1, y1;         /* linear: (x0,y0)-(x1,y1), radial: (cx,cy)-(fx,fy) */
    q16_16_t ax, ay, bx, by;         /* radial: 単位円基底ベクトル 2 本 */
    uint8_t  stop_count;
    float    stop_off[IR_MAX_GRAD_STOPS];
    uint32_t stop_rgba[IR_MAX_GRAD_STOPS];
} svg_fill_grad_t;

typedef struct {
    bool            is_radial;
    uint8_t         spread;
    bool            degenerate;
    bool            all_opaque;
    bool            is_vertical;
    bool            is_concentric;
    float           x0, y0;
    float           dx_norm, dy_norm;
    /* radial: スクリーン座標 -> 単位円空間 (u, v) 変換行列 + 焦点 (fu, fv) */
    float           im00, im01, im10, im11;
    float           fu, fv;
    float           neg_c;
    float           inv_neg_c;
    const uint32_t *lut;
    const uint16_t *lut565;
    bool dither;
} svg_screen_grad_t;

typedef struct {
    svg_fill_grad_t gradients[SVG_RENDER_MAX_MASK_DEPTH + 1];
    svg_screen_grad_t screen_grad;
    uint16_t width, height;
    bool antialias, swap_rgb565_bytes, dither;
    svg_fill_rect_fn fill_rect;
    void *fill_arg;
    uint32_t fill_min_pixels;
    size_t dropped_edges, dropped_segments;
    svg_render_stack_entry_t nodes[SVG_RENDER_MAX_MASK_DEPTH + 1][IR_MAX_PATH_DEPTH];
    uint8_t *geometry;
    size_t geometry_cap, geometry_used, geometry_count, geometry_hits;
    bool reuse_geometry;
    /* ゼロヒープ・省スタック用スクラッチ領域 (スタック消費 < 1KB を保証) */
    svg_render_edge_t     edges[SVG_RENDER_MAX_EDGES];
    uint16_t              active_edges[SVG_RENDER_MAX_EDGES];
    svg_render_crossing_t crossings[SVG_RENDER_MAX_CROSSINGS];
    svg_render_seg_t      stroke_segs[SVG_RENDER_MAX_SEGMENTS];
    union {
        float   area[SVG_RENDER_MAX_WIDTH + 2u];
        uint8_t cov[SVG_RENDER_MAX_WIDTH];
    } SVG_PIE_ALIGN16 aa_row;
    uint8_t SVG_PIE_ALIGN16 aa_alpha[SVG_RENDER_MAX_WIDTH];

    /* Issue #12: バンド描画用パス Y 範囲キャッシュ (band_y == 0 で構築、後続帯でスキップ) */
    uint32_t                       scene_gen;
    bool                           band_cache_valid;
    const uint8_t                 *band_cache_ir;
    size_t                         band_cache_len;
    const svg_render_node_table_t *band_cache_nt;
    uint32_t                       band_cache_gen;
    size_t                         band_cache_count;
    svg_band_path_entry_t          band_paths[SVG_RENDER_MAX_BAND_PATHS];

    /* Issue #19: clip-path 用のゼロヒープ・クリップスタック (未使用時 0 オーバーヘッド) */
    svg_render_edge_t clip_edges[SVG_RENDER_MAX_CLIP_EDGES];
    uint8_t           clip_row[SVG_RENDER_MAX_WIDTH];
    int32_t           clip_row_y;
    struct {
        uint16_t edge_start;
        uint16_t edge_count;
        uint8_t  fill_rule;
        bool     is_rect;
        uint16_t prev_x0, prev_x1, prev_y0, prev_y1;
        bool     prev_has_path_clip;
    } clip_stack[SVG_RENDER_MAX_CLIP_DEPTH];
    uint8_t           clip_depth;
    uint16_t          clip_edge_used;

    /* Issue #21/#55: 256-entry RGBA8888 & pre-packed RGB565 LUT (未使用時 0 オーバーヘッド) */
    uint32_t          grad_lut[256];
    uint16_t          grad_lut565[256];

    /* 任意図形マスク (<mask>) 用ゼロヒープ・ストリップバッファ (未使用時 0 オーバーヘッド) */
    uint16_t          mask_scratch_fb[SVG_RENDER_MASK_STRIP_H * SVG_RENDER_MAX_WIDTH];
    uint8_t           mask_stack[SVG_RENDER_MAX_MASK_DEPTH][SVG_RENDER_MASK_STRIP_H * SVG_RENDER_MAX_WIDTH];
    uint8_t           mask_depth;
} svg_render_scratch_t;

/**
 * 公理4: 描画ループ中に動的メモリ確保 (malloc/free) を一切行わない。
 * すべての作業領域・フレームバッファ・A/Bダブルバッファは呼び出し側が静的/PSRAM事前確保して渡す。
 */
typedef struct {
    uint16_t *framebuffer;   /* RGB565 出力バッファ (width * height; バンド描画時は NULL 可) */
    uint16_t  width;
    uint16_t  height;
    bool      swap_rgb565_bytes; /* true: SPI LCD 向け Big-Endian RGB565 出力 */
    bool      antialias;         /* true: 解析的面積被覆 AA (Fill) + 距離フェザリング AA (Stroke) */

    /* A/B ダブルバッファ (IR_PKT_SCENE_FULL / IR_PKT_FRAME_COMMIT 用) */
    uint8_t  *ir_slots[2];
    size_t    ir_slot_cap;
    size_t    ir_slot_len[2];
    uint8_t   active_slot;
    bool      pending_swap;      /* 裏スロットに未表示の新シーンがある */
    bool      commit_requested;  /* FRAME_COMMIT 受信済み。次の render_active 冒頭で切替 */

    /* スロットごとのノード上書き表 (静的確保) */
    svg_render_node_table_t node_tables[2];

    /* 受信タスクと描画タスクを分ける場合のロック (spec/renderer_protocol.qnt で検証) */
    svg_renderer_lock_fn lock;
    svg_renderer_lock_fn unlock;
    void                *lock_arg;

    svg_render_scratch_t scratch;
    uint32_t scene_gen;
    bool parallel_frame;
    uint32_t frame_gen;
    uint8_t frame_slot;
    svg_render_node_table_t frame_nodes;

    /* Issue #10: 差分ダーティ矩形描画 (svg_renderer_render_changes) 用状態 */
    uint32_t        slot_scene_id[2];
    uint32_t        next_scene_id;
    bool            node_dirty[2][IR_MAX_NODES];
    bool            has_last_frame;
    uint8_t         last_frame_slot;
    uint32_t        last_frame_scene_id;
    uint16_t        last_clear_color;
    bool            last_antialias;
    bool            last_byte_swap;
    svg_node_bbox_t last_node_bbox[IR_MAX_NODES];
    svg_node_bbox_t cur_node_bbox[IR_MAX_NODES];

} svg_renderer_ctx_t;

void svg_renderer_init(svg_renderer_ctx_t *ctx, uint16_t *fb, uint16_t width, uint16_t height);

/* Optional storage, owned by the caller, for flattened geometry across
 * successive bands. Start at y=0 with immutable IR. NULL disables caching. */
void svg_renderer_set_geometry_cache(svg_renderer_ctx_t *ctx, void *storage, size_t bytes);
void svg_renderer_set_fill_rect(svg_renderer_ctx_t *ctx, svg_fill_rect_fn fn,
                                uint32_t min_pixels, void *arg);
/* Opt-in screen-space Bayer dithering of opaque gradient pixels. */
void svg_renderer_set_gradient_dither(svg_renderer_ctx_t *ctx, bool enabled);

/* One coordinator calls begin, dispatches disjoint bands, joins all workers,
 * then calls end. Use distinct static scratch per worker (one may use
 * &ctx->scratch). Freeze configuration until end. Packets may arrive under
 * the registered lock. No other render API may run during this interval. */
bool svg_renderer_begin_frame(svg_renderer_ctx_t *ctx);
bool svg_renderer_render_active_band_with(const svg_renderer_ctx_t *ctx,
    svg_render_scratch_t *scratch, uint16_t *fb, uint16_t y, uint16_t h,
    uint16_t stride_px, uint16_t clear_color);
void svg_renderer_end_frame(svg_renderer_ctx_t *ctx);

void svg_renderer_invalidate_frame(svg_renderer_ctx_t *ctx);
/* cap >= 1. On success [0, *count) contains disjoint updated regions. */
bool svg_renderer_render_changes_multi(svg_renderer_ctx_t *ctx, uint16_t clear_color,
    svg_rect_t *rects, size_t cap, size_t *count);

/**
 * SPI LCD 等の Big-Endian RGB565 パネル向けにバイトスワップ出力を切り替える。
 * clear_color 自体は常にネイティブ RGB565（例: 赤 0xF800）で渡す。
 */
void svg_renderer_set_byte_swap(svg_renderer_ctx_t *ctx, bool swap_bytes);

/**
 * Issue #5: アンチエイリアスの有効/無効を切り替える（初期値 false）。
 * ON 時は 1 スキャンライン分の静的スクラッチ (aa_row, ゼロヒープ) を用い、
 * 塗りは解析的面積被覆 (font-rs / mu_ttf 方式)、線は 1px 距離フェザリングで描画する。
 */
void svg_renderer_set_antialias(svg_renderer_ctx_t *ctx, bool enable);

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
 * 受信 (apply_packet) と描画 (render_active) を別タスクで呼ぶ場合に、ロック関数を登録する。
 * apply_packet はパケット適用全体を、render_active はフレーム境界のスワップと上書き表のコピーだけを
 * ロック下で行い、描画本体はロックなしで表スロットを読む（裏スロットにしか書き込みは来ない）。
 * 同一タスクから呼ぶだけなら登録不要。
 */
void svg_renderer_set_lock(svg_renderer_ctx_t *ctx, svg_renderer_lock_fn lock, svg_renderer_lock_fn unlock, void *arg);

/**
 * 動的パラメータ更新パケット (IR_PKT_SCENE_FULL, NODE_XFORM, NODE_STYLE, FRAME_COMMIT) を
 * CRC32検証のうえ適用する。
 *  - SCENE_FULL : 裏スロットへ書き込み、そのスロットの上書き表を初期化。未適用の COMMIT は取り消す（最新優先）。
 *  - NODE_XFORM / NODE_STYLE : 最新シーン（未表示の新シーンがあれば裏、なければ表）の上書き表へ反映。
 *  - FRAME_COMMIT : 切替を予約するだけ。実際の A/B 切替は次の svg_renderer_render_active() 冒頭。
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
 * ノード上書きは表スロットの上書き表を用いる。
 */
bool svg_renderer_render_ir(svg_renderer_ctx_t *ctx, const uint8_t *ir_buf, size_t ir_len, uint16_t clear_color);

/**
 * 帯（バンド）描画版: 画面の水平領域 [band_y, band_y + band_h) のみを band_fb へ描画する。
 * CoreS3 の 320x10 帯バッファ転送やストライド付きフレームバッファに直接対応し、
 * フルフレーム描画とビット単位で同一のピクセルを出力する。
 */
bool svg_renderer_render_ir_band(
    svg_renderer_ctx_t *ctx,
    const uint8_t *ir_buf,
    size_t ir_len,
    uint16_t *band_fb,
    uint16_t band_y,
    uint16_t band_h,
    uint16_t stride_px,
    uint16_t clear_color
);

/**
 * 予約済みの FRAME_COMMIT があれば表裏を切り替えてから、表スロットを描画する。
 */
bool svg_renderer_render_active(svg_renderer_ctx_t *ctx, uint16_t clear_color);

/**
 * Issue #10: 前回描画後に変化したノードの前後バウンディングボックスのみを再描画し、
 * 変更領域を *changed に返す。シーン切替直後は全画面、変化がなければ w = h = 0。
 * フレームバッファには前回の描画結果が残っている前提で、毎回 render_active した結果とビット完全一致する。
 */
bool svg_renderer_render_changes(
    svg_renderer_ctx_t *ctx,
    uint16_t clear_color,
    svg_rect_t *changed
);

/**
 * アクティブスロットの帯（バンド）描画版。
 * フレーム途中でのティアリングを防ぐため、A/B 切替は band_y == 0（フレーム先頭）でのみ実行する。
 */
bool svg_renderer_render_active_band(
    svg_renderer_ctx_t *ctx,
    uint16_t *band_fb,
    uint16_t band_y,
    uint16_t band_h,
    uint16_t stride_px,
    uint16_t clear_color
);

#ifdef __cplusplus
}
#endif

#endif /* ESP32_SVG_RENDERER_H */
