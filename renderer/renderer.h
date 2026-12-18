#ifndef ESP32_SVG_RENDERER_H
#define ESP32_SVG_RENDERER_H

#include "ir_spec.h"
#include "ir_framing.h"
#include "renderer_pie.h"
#include "renderer_fx.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SVG_RENDER_MAX_EDGES     2048u
#define SVG_RENDER_MAX_CROSSINGS 256u
#define SVG_RENDER_MAX_SEGMENTS   2048u
#define SVG_RENDER_MAX_WIDTH      1024u
#define SVG_RENDER_MAX_BAND_PATHS 2048u
#define SVG_RENDER_MAX_CLIP_EDGES 512u
#define SVG_RENDER_MAX_CLIP_DEPTH 4u
#define SVG_RENDER_MASK_STRIP_H   8u
#define SVG_RENDER_MAX_MASK_DEPTH 2u
/* 描いている途中の画素を控えておく場所 (<mask> の濃さ、まとめて掛ける不透明度の下地、縮めた絵)。
 * 足りなければ、SVG_RENDER_MASK_STRIP_H 行ずつに分けて描く。ESP32-P4 では PSRAM に置く前提で、分けずに済む広さにする */
#ifndef SVG_RENDER_POOL_BYTES
#if defined(CONFIG_IDF_TARGET_ESP32P4)
#define SVG_RENDER_POOL_BYTES     196608u
#else
#define SVG_RENDER_POOL_BYTES     (4u * SVG_RENDER_MASK_STRIP_H * SVG_RENDER_MAX_WIDTH)
#endif
#endif
#define SVG_RENDER_MAX_IMAGE 1024u /* 縮めた絵の幅と高さの上限 */
#ifndef SVG_RENDER_NOISE_TABLES
#define SVG_RENDER_NOISE_TABLES 4u /* ゆがみの乱数表を残しておく数。1 つ約 2.3 KB。1 つのシーンの seed の種類がこれを超えると遅くなる */
#endif
#define SVG_RENDER_STILL_STEP 16u /* 動かない絵を取っておく単位 (横の画素数) */
#ifndef SVG_RENDER_STILL_LAYERS
#define SVG_RENDER_STILL_LAYERS 2 /* 動かない絵に、平均でこれだけ塗りが重なっていれば、描かずに写す */
#endif
#ifndef SVG_RENDER_MAX_FILTERS
#define SVG_RENDER_MAX_FILTERS 24u /* 1 つのシーンで使える filter の数。超えた分はぼかさずに描く */
#endif
#ifndef SVG_RENDER_MAX_PATH_NODES
#define SVG_RENDER_MAX_PATH_NODES 32u /* Interpreter 側の SVG_ANIM_MAX_NODES 以上にする */
#endif

typedef struct {
    float  x0, y0;
    float  x1, y1;
    float  dxdy; /* (x1 - x0) / (y1 - y0) precomputed in pb_add_segment */
    int8_t dir;  /* +1: downward, -1: upward */
} svg_render_edge_t;

typedef struct {
    float    x;
    uint16_t edge; /* edges の番号 */
    int8_t   dir;
} svg_render_crossing_t;

/* 線を距離で塗るときに、線分ごとに 1 度だけ求めておく値 */
typedef struct {
    float   inv_len_sq;
    float   slope, hx;   /* 斜めの帯の中心の傾きと、横の半幅 (diag のとき) */
    int16_t x0, x1;      /* 線分を囲む列。描く範囲に収めてある */
    int16_t y0, y1;      /* 掛かる行。y0 > y1 なら描かない */
    uint8_t diag;
    uint8_t kind;        /* 行の上で、端より先 (丸い端) と線分の横がどう並ぶか */
    uint8_t no_end_cap;  /* 終点が次の線分の始点。そこの丸い端は次の線分が塗る */
    float nx, ny;        /* 線に直角で長さ 1 の向き。線からの距離は nx * (px - x0) + ny * (py - y0) */
    float t_slope, t_span; /* 行の上で始点の真横に来る px は x0 - (py - y0) * t_slope、終点の真横はそこから t_span 先 */
    int32_t nx_fx;       /* nx の固定小数点 */
} svg_render_stroke_pre_t;

/* 控えておく線分の数。edges の場所に収まるだけにして、作業場所を増やさない。これを超えた線分は、行ごとに求め直す */
#ifndef SVG_RENDER_STROKE_PRE
#define SVG_RENDER_STROKE_PRE (SVG_RENDER_MAX_EDGES * sizeof(svg_render_edge_t) / sizeof(svg_render_stroke_pre_t))
#endif

#define SVG_SEG_FLAG_SUBPATH_START (1u << 0)
#define SVG_SEG_FLAG_SUBPATH_CLOSE (1u << 1)

typedef struct {
    float   x0, y0;
    float   x1, y1;
    uint8_t flags;
} svg_render_seg_t;

typedef struct svg_path_box {
    uint32_t start_off;      /* 最初の形の命令 */
    uint32_t end_off : 24;   /* DRAW_PATH の次 */
    uint32_t flags : 8;      /* SVG_PATH_BOX_* */
    int16_t  x0, y0, x1, y1; /* 線幅と余白を含む画面の範囲 (半開)。空なら何も描かない */
} svg_path_box_t;

#define SVG_PATH_BOX_APART 0x01u /* グループの中身どうしが重ならない: 1 つずつ不透明度を掛けても同じ */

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
    /* パス形状の上書きは使うノードが少ないので、ノード番号で引く表ではなく詰めて持つ */
    ir_node_path_payload_t  paths[SVG_RENDER_MAX_PATH_NODES];
    uint16_t                path_count;
} svg_render_node_table_t;

/* ぼかした絵。1 画素が画面の 2^shift 画素にあたる */
typedef struct {
    uint32_t key;            /* 0 = 使えない */
    uint32_t off, cap;       /* ぼかし用メモリーの中の場所 */
    int32_t  x0, y0;         /* 左上の画面の座標 */
    uint16_t w, h;
    uint16_t stride;         /* バイト */
    uint8_t  shift;
    uint8_t  from;           /* 絵のある重ねの番号。同じぼかしなら共有する */
    bool     tint;           /* 濃さだけ (1 バイト)。false なら svg_mix_t の並びで 8 バイト */
} svg_filter_image_t;

typedef struct {
    uint32_t        start_off;                 /* IR_OP_FILTER の位置 */
    ir_matrix2d_t   xform;                     /* その時点のノードの行列 */
    uint16_t        nodes[IR_MAX_PATH_DEPTH];  /* 外側のノード */
    uint8_t         node_count;
    uint32_t        opacity_taken;             /* bit i: nodes[i] の不透明度は、まとめて掛けてある */
    svg_node_bbox_t body;                      /* 中身の範囲 */
    svg_node_bbox_t region;                    /* この外には描かない */
    uint16_t        outside;                   /* 画面の外のこの画素数までは、外側のぼかしが使う */
    bool            one_color;
    uint32_t        color;
    uint32_t        key;                       /* 中身が変わったかを見る */
    bool            cut, last_cut;             /* フィルターの範囲が絵を切っている。変わったら、動いていない中身も現れたり消えたりする */
    uint32_t        look, last_look;           /* 絵の作り方。変わったら、フィルター全体を描き直す */
    svg_filter_image_t image[IR_MAX_FILTER_LAYERS];
} svg_filter_t;

/* 範囲を計算しているあいだの、開いているグループとフィルター */
#define SVG_RENDER_MAX_SCOPES 24u
typedef struct {
    bool            is_filter;
    bool            is_mask;     /* <mask> の中身。画面には直接出ない */
    bool            apart;       /* グループ: 中身どうしが重ならないと言える */
    uint16_t        box_index;   /* path_boxes の番号。0xFFFF = 記録できなかった */
    uint16_t        index;       /* filters の番号、またはグループの通し番号 */
    svg_node_bbox_t box;         /* 中身の範囲 */
    float           margin[4];   /* 左上右下へ、中身からはみ出す画素数 */
    float           geom[4];     /* 線の太さを含まない範囲 x0, y0, x1, y1 */
    uint8_t         nodes[IR_MAX_NODES / 8u]; /* 中に描くものに関わるノード */
    uint32_t        end;         /* マスクの中身の終わり */
    /* 外側の描画状態 */
    uint32_t        fill_rgba, stroke_rgba;
    float           stroke_width, miter_limit;
    uint8_t         stroke_join;
    bool            fill_explicit, stroke_explicit, fill_grad, stroke_grad;
} svg_box_scope_t;

/* 任意のロックフック（FreeRTOS mutex 等）。NULL なら単一タスク前提でロックしない。 */
typedef void (*svg_renderer_lock_fn)(void *arg);

/* 辺を始まりの行で分ける表の行数。図形がこれより高ければ、この行数ずつ処理する */
#define SVG_RENDER_EDGE_ROWS 256u

/* 取っておく形 (svg_renderer_set_shape_memory) */
#ifndef SVG_RENDER_SHAPES
#define SVG_RENDER_SHAPES 512u          /* 形の数の上限。1 つ約 200 バイトの表になる */
#endif
#ifndef SVG_RENDER_SHAPE_OPS
#define SVG_RENDER_SHAPE_OPS 96u        /* ゆがみのない形は、命令がこれより短ければ取っておかない (バイト) */
#endif
#ifndef SVG_RENDER_SHAPES_PER_FRAME
#define SVG_RENDER_SHAPES_PER_FRAME 6u  /* 1 コマで新しく作る形の数 */
#endif
#ifndef SVG_RENDER_SHAPE_IDLE
#define SVG_RENDER_SHAPE_IDLE 64u       /* 変化のあったコマがこれだけ続くあいだ使わなければ、場所が足りないときに捨てる */
#endif
#define SVG_RENDER_SHAPE_MIN_BYTES (SVG_RENDER_SHAPES * 256u + 32768u)

/* グラデーションの色の表。作るのに 1 万命令ほどかかるので、同じ色・不透明度なら次の図形や次の帯でも使う */
#ifndef SVG_RENDER_GRAD_LUTS
#if defined(CONFIG_IDF_TARGET_ESP32P4)
#define SVG_RENDER_GRAD_LUTS 16u
#else
#define SVG_RENDER_GRAD_LUTS 2u
#endif
#endif

typedef struct {
    uint32_t used;        /* 0 = 空。大きいほど最近使った */
    uint8_t  stop_count;
    uint8_t  opacity;
    bool     swap;
    bool     dither;
    bool     all_opaque;
    bool     linear_rgb;  /* 光の強さで混ぜる */
    uint8_t  wide, reach; /* 8 画素を直線で結んでよい、番号の差 */
    uint8_t  stop_at[IR_MAX_GRAD_STOPS];
    float    stop_off[IR_MAX_GRAD_STOPS];
    uint32_t stop_rgba[IR_MAX_GRAD_STOPS];
    uint32_t rgba[256];
    union {
        uint16_t c565[256];   /* ディザなし */
        svg_mix_t mix[256];   /* ディザあり */
    } out;
} svg_render_grad_lut_t;

/* 開いている IR_OP_PUSH_GROUP */
typedef struct {
    uint16_t *back;      /* NULL なら、中身に 1 つずつ掛ける */
    uint32_t  pool_mark;
    uint16_t  x0, x1, y0, y1;
    uint16_t  stride;
    uint8_t   opacity;
    uint8_t   outer;     /* 外側の、1 つずつ掛ける不透明度 */
    uint8_t   skip;      /* x0 は 8 の倍数。そこから範囲の左端までの画素数 */
    /* 下地の控えが pool に入りきらないときは、行を分けて中身を何度か描く */
    uint16_t  next_y, rows, end_y;      /* 次に描く行、1 度に描く行数、終わりの行 */
    uint16_t  clip_y0, clip_y1;         /* 外側の範囲 */
    uint32_t  body;                     /* 中身の始まり */
    const struct svg_path_box *box;     /* そこでの次の範囲 */
} svg_render_group_t;

/**
 * 描画の作業場所。2 つのコアで同時に描くときは、コアごとに 1 つ用意して svg_renderer_render_rect に渡す。
 * 使い始める前に 1 度だけ 0 で埋める。内蔵 RAM に置くと速い。
 */
typedef struct {
    uint16_t width;
    uint16_t height;
    bool     swap_rgb565_bytes;
    bool     antialias;
    bool     dither;
    const svg_path_box_t *path_boxes; /* NULL なら読み飛ばさない */
    size_t                path_box_count;

    /* ゼロヒープ・省スタック用スクラッチ領域 (スタック消費 < 1KB を保証) */
    union {
        svg_render_edge_t       edges[SVG_RENDER_MAX_EDGES];
        /* 線を距離で塗るあいだだけ使う。そのときには、辺は使い終わっている */
        svg_render_stroke_pre_t stroke_pre[SVG_RENDER_STROKE_PRE];
    };
    uint16_t              active_edges[SVG_RENDER_MAX_EDGES];
    uint16_t              edge_next[SVG_RENDER_MAX_EDGES];      /* 同じ行から始まる辺のつながり */
    uint16_t              edge_row[SVG_RENDER_EDGE_ROWS];       /* その行から始まる最初の辺 */
    svg_render_crossing_t crossings[SVG_RENDER_MAX_CROSSINGS];
    svg_render_seg_t      stroke_segs[SVG_RENDER_MAX_SEGMENTS];
    union {
        int32_t area[SVG_RENDER_MAX_WIDTH + 2u]; /* 1.0 = 65536 */
        uint8_t cov[SVG_RENDER_MAX_WIDTH];
    } SVG_PIE_ALIGN16 aa_row;
    uint32_t aa_touched[(SVG_RENDER_MAX_WIDTH + 2u + 31u) / 32u]; /* area の 0 でないかもしれない列 */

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
    /* 半透明の単色: 下地の値ごとに混ぜた結果 (solid_key と同じ色のときだけ使える) */
    uint32_t              solid_key;
#if defined(SVG_PIE_P4)
    /* SIMD は 16 バイト境界から読む。malloc の場所はそろっていないので、使う側で中の境界を選ぶ */
    uint8_t               solid_mix_room[sizeof(svg_mix_flat_t) + 15u];
#else
    uint16_t              solid_r[32], solid_g[64], solid_b[32];
#endif
    svg_render_grad_lut_t grad_luts[SVG_RENDER_GRAD_LUTS];
    uint32_t              grad_lut_clock;

    uint8_t SVG_PIE_ALIGN16 pool[SVG_RENDER_POOL_BYTES + 16u];
    uint32_t          pool_used;
    svg_render_group_t groups[IR_MAX_PATH_DEPTH];
    uint32_t          group_used;
    bool              may_split;   /* pool が足りなければ、行数を減らしてやり直せる */
    bool              want_split;

    const svg_filter_t *filters;
    size_t              filter_count;
    const uint8_t      *filter_memory;
    float               filter_vp[3]; /* filters を用意したときの画面への拡大と位置 */
    const svg_fx_noise_t *noises; /* 用意してある乱数表。NULL なら下の 1 つを使う */

    uint16_t           *still;       /* 取っておいた、動かない部分の絵。NULL なら使わない */
    uint8_t            *still_ok;    /* 行と横 SVG_RENDER_STILL_STEP 画素ごとに、絵があるか */
    uint32_t            still_end;   /* IR のこの位置より前が、動かない部分 */
    uint32_t            still_plain; /* 先頭の、画面全体を 1 色で塗る四角の終わり */
    struct svg_render_shapes *shapes; /* 取っておいた形。NULL なら使わない */
    uint32_t            draw_from, draw_to; /* IR のこの範囲だけを描く */
    bool                draw_over;   /* 消さずに、今ある絵の上に描く */
    svg_fx_noise_t      noise;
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
    bool      dither;            /* グラデーションを RGB565 に詰めるときにディザを掛ける */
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

    /* パスごとの画面の範囲。かからないパスを読み飛ばす (帯描画と差分描画で使う) */
    uint32_t                       scene_gen;
    bool                           path_box_valid;
    const uint8_t                 *path_box_ir;
    size_t                         path_box_len;
    const svg_render_node_table_t *path_box_nt;
    uint32_t                       path_box_gen;
    size_t                         path_box_count;
    svg_path_box_t                 path_boxes[SVG_RENDER_MAX_BAND_PATHS];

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
    /* begin_changes が取る上書き表の写し。描いている間に届いたパケットは、次のフレームに出る */
    svg_render_node_table_t frame_nodes;
    uint8_t         frame_slot;
    uint16_t        frame_clear_color;

    /* ぼかした絵は、描き始める前に作っておく (どのコア・どの帯からも同じものを読む) */
    uint8_t              *filter_memory;
    size_t                filter_bytes;
    svg_render_scratch_t *filter_scratch;
    svg_filter_t          filters[SVG_RENDER_MAX_FILTERS];
    size_t                filter_count;
    float                 filter_vp[3];
    uint32_t              filter_frames;     /* 前と同じ中身だと言えないシーンの通し番号 */
    bool                  filter_tables;
    svg_box_scope_t       scopes[SVG_RENDER_MAX_SCOPES];
    bool                  filter_rough;      /* 置き場所が足りず、予定より粗い絵がある (にじむ範囲が広がる) */
    bool                  last_filter_rough;
    uint64_t              groups_apart;      /* bit i: i 番目のグループは 1 つずつ掛けている */
    uint64_t              last_groups_apart;
    svg_fx_noise_t        noises[SVG_RENDER_NOISE_TABLES]; /* 描き始める前に作り、描いている間は変えない */
    uint32_t              noise_used[SVG_RENDER_NOISE_TABLES], noise_clock;

    /* 先頭から続く動かない部分の絵を取っておき、前で何かが動いたときに写す */
    uint16_t             *still;             /* width x height。続けて、あるかどうかの表 */
    uint32_t              still_end, still_plain;
    uint32_t              still_clock;       /* 変化のあったフレームの数 */
    uint32_t              node_from[IR_MAX_NODES];  /* そのノードが効き始める IR の位置 */
    uint32_t              node_moved[IR_MAX_NODES]; /* 最後に変わったときの still_clock */

    struct svg_render_shapes *shapes;        /* 取っておいた形 */

    uint16_t              filter_linear[256];
    uint16_t              filter_srgb[257];

    svg_render_scratch_t scratch;

} svg_renderer_ctx_t;

void svg_renderer_init(svg_renderer_ctx_t *ctx, uint16_t *fb, uint16_t width, uint16_t height);

/**
 * SPI LCD 等の Big-Endian RGB565 パネル向けにバイトスワップ出力を切り替える。
 * clear_color 自体は常にネイティブ RGB565（例: 赤 0xF800）で渡す。
 */
void svg_renderer_set_byte_swap(svg_renderer_ctx_t *ctx, bool swap_bytes);

/**
 * グラデーションの縞を目立たなくするディザ (8x8 の配列ディザ) の ON/OFF。既定は OFF。
 * 模様は画面の座標で決まるので、帯描画・部分描画でもつながる。単色の塗りには掛からない。
 */
void svg_renderer_set_dither(svg_renderer_ctx_t *ctx, bool enable);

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
 * ぼかした絵を置くメモリーを渡す (PSRAM でよい)。渡さなければ、ぼかしのある重ねは省く。
 * 必要な大きさは、ぼかす範囲の画素数 / (縮める倍率の 2 乗) x 1 バイト (影や 1 色の光) または 8 バイト (多色)。
 * 足りなければ、さらに縮めて収める。縮める倍率は、標準偏差が画面の 3.2 画素を超えるごとに 2 倍になる。
 * scratch は、その絵を描くときの作業場所。NULL なら ctx の中のものを使う。描画と同時には使わない。
 */
void svg_renderer_set_filter_memory(svg_renderer_ctx_t *ctx, void *memory, size_t bytes, svg_render_scratch_t *scratch);

/**
 * 動かない背景の絵を置くメモリーを渡す (PSRAM でよい)。大きさは svg_renderer_still_bytes() 以上。
 * svg_renderer_begin_changes / render_rect で、しばらく変わっていない先頭部分を描き直さずに写すようになる。
 * 絵は、渡さないときと 1 画素も変わらない。変わった範囲の四角は、左右が 16 の倍数に広がる。
 * NULL を渡すか、大きさが足りなければ、使わない (false を返す)。描いている間は呼ばない。
 */
size_t svg_renderer_still_bytes(const svg_renderer_ctx_t *ctx);
bool svg_renderer_set_still_memory(svg_renderer_ctx_t *ctx, void *memory, size_t bytes);

/**
 * 同じ形を何度も描くときに、塗る範囲を取っておくメモリーを渡す (PSRAM でよい)。
 * 取っておくのは、フィルターでゆがめた線や図形と、命令の長い形のうち、前にも同じ形で描いたもの。
 * 大きさは SVG_RENDER_SHAPE_MIN_BYTES 以上。足りない分の形は、これまでどおり毎回計算する。
 * NULL を渡すか、大きさが足りなければ、使わない (false を返す)。描いている間は呼ばない。
 */
bool svg_renderer_set_shape_memory(svg_renderer_ctx_t *ctx, void *memory, size_t bytes);

/**
 * 受信 (apply_packet) と描画 (render_active) を別タスクで呼ぶ場合に、ロック関数を登録する。
 * apply_packet はパケット適用全体を、render_active はフレーム境界のスワップとスロット確定だけを
 * ロック下で行い、描画本体はロックなしで表スロットを読む（裏スロットにしか書き込みは来ない）。
 * 同一タスクから呼ぶだけなら登録不要。
 */
void svg_renderer_set_lock(svg_renderer_ctx_t *ctx, svg_renderer_lock_fn lock, svg_renderer_lock_fn unlock, void *arg);

/**
 * 動的パラメータ更新パケット (IR_PKT_SCENE_FULL, NODE_XFORM, NODE_STYLE, NODE_PATH, FRAME_COMMIT) を
 * CRC32検証のうえ適用する。
 *  - SCENE_FULL : 裏スロットへ書き込み、そのスロットの上書き表を初期化。未適用の COMMIT は取り消す（最新優先）。
 *  - NODE_XFORM / NODE_STYLE / NODE_PATH : 最新シーン（未表示の新シーンがあれば裏、なければ表）の上書き表へ反映。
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
 * 変更領域 (離れていれば、全部を囲む四角) を *changed に返す。シーン切替直後は全画面、変化がなければ w = h = 0。
 * フレームバッファには前回の描画結果が残っている前提で、毎回 render_active した結果とビット完全一致する。
 */
bool svg_renderer_render_changes(
    svg_renderer_ctx_t *ctx,
    uint16_t clear_color,
    svg_rect_t *changed
);

/**
 * 差分描画を、離れた範囲ごと・複数のコアで描くための入口。svg_renderer_render_changes はこの 2 つを順に呼ぶ。
 *
 *   size_t n;
 *   svg_rect_t r[8];
 *   if (svg_renderer_begin_changes(&ctx, 0, r, 8, &n))
 *       for (size_t i = 0; i < n; ++i) svg_renderer_render_rect(&ctx, NULL, r[i]);
 *
 * begin_changes は、予約済みの切替を済ませ、描き直す範囲を rects に書く (互いに重ならない。変化がなければ 0 個)。
 * 返した範囲は、次の begin_changes までに全部描くこと。描けなかったら svg_renderer_invalidate を呼ぶ。
 * render_rect は範囲をさらに分けて渡してもよく、scratch が別なら、重ならない範囲を同時に描ける
 * (scratch が NULL なら ctx の中のものを使う)。途中で届いたパケットは、次の begin_changes から効く。
 */
bool svg_renderer_begin_changes(
    svg_renderer_ctx_t *ctx,
    uint16_t clear_color,
    svg_rect_t *rects,
    size_t cap,
    size_t *count
);
bool svg_renderer_render_rect(svg_renderer_ctx_t *ctx, svg_render_scratch_t *scratch, svg_rect_t rect);

/**
 * 触った所 (x, y。画面の画素) を中身の範囲に含むノードを、番号の順に ids に書き、全部の数を返す (cap を超えた分は書かない)。
 * 範囲は、最後に描いたフレームの中身を囲む四角 (svg_renderer_render_changes などが持つもの) を margin 画素だけ広げたもの。
 * 形の外の角でも当たる。塗りも線もない形は、範囲に入らない。子のノードの形は、親の範囲にも入る
 */
size_t svg_renderer_pick(const svg_renderer_ctx_t *ctx, int32_t x, int32_t y, int32_t margin, uint16_t *ids, size_t cap);

/** framebuffer の中身が前の絵でなくなったことを伝える。次の差分描画は全画面を描く。 */
void svg_renderer_invalidate(svg_renderer_ctx_t *ctx);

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
