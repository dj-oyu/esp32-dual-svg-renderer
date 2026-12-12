#ifndef ESP32_SVG_IR_SPEC_H
#define ESP32_SVG_IR_SPEC_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Single Source of Truth: Interpreter <-> Renderer バイナリ中間表現 (IR) 仕様
 * エンディアン: Little Endian 固定
 * 座標表現: Q16.16 固定小数点 (1.0 = 65536)
 */

#define IR_MAGIC            0x53564732u /* "SVG2" */
/* v4: IR_PKT_NODE_STYLE に opacity_u8 / visible / 継承マスクを追加 (20B) */
/* v5: IR_OP_PATH_MORPH / IR_OP_PATH_DASH と IR_PKT_NODE_PATH を追加 (線の形と破線位相のアニメーション) */
/* v6: IR_OP_SET_STROKE_GRAD / IR_OP_SET_STROKE_RADIAL_GRAD を追加 (線のグラデーション) */
/* v7: IR_OP_PUSH_GROUP (まとめて掛ける不透明度) と IR_OP_FILTER (ぼかし・影・ゆがみ) を追加。
 *     グラデーションの flags に、色を光の強さで混ぜる指定を追加 */
#define IR_PROTOCOL_VERSION 7u

/* ハードウェアメモリ予算の境界定数 */
#define IR_MAX_BUFFER_BYTES (64u * 1024u)
#define IR_MAX_NODES        256u
#define IR_MAX_PATH_DEPTH   16u

/* C99 互換のコンパイル時不変条件チェック */
#define IR_STATIC_ASSERT(cond, name) typedef char ir_static_assert_##name[(cond) ? 1 : -1]

typedef int32_t q16_16_t;

#define Q16_16_ONE          ((q16_16_t)65536)
#define FLOAT_TO_Q16_16(f)  ((q16_16_t)((f) * 65536.0f))
#define Q16_16_TO_FLOAT(q)  ((float)(q) / 65536.0f)

/* Fill rule */
typedef enum {
    IR_FILL_NONZERO = 0u,
    IR_FILL_EVENODD = 1u
} ir_fill_rule_t;

/* Issue #20: ストローク端・角スタイル (SVG 初期値: butt / miter / 4.0) */
typedef enum {
    IR_LINECAP_BUTT   = 0u,
    IR_LINECAP_ROUND  = 1u,
    IR_LINECAP_SQUARE = 2u
} ir_linecap_t;

typedef enum {
    IR_LINEJOIN_MITER = 0u,
    IR_LINEJOIN_ROUND = 1u,
    IR_LINEJOIN_BEVEL = 2u
} ir_linejoin_t;

/* 2D アフィン変換行列 [a c tx; b d ty; 0 0 1] */
typedef struct __attribute__((packed)) {
    q16_16_t a;
    q16_16_t b;
    q16_16_t c;
    q16_16_t d;
    q16_16_t tx;
    q16_16_t ty;
} ir_matrix2d_t;

/* パケット種別 */
typedef enum {
    IR_PKT_SCENE_FULL   = 0x01, /* シーン全体のバイナリIR転送 (A/Bバッファ切替) */
    IR_PKT_NODE_XFORM   = 0x02, /* 特定ノードの動的アフィン変換行列のみ更新 */
    IR_PKT_NODE_STYLE   = 0x03, /* 特定ノードの色・線幅のみ更新 */
    IR_PKT_FRAME_COMMIT = 0x04, /* 描画トリガー / バッファフリップ指示 */
    IR_PKT_NODE_PATH    = 0x05  /* 特定ノードのパス形状の混合係数・破線位相のみ更新 */
} ir_packet_type_t;

/* 描画オペコード (Interpreterによりすべて直線と三次ベジェへ正規化済み) */
typedef enum {
    IR_OP_SET_VIEWBOX   = 0x01, /* min_x, min_y, width, height (q16_16_t x 4) */
    IR_OP_BEGIN_NODE    = 0x10, /* node_id (uint16_t) + 初期行列 (ir_matrix2d_t) */
    IR_OP_END_NODE      = 0x11,
    IR_OP_PUSH_CLIP     = 0x12, /* clip_rule (uint8_t); 現在のパスをクリップ領域として積む */
    IR_OP_POP_CLIP      = 0x13, /* クリップスタックを 1 段ポップ */
    IR_OP_PUSH_MASK     = 0x14, /* byte_len (uint16_t) + マスク用 IR 列 (輝度 -> アルファ) */
    IR_OP_POP_MASK      = 0x15, /* マスクスタックを 1 段ポップ */
    /* 中身を不透明度 1 で重ねた結果に、まとめて不透明度を掛ける。
     * opacity (u8), flags (u8), byte_len (u16: 中身の長さ), 中身, IR_OP_POP_GROUP。
     * 中身は、行を分けて何度か描くことがある。前の中身や外側の描画状態に頼らず、要る状態を中で指定する */
    IR_OP_PUSH_GROUP    = 0x16,
    IR_OP_POP_GROUP     = 0x17,
    /* ir_filter_head_t, 値 (q16_16_t) x param_count, ir_filter_layer_t x layer_count, 中身, IR_OP_END_FILTER。
     * 中身を、重ねる枚数だけ違う見せ方で描く。中身の描画状態は初期値から始まり、外へは残らない */
    IR_OP_FILTER        = 0x18,
    IR_OP_END_FILTER    = 0x19,
    IR_OP_SET_FILL      = 0x20, /* RGBA8888 (uint32_t) + fill_rule (uint8_t) */
    IR_OP_SET_STROKE       = 0x21, /* RGBA8888 (uint32_t) + width (q16_16_t) */
    IR_OP_SET_STROKE_STYLE = 0x22, /* linecap (u8) + linejoin (u8) + miter_limit (q16_16_t) */
    IR_OP_SET_FILL_GRAD        = 0x23, /* flags (u8: bit0=fill_rule, bits1..2=spread, bit3=linearRGB), x0,y0,x1,y1 (q16_16_t x 4), stop_count (u8), [offset, rgba] x N */
    IR_OP_SET_FILL_RADIAL_GRAD = 0x24, /* flags (u8), cx,cy,fx,fy,ax,ay,bx,by (q16_16_t x 8), stop_count (u8), [offset, rgba] x N */
    /* 線のグラデーション。中身は塗り用と同じ (flags の bit0 は使わない)。IR_OP_SET_STROKE の後に置き、次の IR_OP_SET_STROKE まで効く */
    IR_OP_SET_STROKE_GRAD        = 0x25,
    IR_OP_SET_STROKE_RADIAL_GRAD = 0x26,
    IR_OP_MOVE_TO       = 0x30, /* x, y (q16_16_t x 2) */
    IR_OP_LINE_TO       = 0x31, /* x, y (q16_16_t x 2) */
    IR_OP_CUBIC_TO      = 0x32, /* x1, y1, x2, y2, x, y (q16_16_t x 6) */
    IR_OP_CLOSE_PATH    = 0x33,
    IR_OP_QUAD_TO       = 0x34, /* x1, y1, x, y (q16_16_t x 4) */
    IR_OP_REL_MOVE_TO   = 0x35, /* dx, dy (int16_t Q10.6 x 2) */
    IR_OP_REL_LINE_TO   = 0x36, /* dx, dy (int16_t Q10.6 x 2) */
    IR_OP_REL_QUAD_TO   = 0x37, /* dx1, dy1, dx, dy (int16_t Q10.6 x 4) */
    IR_OP_REL_CUBIC_TO  = 0x38, /* dx1, dy1, dx2, dy2, dx, dy (int16_t Q10.6 x 6) */
    IR_OP_REPLAY_PATH   = 0x39, /* start_off(u16), byte_len(u16), dx(q16), dy(q16) */
    /* 次の IR_OP_DRAW_PATH / IR_OP_PUSH_CLIP までの 1 パスだけに効く修飾。ジオメトリ命令の直前に置く */
    IR_OP_PATH_MORPH    = 0x3A, /* key_count(u8), shift(u8), pt_count(u16), [dx, dy (int16_t)] x pt_count x key_count */
    IR_OP_PATH_DASH     = 0x3B, /* count(u8), offset(q16), len(q16) x count。長さはパス座標系 */
    IR_OP_DRAW_PATH     = 0x40  /* 現在のパスをFill/Strokeで確定描画 */
} ir_opcode_t;

/* パケット共通ヘッダ (16 bytes) */
typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t  version;
    uint8_t  pkt_type;
    uint16_t flags;
    uint32_t payload_len;
    uint32_t crc32;       /* IEEE CRC32 over (header with crc32 = 0) || payload */
} ir_packet_header_t;

/* 動的ノード変形パケットペイロード (28 bytes) */
typedef struct __attribute__((packed)) {
    uint16_t      node_id;
    uint16_t      reserved;
    ir_matrix2d_t transform;
} ir_node_xform_payload_t;

/* 動的ノードスタイル変更マスク */
#define IR_STYLE_MASK_FILL           (1u << 0)
#define IR_STYLE_MASK_STROKE         (1u << 1)
#define IR_STYLE_MASK_STROKE_WIDTH   (1u << 2)
#define IR_STYLE_MASK_OPACITY        (1u << 3) /* 乗算透明度 (opacity_u8: 0..255) */
#define IR_STYLE_MASK_VISIBILITY     (1u << 4) /* 表示フラグ (visible: 0/1) */
#define IR_STYLE_MASK_FILL_INHERIT   (1u << 5) /* <g> 継承塗り (自前 fill を持つ子には当てない) */
#define IR_STYLE_MASK_STROKE_INHERIT (1u << 6) /* <g> 継承線 (自前 stroke を持つ子には当てない) */

/* IR_OP_SET_FILL の fill_rule バイト上位ビット (bit 0 = nonzero/evenodd) */
#define IR_FILL_FLAG_EXPLICIT        0x80u /* 子が自前の fill を明示指定した */
#define IR_FILL_FLAG_STROKE_EXPLICIT 0x40u /* 子が自前の stroke を明示指定した */

#define IR_MAX_GRAD_STOPS      8u
#define IR_GRAD_SPREAD_PAD     0u
#define IR_GRAD_SPREAD_REFLECT 1u
#define IR_GRAD_SPREAD_REPEAT  2u

#define IR_GRAD_FLAG_LINEAR_RGB 0x08u /* color-interpolation="linearRGB" */

/* IR_OP_PUSH_GROUP の flags: このノードの NODE_STYLE の不透明度は、1 つずつではなくまとめて掛ける */
#define IR_GROUP_NODE_OPACITY  0x01u

/* IR_OP_FILTER。長さと位置は、フィルターを付けた要素の座標で持つ (matrix でノードの座標へ直す) */
#define IR_MAX_FILTER_LAYERS   4u
#define IR_MAX_FILTER_PARAMS   24u
#define IR_MAX_FILTER_DEPTH    2u    /* フィルターの中のフィルターまで */
#define IR_FILTER_REGION       0x01u /* region の外には描かない */
#define IR_FILTER_REGION_USER  0x02u /* region は座標そのもの。なければ、中身の範囲に対する割合 */

typedef struct __attribute__((packed)) {
    uint8_t       layer_count;
    uint8_t       param_count;
    uint8_t       flags;
    uint8_t       reserved;
    uint16_t      byte_len;
    ir_matrix2d_t matrix;
    q16_16_t      region[4]; /* x, y, 幅, 高さ */
} ir_filter_head_t;

#define IR_FILTER_SOLID      0x01u /* 形だけを使い、rgba の色で塗る (影・光) */
#define IR_FILTER_LINEAR_RGB 0x02u /* 色を光の強さで混ぜる */
#define IR_FILTER_FLOOD      0x04u /* 範囲を rgba で塗りつぶす */

/* 重ねる 1 枚。sx などは値の番号 (1 始まり。0 = なし)。
 * 値は、そのノードの IR_PKT_NODE_PATH (key = 番号, weight = 値) で置き換えられる */
typedef struct __attribute__((packed)) {
    uint8_t  flags;
    uint8_t  octaves;  /* ゆがみのノイズの重ね数。0 = ゆがませない */
    uint8_t  noise;    /* bit0: turbulence, bits1-2: 横にずらす成分, bits3-4: 縦にずらす成分 */
    uint8_t  sx, sy;   /* ぼかしの標準偏差 */
    uint8_t  dx, dy;   /* ずらす量 */
    uint8_t  scale, fx, fy, seed; /* ゆがみの大きさ、ノイズの細かさと種 */
    uint8_t  gain, bias;          /* ぼかした後の濃さ = gain * 濃さ + bias */
    uint8_t  reserved;
    uint32_t rgba;
} ir_filter_layer_t;

/* 動的ノードスタイルパケットペイロード (20 bytes) */
typedef struct __attribute__((packed)) {
    uint16_t node_id;
    uint16_t mask;
    uint32_t fill_rgba;
    uint32_t stroke_rgba;
    q16_16_t stroke_width;
    uint8_t  opacity_u8; /* 0..255 (255 = 1.0) */
    uint8_t  visible;    /* 0 = hidden, 1 = visible */
    uint16_t reserved;
} ir_node_style_payload_t;

/* 動的パス形状パケットペイロード (28 bytes)
 * 直後のパスの i 番目の点 = 元の点 + Σ_j weight[j] * (delta[key[j]][i] << shift)
 *   key は 1 始まり (IR_OP_PATH_MORPH の並び順)。key = 0 の項は無視する。
 * 2 つの形の補間 (d / points) は重み (1-f, f)、x1 や rx のように形が線形に変わる属性は
 * 「1 増やしたときの差」に変化量を掛けて足す。どちらも同じ式で表せる。 */
#define IR_MORPH_MAX_TERMS          4u
#define IR_MAX_DASH_ENTRIES         16u
#define IR_PATH_FLAG_DASH_OFFSET    (1u << 0) /* dash_offset で IR_OP_PATH_DASH の offset を置き換える */

typedef struct __attribute__((packed)) {
    uint16_t node_id;
    uint8_t  term_count;
    uint8_t  flags;
    uint8_t  key[IR_MORPH_MAX_TERMS];
    q16_16_t weight[IR_MORPH_MAX_TERMS];
    q16_16_t dash_offset;
} ir_node_path_payload_t;

/* バイナリレイアウト不変条件 (コンパイル時強制) */
IR_STATIC_ASSERT(sizeof(ir_matrix2d_t) == 24, matrix2d_size_24);
IR_STATIC_ASSERT(sizeof(ir_packet_header_t) == 16, packet_header_size_16);
IR_STATIC_ASSERT(sizeof(ir_node_xform_payload_t) == 28, node_xform_payload_size_28);
IR_STATIC_ASSERT(sizeof(ir_node_style_payload_t) == 20, node_style_payload_size_20);
IR_STATIC_ASSERT(sizeof(ir_node_path_payload_t) == 28, node_path_payload_size_28);
IR_STATIC_ASSERT(sizeof(ir_filter_head_t) == 46, filter_head_size_46);
IR_STATIC_ASSERT(sizeof(ir_filter_layer_t) == 18, filter_layer_size_18);

#ifdef __cplusplus
}
#endif

#endif /* ESP32_SVG_IR_SPEC_H */
