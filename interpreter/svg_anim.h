#ifndef ESP32_SVG_ANIM_H
#define ESP32_SVG_ANIM_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "ir_spec.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 1 シーンで動かせる量。メモリに余裕があれば、ビルド時に -D で増やせる */
#ifndef SVG_ANIM_MAX_NODES
#define SVG_ANIM_MAX_NODES        32u
#endif
#ifndef SVG_ANIM_MAX_TRACKS
#define SVG_ANIM_MAX_TRACKS       48u
#endif
#define SVG_ANIM_MAX_KEYS         12u
#define SVG_ANIM_MAX_BEGINS       4u
#define SVG_ANIM_MAX_MOTION_PATHS 8u
#define SVG_ANIM_MAX_MOTION_PTS   64u
#define SVG_ANIM_MAX_MORPH_KEYS   24u /* 1 ノードの d / points に書ける値の合計 (全トラック) */

typedef enum {
    SVG_ANIM_PROP_NONE = 0,
    SVG_ANIM_XFORM_TRANSLATE,
    SVG_ANIM_XFORM_ROTATE,
    SVG_ANIM_XFORM_SCALE,
    SVG_ANIM_XFORM_SKEWX,
    SVG_ANIM_XFORM_SKEWY,
    SVG_ANIM_ATTR_X,
    SVG_ANIM_ATTR_Y,
    SVG_ANIM_ATTR_R,
    SVG_ANIM_ATTR_WIDTH,
    SVG_ANIM_ATTR_HEIGHT,
    SVG_ANIM_MOTION,
    SVG_ANIM_ATTR_FILL,
    SVG_ANIM_ATTR_STROKE,
    SVG_ANIM_ATTR_STROKE_WIDTH,
    SVG_ANIM_ATTR_OPACITY,
    SVG_ANIM_ATTR_FILL_OPACITY,
    SVG_ANIM_ATTR_STROKE_OPACITY,
    SVG_ANIM_ATTR_VISIBILITY,
    SVG_ANIM_PATH_SHAPE,      /* <path d> / <polyline points> / <polygon points> */
    SVG_ANIM_PATH_X1,         /* ここから SVG_ANIM_PATH_RY まで geom_key[] の並びと同じ */
    SVG_ANIM_PATH_Y1,
    SVG_ANIM_PATH_X2,
    SVG_ANIM_PATH_Y2,
    SVG_ANIM_PATH_RX,
    SVG_ANIM_PATH_RY,
    SVG_ANIM_PATH_DASHOFFSET,
    SVG_ANIM_FILTER_PARAM     /* <filter> の部品の値。filter_key 番を置き換える */
} svg_anim_prop_t;

#define SVG_ANIM_GEOM_ATTRS 6u

typedef enum {
    SVG_ANIM_CALC_LINEAR = 0,
    SVG_ANIM_CALC_DISCRETE = 1,
    SVG_ANIM_CALC_SPLINE = 2
} svg_anim_calc_mode_t;

typedef enum {
    SVG_ANIM_ROT_NONE = 0,
    SVG_ANIM_ROT_AUTO = 1,
    SVG_ANIM_ROT_AUTO_REVERSE = 2,
    SVG_ANIM_ROT_FIXED = 3
} svg_anim_rot_mode_t;

typedef struct {
    float    x[SVG_ANIM_MAX_MOTION_PTS];
    float    y[SVG_ANIM_MAX_MOTION_PTS];
    float    cum_len[SVG_ANIM_MAX_MOTION_PTS];
    uint16_t pt_count;
    float    total_len;
} svg_anim_motion_path_t;

typedef struct {
    uint16_t node_id;
    float    parent_xform[6]; /* a, b, c, d, tx, ty */
    float    local_xform[6];  /* a, b, c, d, tx, ty */
    uint32_t base_fill_rgba;  /* 要素本来の色（opacity 乗算前） */
    uint32_t base_stroke_rgba;/* 要素本来の線色（opacity 乗算前） */
    float    base_stroke_width;
    float    parent_opacity; /* 静的祖先から引き継いだ未出力透明度 */
    float    base_opacity;   /* 要素自身の opacity 属性値 */
    float    base_fill_opacity;
    float    base_stroke_opacity;
    float    base_pos_x;
    float    base_pos_y;
    float    base_r;         /* <circle r> 初期値 */
    float    geom_ref_r;     /* IR に出力した <circle> 半径 (0 = 非対象) */
    float    base_w;         /* <rect width> 初期値 */
    float    geom_ref_w;     /* IR に出力した <rect> 幅 (0 = 非対象) */
    float    base_h;         /* <rect height> 初期値 */
    float    geom_ref_h;     /* IR に出力した <rect> 高さ (0 = 非対象) */
    float    stroke_scale;
    uint16_t anim_style_mask;/* 実際にトラックが付いたスタイル属性マスク */
    bool     is_group;       /* <g>/<use>/<symbol> 等コンテナノード */
    bool     has_fill;
    bool     has_stroke;
    bool     base_visible;
    bool     has_xform_anim;
    bool     has_style_anim;
    /* IR_OP_PATH_MORPH を伴うノードの対応表 (形の番号は 0 = 元の形, 1.. = 差分の並び順) */
    bool     has_path_anim;
    uint8_t  morph_map[SVG_ANIM_MAX_MORPH_KEYS]; /* 出現順の値 -> 形の番号 (0xFF = 使えない) */
    uint16_t morph_src[SVG_ANIM_MAX_MORPH_KEYS]; /* 値の文字列の番地の下位 16 bit (コンパイル時の照合用) */
    uint8_t  morph_count;                        /* morph_map の使用数 */
    uint8_t  geom_key[SVG_ANIM_GEOM_ATTRS];      /* x1,y1,x2,y2,rx,ry を 1 増やす差分の番号 (0 = なし) */
    float    base_geom[SVG_ANIM_GEOM_ATTRS];
    float    base_dash_offset;
    float    dash_scale;                         /* stroke-dashoffset の単位 -> パス座標系 */
    bool     has_dash;
    bool     is_filter;                          /* <filter> の値だけを動かすノード */
    /* 差分送出用キャッシュ */
    bool                    has_emitted_xform;
    bool                    has_emitted_style;
    bool                    has_emitted_path;
    ir_matrix2d_t           last_xform;
    ir_node_style_payload_t last_style;
    ir_node_path_payload_t  last_path;
} svg_anim_node_t;

typedef struct {
    uint16_t             node_idx;
    svg_anim_prop_t      prop;
    svg_anim_calc_mode_t calc_mode;
    bool                 additive_sum;
    bool                 accumulate_sum;
    bool                 fill_freeze;
    bool                 has_repeat_count;
    bool                 repeat_indefinite;
    bool                 is_set;
    int8_t               motion_path_idx; /* -1 = 非モーション */
    uint8_t              motion_rot_mode; /* svg_anim_rot_mode_t */
    float                motion_rot_deg;
    float                repeat_count;
    float                repeat_dur_ms; /* 0 = 省略, >0 = ms, <0 = indefinite */
    float                begin_times[SVG_ANIM_MAX_BEGINS];
    uint8_t              begin_count;   /* 0 = 開始しない (読めない begin / 循環) */
    float                dur_ms;
    uint8_t              key_count;
    uint8_t              val_arity;
    uint8_t              filter_key;
    float                key_times[SVG_ANIM_MAX_KEYS];
    float                splines[SVG_ANIM_MAX_KEYS - 1u][4];
    float                vals[SVG_ANIM_MAX_KEYS][4];
    /* コンパイル時のみ使用する一時参照 (compile 完了時にクリア) */
    const char          *anim_id;
    uint16_t             anim_id_len;
    const char          *begin_str;
    uint16_t             begin_str_len;
} svg_anim_track_t;

/**
 * ゼロヒープ固定長アニメーションタイムライン。
 * 呼び出し側が静的領域等に確保し、svg_interpreter_set_anim_timeline() で渡す。
 */
typedef struct {
    svg_anim_node_t        nodes[SVG_ANIM_MAX_NODES];
    size_t                 node_count;
    svg_anim_track_t       tracks[SVG_ANIM_MAX_TRACKS];
    size_t                 track_count;
    svg_anim_motion_path_t motion_paths[SVG_ANIM_MAX_MOTION_PATHS];
    size_t                 motion_path_count;
    uint16_t               packet_seq;
    /* Issue #43: 上限超過で破棄された要素数 (0 なら全件収容) */
    uint32_t               dropped_nodes;
    uint32_t               dropped_tracks;
    uint32_t               dropped_keys;
} svg_anim_timeline_t;

typedef bool (*svg_anim_packet_sink_fn)(const uint8_t *pkt, size_t pkt_len, void *user_arg);

/**
 * タイムラインを空状態へリセットする。
 */
void svg_anim_timeline_reset(svg_anim_timeline_t *tl);

/**
 * 指定時刻 t_ms における 1 ノード分の変換行列・スタイルを評価する。
 */
bool svg_anim_eval_node(
    const svg_anim_timeline_t *tl,
    size_t node_idx,
    float t_ms,
    ir_matrix2d_t *out_xform,
    ir_node_style_payload_t *out_style
);

/**
 * 指定時刻 t_ms における 1 ノード分のパス形状（混合係数・破線位相）を評価する。
 * 形のアニメーションを持たないノードでは false を返す。
 */
bool svg_anim_eval_node_path(
    const svg_anim_timeline_t *tl,
    size_t node_idx,
    float t_ms,
    ir_node_path_payload_t *out_path
);

/**
 * 時刻 t_ms で全アニメ対象ノードを評価し、前回送出値から変化したノードのみ
 * IR_PKT_NODE_XFORM / IR_PKT_NODE_STYLE / IR_PKT_NODE_PATH パケットを sink へ送出する。
 * send_commit が true かつ 1 件以上送出した場合、末尾に IR_PKT_FRAME_COMMIT も送出する。
 * 戻り値: 送出した総パケット数（引数不正・バッファ不足・sink 失敗時は -1）。
 */
int svg_anim_step(
    svg_anim_timeline_t *tl,
    float t_ms,
    bool force_all,
    bool send_commit,
    uint8_t *pkt_scratch,
    size_t pkt_scratch_cap,
    svg_anim_packet_sink_fn sink,
    void *user_arg
);

#ifdef __cplusplus
}
#endif

#endif /* ESP32_SVG_ANIM_H */
