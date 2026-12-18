#include "renderer.h"
#include "renderer_pie.h"
#include <string.h>
#include <math.h>

/* =========================================================================
 * 色変換・RGB565 アルファブレンディング・バイトスワップ
 * ========================================================================= */
#if defined(__GNUC__) || defined(__clang__)
#define SVG_FX_NOINLINE __attribute__((noinline))
#define SVG_FX_INLINE inline __attribute__((always_inline))
#else
#define SVG_FX_NOINLINE
#define SVG_FX_INLINE inline
#endif

static uint16_t bswap16(uint16_t v) {
    return (uint16_t)((v >> 8) | (v << 8));
}

static uint16_t rgba8888_to_rgb565(uint32_t rgba) {
    uint8_t r = (uint8_t)((rgba >> 24) & 0xFFu);
    uint8_t g = (uint8_t)((rgba >> 16) & 0xFFu);
    uint8_t b = (uint8_t)((rgba >> 8)  & 0xFFu);
    return (uint16_t)(((uint16_t)(r & 0xF8u) << 8) |
                      ((uint16_t)(g & 0xFCu) << 3) |
                      ((uint16_t)(b >> 3)));
}

/* 座標を画素の番号にする。(int32_t)floorf(v) と (int32_t)ceilf(v) と同じ値を、関数を呼ばずに求める。
 * int32_t に入らない値の変換は、C では決まっておらず、チップごとに違う値になる。画面より十分に遠い所で止め、
 * 結果に画面の大きさくらいを足しても引いてもあふれないようにする。数でない値は、右 (下) の端の外とみなす */
#define PX_FAR 1000000000
static inline int32_t floor_i32(float v) {
    if (!(v > -(float)PX_FAR && v < (float)PX_FAR)) return (v < 0.0f) ? -PX_FAR : PX_FAR;
    const int32_t i = (int32_t)v;
    return i - (int32_t)((float)i > v);
}

static inline int32_t ceil_i32(float v) {
    if (!(v > -(float)PX_FAR && v < (float)PX_FAR)) return (v < 0.0f) ? -PX_FAR : PX_FAR;
    const int32_t i = (int32_t)v;
    return i + (int32_t)((float)i < v);
}

static inline uint32_t div255_exact(uint32_t x) {
    /* 0 <= x <= 65534 に対して floor(x / 255) とビット完全一致 */
    return ((x >> 8) + x + 1u) >> 8;
}

static uint16_t blend_rgb565_native(uint16_t dst, uint32_t src_rgba) {
    uint32_t sa = src_rgba & 0xFFu;
    if (sa == 0u) return dst;
    if (sa == 255u) return rgba8888_to_rgb565(src_rgba);

    uint32_t sr = (src_rgba >> 24) & 0xFFu;
    uint32_t sg = (src_rgba >> 16) & 0xFFu;
    uint32_t sb = (src_rgba >> 8)  & 0xFFu;

    /* 乗算シフトによるビット完全一致 5/6->8bit 展開 (除算ゼロ) */
    uint32_t dr = (((uint32_t)(dst >> 11) & 0x1Fu) * 16847u) >> 11;
    uint32_t dg = (((uint32_t)(dst >> 5)  & 0x3Fu) * 8290u)  >> 11;
    uint32_t db = (((uint32_t)(dst)       & 0x1Fu) * 16847u) >> 11;

    uint32_t inv_a = 255u - sa;
    uint32_t or_ = div255_exact(sr * sa + dr * inv_a + 127u);
    uint32_t og  = div255_exact(sg * sa + dg * inv_a + 127u);
    uint32_t ob  = div255_exact(sb * sa + db * inv_a + 127u);

    return (uint16_t)(((or_ & 0xF8u) << 8) | ((og & 0xFCu) << 3) | (ob >> 3));
}

static uint16_t encode_pixel(uint16_t native565, bool swap) {
    return swap ? bswap16(native565) : native565;
}

static uint16_t blend_pixel(uint16_t stored_dst, uint32_t src_rgba, bool swap) {
    uint16_t dst = swap ? bswap16(stored_dst) : stored_dst;
    uint16_t out = blend_rgb565_native(dst, src_rgba);
    return swap ? bswap16(out) : out;
}

/* =========================================================================
 * 行列・座標変換 (Q16.16 -> スクリーン float 座標)
 * ========================================================================= */
/* Issue #39: active_xform の平均スケール (interpreter の fmat_avg_scale と同一式) */
static float matrix_avg_scale(const ir_matrix2d_t *m) {
    if (m->a == Q16_16_ONE && m->b == 0 && m->c == 0 && m->d == Q16_16_ONE) return 1.0f;
    float a = Q16_16_TO_FLOAT(m->a);
    float b = Q16_16_TO_FLOAT(m->b);
    float c = Q16_16_TO_FLOAT(m->c);
    float d = Q16_16_TO_FLOAT(m->d);
    float sx = sqrtf(a * a + b * b);
    float sy = sqrtf(c * c + d * d);
    float avg = 0.5f * (sx + sy);
    return (avg < 1e-4f) ? 1.0f : avg;
}

static ir_matrix2d_t matrix_identity(void) {
    ir_matrix2d_t m = { Q16_16_ONE, 0, 0, Q16_16_ONE, 0, 0 };
    return m;
}

static ir_matrix2d_t matrix_mul_q16(const ir_matrix2d_t *m1, const ir_matrix2d_t *m2) {
    ir_matrix2d_t r;
    r.a  = (q16_16_t)(((int64_t)m1->a * m2->a  + (int64_t)m1->c * m2->b)  >> 16);
    r.b  = (q16_16_t)(((int64_t)m1->b * m2->a  + (int64_t)m1->d * m2->b)  >> 16);
    r.c  = (q16_16_t)(((int64_t)m1->a * m2->c  + (int64_t)m1->c * m2->d)  >> 16);
    r.d  = (q16_16_t)(((int64_t)m1->b * m2->c  + (int64_t)m1->d * m2->d)  >> 16);
    r.tx = (q16_16_t)((((int64_t)m1->a * m2->tx + (int64_t)m1->c * m2->ty) >> 16) + m1->tx);
    r.ty = (q16_16_t)((((int64_t)m1->b * m2->tx + (int64_t)m1->d * m2->ty) >> 16) + m1->ty);
    return r;
}

typedef struct {
    float scale;
    float off_x;
    float off_y;
} viewport_xform_t;

typedef struct {
    uint16_t *fb;
    uint16_t  clip_x0;
    uint16_t  clip_x1;    /* exclusive */
    uint16_t  clip_y0;    /* clipped Y start (>= band_y) */
    uint16_t  clip_y1;    /* clipped Y end (<= band_end_y) */
    uint16_t  band_y;
    uint16_t  band_end_y; /* exclusive */
    uint16_t  stride_px;
    bool           swap;
    bool           has_path_clip;
    const uint8_t *mask_buf;
    uint16_t       mask_stride;
} render_target_t;

/* 32 bit に飽和させてから float にする。int64_t のままだと、FPU が単精度のチップではソフト計算になる (Issue #30) */
static inline float q32_to_float(int64_t v) {
    int32_t n = (v > INT32_MAX) ? INT32_MAX : (v < INT32_MIN) ? INT32_MIN : (int32_t)v;
    return (float)n * (1.0f / 65536.0f);
}

/* 壊れた IR の大きすぎる値でも、足し算があふれない */
static inline q16_16_t q16_add(q16_16_t a, q16_16_t b) {
    const int64_t v = (int64_t)a + b;
    return (v > INT32_MAX) ? INT32_MAX : (v < INT32_MIN) ? INT32_MIN : (q16_16_t)v;
}

static void transform_to_screen(
    const ir_matrix2d_t *m,
    const viewport_xform_t *vp,
    q16_16_t qx,
    q16_16_t qy,
    float *out_x,
    float *out_y
) {
    /* 64-bit 中間演算で Q16.16 オーバーフローを防止 */
    int64_t nx = (((int64_t)m->a * (int64_t)qx + (int64_t)m->c * (int64_t)qy) >> 16) + (int64_t)m->tx;
    int64_t ny = (((int64_t)m->b * (int64_t)qx + (int64_t)m->d * (int64_t)qy) >> 16) + (int64_t)m->ty;
    float sx = q32_to_float(nx);
    float sy = q32_to_float(ny);
    *out_x = sx * vp->scale + vp->off_x;
    *out_y = sy * vp->scale + vp->off_y;
}

/* =========================================================================
 * パスエッジ収集 & 適応的 De Casteljau 三次ベジェフラット化 (ゼロヒープ)
 * ========================================================================= */
/* IR_OP_PATH_DASH の状態。長さは画面のピクセル。 */
typedef struct {
    float   pat[IR_MAX_DASH_ENTRIES];
    float   total;
    float   offset;
    float   rem;
    uint8_t count;   /* 0 = 実線 */
    uint8_t idx;     /* 偶数 = 描く区間 */
    bool    in_dash;
} path_dash_t;

struct screen_grad;
struct fx_warp;

/* 塗る範囲を、画面に描く代わりに書き出す先 (取っておく形) */
typedef struct {
    uint16_t *cover;    /* 上位 8 bit = 前の列からの差 (255 なら 255 列進むだけ)、下位 8 bit = そこからの濃さ */
    uint32_t  n, cap;
    uint32_t *row_at;   /* 行ごとの cover の始まり */
    int32_t   y0, row;  /* row_at[0] の行と、次に書く行 */
    bool      no_room;
    bool      too_many; /* 辺が入りきらない。行を減らしてやり直す */
} shape_sink_t;

typedef struct {
    svg_render_scratch_t *ctx;
    const struct fx_warp *warp;          /* NULL なら形をゆがませない */
    float  warp_pad;                     /* ゆがみで動く画素数の上限 */
    float  warp_at[2], warp_to[2];       /* 最後に動かした点と、その行き先。次の線分は、たいていここから始まる */
    const struct screen_grad *stroke_sg; /* 線のグラデーション (NULL = 単色) */
    shape_sink_t *sink;                  /* NULL でなければ、描かずにここへ書き出す */
    path_dash_t dash;
    size_t edge_count;
    size_t seg_count;
    float  min_x;
    float  max_x;
    float  min_y;
    float  max_y;
    float  seg_min_y;
    float  seg_max_y;
    float  cull_y0;      /* 描く行の範囲。ここに掛からない辺は集めない */
    float  cull_y1;
    float  stroke_pad;   /* 線はこれだけ外まで残す */
    size_t subpath_seg;  /* 今の部分パスの最初の線分 */
    bool   next_seg_subpath_start;
} path_builder_t;

static void pb_reset(path_builder_t *pb, svg_render_scratch_t *ctx) {
    pb->ctx = ctx;
    pb->stroke_sg = NULL;
    pb->sink = NULL;
    pb->edge_count = 0;
    pb->seg_count = 0;
    pb->min_x = 1e9f;
    pb->max_x = -1e9f;
    pb->min_y = 1e9f;
    pb->max_y = -1e9f;
    pb->seg_min_y = 1e9f;
    pb->seg_max_y = -1e9f;
    pb->next_seg_subpath_start = true;
    pb->subpath_seg = 0u;
    pb->stroke_pad = -1.0f; /* まだ決めていない */
    pb->dash.count = 0u;
}

/* フィルターとマスクの中身は、同じ作業場所 (辺と線分) を使って描く。まだ描いていないパスが集めてあれば、ここで捨てる。
 * 正しい IR ではパスの途中に挟まらない。壊れた IR で残しておくと、上書きされた線分を座標として読んでしまう */
static void pb_drop_pending(path_builder_t *pb) {
    if (pb->edge_count > 0u || pb->seg_count > 0u) pb_reset(pb, pb->ctx);
}

static void pb_push_stroke_seg(path_builder_t *pb, float x0, float y0, float x1, float y1, bool subpath_start) {
    if (pb->seg_count >= SVG_RENDER_MAX_SEGMENTS) return;
    svg_render_seg_t *s = &pb->ctx->stroke_segs[pb->seg_count++];
    s->x0 = x0; s->y0 = y0; s->x1 = x1; s->y1 = y1;
    s->flags = subpath_start ? SVG_SEG_FLAG_SUBPATH_START : 0u;
    float sy0 = (y0 < y1) ? y0 : y1;
    float sy1 = (y0 > y1) ? y0 : y1;
    if (sy0 < pb->seg_min_y) pb->seg_min_y = sy0;
    if (sy1 > pb->seg_max_y) pb->seg_max_y = sy1;
}

static void dash_next_entry(path_dash_t *d) {
    /* 長さ 0 の区間は飛ばす。total > 0 なので必ず止まる */
    do {
        d->idx = (uint8_t)((d->idx + 1u) % d->count);
        if (d->idx & 1u) d->in_dash = false;
        d->rem = d->pat[d->idx];
    } while (d->rem <= 1e-5f);
}

static void dash_reset_subpath(path_dash_t *d) {
    float off = fmodf(d->offset, d->total);
    if (off < 0.0f) off += d->total;
    d->idx = 0u;
    d->in_dash = false;
    d->rem = d->pat[0];
    if (d->rem <= 1e-5f) dash_next_entry(d);
    while (off >= d->rem) {
        off -= d->rem;
        dash_next_entry(d);
    }
    d->rem -= off;
}

static void pb_add_dashed_segment(path_builder_t *pb, float x0, float y0, float x1, float y1) {
    path_dash_t *d = &pb->dash;
    if (pb->next_seg_subpath_start) {
        dash_reset_subpath(d);
        pb->next_seg_subpath_start = false;
    }
    float dx = x1 - x0, dy = y1 - y0;
    float len = sqrtf(dx * dx + dy * dy);
    if (len < 1e-5f) return;
    float walked = 0.0f, px = x0, py = y0;
    /* 線の部分が長さ 0 で隙間だけが極端に短い指定でも必ず止まるよう、刻む回数にも上限を置く */
    for (uint32_t guard = 0u; guard < 4u * SVG_RENDER_MAX_SEGMENTS &&
                              walked < len - 1e-5f && pb->seg_count < SVG_RENDER_MAX_SEGMENTS; ++guard) {
        float left = len - walked;
        float step = (left < d->rem) ? left : d->rem;
        walked += step;
        float t = walked / len;
        float nx = x0 + dx * t, ny = y0 + dy * t;
        if ((d->idx & 1u) == 0u && step > 1e-5f) {
            pb_push_stroke_seg(pb, px, py, nx, ny, !d->in_dash);
            d->in_dash = true;
        }
        px = nx; py = ny;
        d->rem -= step;
        if (d->rem <= 1e-5f) dash_next_entry(d);
    }
}

static inline bool pb_outside(const path_builder_t *pb, float y_min, float y_max, float pad) {
    return y_max <= pb->cull_y0 - pad || y_min >= pb->cull_y1 + pad;
}

static void pb_add_segment(path_builder_t *pb, float x0, float y0, float x1, float y1, bool for_stroke) {
    const float y_min = (y0 < y1) ? y0 : y1, y_max = (y0 < y1) ? y1 : y0;
    if (for_stroke && pb->dash.count > 0u) {
        pb_add_dashed_segment(pb, x0, y0, x1, y1); /* 破線は描く行の外の長さも数える */
    } else if (pb_outside(pb, y_min, y_max, pb->stroke_pad)) {
        return;
    } else if (for_stroke && pb->seg_count < SVG_RENDER_MAX_SEGMENTS) {
        pb_push_stroke_seg(pb, x0, y0, x1, y1, pb->next_seg_subpath_start);
        pb->next_seg_subpath_start = false;
    }

    /* 水平エッジはスキャンライン交差に寄与しないためスキップ */
    if (y_max - y_min < 1e-5f || pb_outside(pb, y_min, y_max, 0.0f)) return;
    if (pb->edge_count >= SVG_RENDER_MAX_EDGES) return;

    svg_render_edge_t *e = &pb->ctx->edges[pb->edge_count++];
    if (y0 < y1) {
        e->x0 = x0; e->y0 = y0; e->x1 = x1; e->y1 = y1; e->dir = 1;
    } else {
        e->x0 = x1; e->y0 = y1; e->x1 = x0; e->y1 = y0; e->dir = -1;
    }
    e->dxdy = (e->x1 - e->x0) / (e->y1 - e->y0);

    float ex_min = (e->x0 < e->x1) ? e->x0 : e->x1;
    float ex_max = (e->x0 > e->x1) ? e->x0 : e->x1;
    if (ex_min < pb->min_x) pb->min_x = ex_min;
    if (ex_max > pb->max_x) pb->max_x = ex_max;
    if (e->y0 < pb->min_y) pb->min_y = e->y0;
    if (e->y1 > pb->max_y) pb->max_y = e->y1;
}

static void pb_add_warped_line(path_builder_t *pb, float x0, float y0, float x1, float y1, bool for_stroke);

/* 図形の線分。線から作った多角形は、ここを通さず pb_add_segment へ直接渡す */
static inline void pb_add_line(path_builder_t *pb, float x0, float y0, float x1, float y1, bool for_stroke) {
    if (pb->warp) pb_add_warped_line(pb, x0, y0, x1, y1, for_stroke);
    else pb_add_segment(pb, x0, y0, x1, y1, for_stroke);
}

typedef struct {
    float x0, y0, x1, y1, x2, y2, x3, y3;
    uint8_t depth;
} cubic_stack_item_t;

static void pb_flatten_cubic(
    path_builder_t *pb,
    float x0, float y0,
    float x1, float y1,
    float x2, float y2,
    float x3, float y3,
    bool for_stroke
) {
    /* 固定長スタックで再帰ゼロ・ヒープゼロの De Casteljau 分割 */
    cubic_stack_item_t stk[16];
    int sp = 0;
    stk[0].x0 = x0; stk[0].y0 = y0;
    stk[0].x1 = x1; stk[0].y1 = y1;
    stk[0].x2 = x2; stk[0].y2 = y2;
    stk[0].x3 = x3; stk[0].y3 = y3;
    stk[0].depth = 0;
    sp = 1;

    const float tol_sq = pb->ctx->antialias ? 0.0625f : 0.25f; /* AA時は0.25px、通常時は0.5px */

    while (sp > 0) {
        cubic_stack_item_t c = stk[--sp];
        if (pb->dash.count == 0u) {
            float lo = (c.y0 < c.y1) ? c.y0 : c.y1, hi = (c.y0 < c.y1) ? c.y1 : c.y0;
            if (c.y2 < lo) lo = c.y2;
            if (c.y2 > hi) hi = c.y2;
            if (c.y3 < lo) lo = c.y3;
            if (c.y3 > hi) hi = c.y3;
            if (pb_outside(pb, lo, hi, pb->stroke_pad + pb->warp_pad)) continue;
        }
        float dx = c.x3 - c.x0;
        float dy = c.y3 - c.y0;
        float d2 = fabsf((c.x1 - c.x3) * dy - (c.y1 - c.y3) * dx);
        float d3 = fabsf((c.x2 - c.x3) * dy - (c.y2 - c.y3) * dx);
        float len_sq = dx * dx + dy * dy;

        bool flat = false;
        if (len_sq < 1e-6f) {
            float m1 = (c.x1 - c.x0) * (c.x1 - c.x0) + (c.y1 - c.y0) * (c.y1 - c.y0);
            float m2 = (c.x2 - c.x0) * (c.x2 - c.x0) + (c.y2 - c.y0) * (c.y2 - c.y0);
            flat = (m1 <= tol_sq && m2 <= tol_sq);
        } else {
            float d = d2 + d3;
            flat = (d * d <= tol_sq * len_sq);
        }

        if (flat || c.depth >= 8 || sp + 2 > 16) {
            pb_add_line(pb, c.x0, c.y0, c.x3, c.y3, for_stroke);
        } else {
            float x01 = 0.5f * (c.x0 + c.x1), y01 = 0.5f * (c.y0 + c.y1);
            float x12 = 0.5f * (c.x1 + c.x2), y12 = 0.5f * (c.y1 + c.y2);
            float x23 = 0.5f * (c.x2 + c.x3), y23 = 0.5f * (c.y2 + c.y3);
            float x012 = 0.5f * (x01 + x12),  y012 = 0.5f * (y01 + y12);
            float x123 = 0.5f * (x12 + x23),  y123 = 0.5f * (y12 + y23);
            float x0123 = 0.5f * (x012 + x123), y0123 = 0.5f * (y012 + y123);

            /* 右半分を先に積むと左半分から順に処理される */
            stk[sp].x0 = x0123; stk[sp].y0 = y0123;
            stk[sp].x1 = x123;  stk[sp].y1 = y123;
            stk[sp].x2 = x23;   stk[sp].y2 = y23;
            stk[sp].x3 = c.x3;  stk[sp].y3 = c.y3;
            stk[sp].depth = (uint8_t)(c.depth + 1);
            sp++;

            stk[sp].x0 = c.x0;  stk[sp].y0 = c.y0;
            stk[sp].x1 = x01;   stk[sp].y1 = y01;
            stk[sp].x2 = x012;  stk[sp].y2 = y012;
            stk[sp].x3 = x0123; stk[sp].y3 = y0123;
            stk[sp].depth = (uint8_t)(c.depth + 1);
            sp++;
        }
    }
}

/* =========================================================================
 * スキャンラインポリゴン充填 (Non-Zero / Even-Odd + RGB565 アルファブレンド)
 * ========================================================================= */
#define EDGE_NONE 0xFFFFu

/* 行 [y0, y0 + SVG_RENDER_EDGE_ROWS) にかかる辺を、最初に使う行ごとにつなぐ。並べ替えはしない。
 * center: 行の中央を通る辺だけを使う描き方 (AA なし) */
static void edges_by_row(path_builder_t *pb, int32_t y0, bool center) {
    svg_render_scratch_t *ctx = pb->ctx;
    const float top = (float)y0, bottom = (float)(y0 + (int32_t)SVG_RENDER_EDGE_ROWS);
    memset(ctx->edge_row, 0xFF, sizeof(ctx->edge_row));
    for (size_t k = pb->edge_count; k-- > 0u;) {
        const svg_render_edge_t *e = &ctx->edges[k];
        if (e->y1 <= top || e->y0 >= bottom) continue;
        int32_t r = 0;
        if (e->y0 > top) {
            r = (int32_t)e->y0;
            if (center && (float)r + 0.5f < e->y0) r++;
            r -= y0;
            if (r >= (int32_t)SVG_RENDER_EDGE_ROWS) continue;
        }
        ctx->edge_next[k] = ctx->edge_row[r];
        ctx->edge_row[r] = (uint16_t)k;
    }
}

/* この行から始まる辺を加える。いつも辺の番号の順に並べておくので、描く範囲を分けても足し算の順が変わらない */
static size_t edges_enter(svg_render_scratch_t *ctx, size_t n_active, int32_t row) {
    uint16_t *active = ctx->active_edges;
    for (uint16_t k = ctx->edge_row[row]; k != EDGE_NONE; k = ctx->edge_next[k]) {
        size_t j = n_active++;
        while (j > 0u && active[j - 1u] > k) {
            active[j] = active[j - 1u];
            j--;
        }
        active[j] = k;
    }
    return n_active;
}

/* Issue #19: パスクリップ時のみ 1 スキャンライン分のクリップマスク (0 / 255) を生成・キャッシュ */
static const uint8_t *ensure_clip_row(svg_render_scratch_t *ctx, int32_t y, const render_target_t *rt) {
    if (ctx->clip_row_y == y) return ctx->clip_row;
    ctx->clip_row_y = y;

    int32_t cx0 = (int32_t)rt->clip_x0;
    int32_t cx1 = (int32_t)rt->clip_x1;
    if (cx0 >= cx1) return ctx->clip_row;
    memset(ctx->clip_row + cx0, 255, (size_t)(cx1 - cx0));

    float sy = (float)y + 0.5f;
    for (uint8_t lvl = 0; lvl < ctx->clip_depth; ++lvl) {
        if (ctx->clip_stack[lvl].is_rect) continue;
        uint16_t estart = ctx->clip_stack[lvl].edge_start;
        uint16_t ecount = ctx->clip_stack[lvl].edge_count;
        uint8_t  rule   = ctx->clip_stack[lvl].fill_rule;

        svg_render_crossing_t *cr = ctx->crossings;
        size_t nc = 0u;
        for (uint16_t k = 0; k < ecount; ++k) {
            const svg_render_edge_t *e = &ctx->clip_edges[estart + k];
            if (sy < e->y0 || sy >= e->y1) continue;
            if (nc < SVG_RENDER_MAX_CROSSINGS) {
                cr[nc].x = e->x0 + (sy - e->y0) * e->dxdy;
                cr[nc].dir = e->dir;
                nc++;
            }
        }
        if (nc < 2u) {
            memset(ctx->clip_row + cx0, 0, (size_t)(cx1 - cx0));
            return ctx->clip_row;
        }
        for (size_t i = 1; i < nc; ++i) {
            svg_render_crossing_t key = cr[i];
            size_t j = i;
            while (j > 0 && cr[j - 1].x > key.x) {
                cr[j] = cr[j - 1];
                j--;
            }
            cr[j] = key;
        }

        int32_t cur_x = cx0;
        int32_t winding = 0;
        for (size_t i = 0; i + 1 < nc; ++i) {
            winding += (int32_t)cr[i].dir;
            bool inside = (rule == IR_FILL_EVENODD) ? (((i + 1) & 1u) != 0u) : (winding != 0);
            if (!inside) continue;
            int32_t s0 = ceil_i32(cr[i].x - 0.5f);
            int32_t s1 = floor_i32(cr[i + 1].x - 0.5f) + 1;
            if (s0 < cx0) s0 = cx0;
            if (s1 > cx1) s1 = cx1;
            if (s0 >= s1) continue;
            if (cur_x < s0) {
                memset(ctx->clip_row + cur_x, 0, (size_t)(s0 - cur_x));
            }
            if (s1 > cur_x) cur_x = s1;
        }
        if (cur_x < cx1) {
            memset(ctx->clip_row + cur_x, 0, (size_t)(cx1 - cur_x));
        }
    }
    return ctx->clip_row;
}

/* Issue #21 + 放射グラデーション: linear/radialGradient 用状態・LUT・スパン描画 (単色パス 0 オーバーヘッド) */
typedef struct {
    bool     active;
    bool     is_radial;
    bool     linear_rgb;             /* color-interpolation="linearRGB" */
    uint8_t  spread;
    q16_16_t x0, y0, x1, y1;         /* linear: (x0,y0)-(x1,y1), radial: (cx,cy)-(fx,fy) */
    q16_16_t ax, ay, bx, by;         /* radial: 単位円基底ベクトル 2 本 */
    uint8_t  stop_count;
    float    stop_off[IR_MAX_GRAD_STOPS];
    uint32_t stop_rgba[IR_MAX_GRAD_STOPS];
} fill_grad_t;

typedef struct screen_grad {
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
    const svg_mix_t *mix;    /* NULL = ディザなし */
    const svg_render_grad_lut_t *stops;
    bool            tiny;    /* 8 画素のうちに半径の半分以上進む: 画素ごとに解く */
} screen_grad_t;

/* 色に不透明度 sa を掛ける (桁は svg_mix_t の説明のとおり) */
static inline void grad_mix(uint32_t rgba, uint32_t sa, svg_mix_t out) {
    uint32_t w = (sa + (sa >> 7)) & ~1u;
    out[0] = (uint16_t)((256u - w) >> 1);
    out[1] = (uint16_t)((rgba >> 24) * 31u * 8u * w / 255u);
    out[2] = (uint16_t)(((rgba >> 16) & 0xFFu) * 63u * w / (8u * 255u));
    out[3] = (uint16_t)(((rgba >> 8) & 0xFFu) * 31u * w / (2u * 255u));
}

/* 2 色を光の強さで混ぜた、画面の値。途中が暗く濁らない。k0, k1 は両端の光の強さ (R, G, B) */
static uint32_t mix_linear(const float *k0, const float *k1, float u) {
    uint32_t rgb = 0u;
    for (uint32_t c = 0u; c < 3u; ++c) {
        const float l = k0[c] + (k1[c] - k0[c]) * u;
        float e = l * 12.92f;
        if (l > 0.0031308f) { /* 1.055 * l^(1/2.4) - 0.055 を平方根だけで (ずれは 0.5/255 未満) */
            const float a = sqrtf(l), b = sqrtf(a), d = sqrtf(b);
            e = 0.662002687f * a + 0.684122060f * b - 0.323583601f * d - 0.0225411470f * l;
        }
        e = (e < 0.0f) ? 0.0f : (e > 1.0f) ? 1.0f : e;
        rgb |= (uint32_t)(e * 255.0f + 0.5f) << (24u - c * 8u);
    }
    return rgb;
}

/* 直線で結んでも 4/255 を超えてずれない、番号の差。曲がり方が場所で違う表のために、実際に比べる */
static uint8_t straight_run(const uint32_t *rgba) {
    for (uint32_t w = 48u; w >= 4u; w /= 2u) {
        bool good = true;
        for (uint32_t i = 0u; good && i + w < 256u; ++i) {
            const uint32_t c[3] = { rgba[i], rgba[i + w / 2u], rgba[i + w] };
            for (uint32_t k = 0u; k < 32u; k += 8u) {
                int32_t v[3];
                for (uint32_t j = 0u; j < 3u; ++j) v[j] = (int32_t)(((k ? (c[j] >> k) & 0xFFu : 255u) * (c[j] & 0xFFu)) / 255u);
                const int32_t d = v[1] * 2 - v[0] - v[2];
                if (d > 8 || d < -8) good = false;
            }
        }
        if (good) return (uint8_t)w;
    }
    return 0u;
}

static void fill_grad_lut(svg_render_grad_lut_t *lut, const fill_grad_t *fg, uint8_t opacity_u8, bool swap, bool dither) {
    lut->stop_count = fg->stop_count;
    lut->opacity = opacity_u8;
    lut->swap = swap;
    lut->dither = dither;
    lut->linear_rgb = fg->linear_rgb;
    float light[2][3] = { { 0.0f } };
    memcpy(lut->stop_off, fg->stop_off, fg->stop_count * sizeof(float));
    memcpy(lut->stop_rgba, fg->stop_rgba, fg->stop_count * sizeof(uint32_t));
    bool all_opaque = (opacity_u8 == 255u);
    uint8_t n = fg->stop_count;
    uint8_t si = 0u;
    float inv = 0.0f; /* 区間 si の長さの逆数。0 = まだ */
    for (uint32_t i = 0; i < 256u; ++i) {
        float t = (float)i * (1.0f / 255.0f);
        uint32_t rgba;
        if (t <= fg->stop_off[0]) {
            rgba = fg->stop_rgba[0];
        } else if (t >= fg->stop_off[n - 1u]) {
            rgba = fg->stop_rgba[n - 1u];
        } else {
            while (si + 1u < n && t > fg->stop_off[si + 1u]) {
                si++;
                inv = 0.0f;
            }
            const float o0 = fg->stop_off[si];
            if (inv == 0.0f) {
                inv = 65536.0f / ((fg->stop_off[si + 1u] > o0 + 1e-7f) ? fg->stop_off[si + 1u] - o0 : 1e-7f);
                for (uint32_t k = 0u; fg->linear_rgb && k < 6u; ++k) {
                    light[k / 3u][k % 3u] = (float)svg_fx_to_linear((uint8_t)(fg->stop_rgba[si + k / 3u] >> (24u - (k % 3u) * 8u))) * (1.0f / 32767.0f);
                }
            }
            int32_t u = (int32_t)((t - o0) * inv + 0.5f);
            u = (u < 0) ? 0 : (u > 65536) ? 65536 : u;
            const uint32_t c0 = fg->stop_rgba[si], c1 = fg->stop_rgba[si + 1u];
            rgba = 0u;
            for (uint32_t sh = 0u; sh < 32u; sh += 8u) {
                const int32_t a = (int32_t)((c0 >> sh) & 0xFFu), b = (int32_t)((c1 >> sh) & 0xFFu);
                rgba |= (uint32_t)(((a << 16) + (b - a) * u + 0x8000) >> 16) << sh;
            }
            if (fg->linear_rgb) rgba = (rgba & 0xFFu) | mix_linear(light[0], light[1], (float)u * (1.0f / 65536.0f));
        }
        if (opacity_u8 < 255u) {
            uint32_t ga = div255_exact((rgba & 0xFFu) * (uint32_t)opacity_u8 + 127u);
            rgba = (rgba & 0xFFFFFF00u) | ga;
        }
        lut->rgba[i] = rgba;
        if ((rgba & 0xFFu) != 255u) all_opaque = false;
        if (dither) {
            grad_mix(rgba, rgba & 0xFFu, lut->out.mix[i]);
            continue;
        }
        uint16_t c565 = (uint16_t)((((rgba >> 24) & 0xF8u) << 8) |
                                   (((rgba >> 16) & 0xFCu) << 3) |
                                   (((rgba >> 8)  & 0xFFu) >> 3));
        lut->out.c565[i] = swap ? (uint16_t)((c565 >> 8) | (c565 << 8)) : c565;
    }
    lut->all_opaque = all_opaque;
    /* 8 画素をまとめて直線で結んでよい、番号の差の上限。ずれが 4/255 を超えないようにする。
     * wide: 色の区間の中 (色と濃さが両方変わると曲がる)、reach: 区間の境目をまたぐとき */
    float wide = 48.0f, bend = 0.0f;
    float before[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    for (uint32_t i = 0; i < n; ++i) {
        lut->stop_at[i] = (uint8_t)(fminf(fmaxf(fg->stop_off[i], 0.0f), 1.0f) * 255.0f + 0.5f);
        float slope[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        if (i + 1u < n) {
            const uint32_t c0 = fg->stop_rgba[i], c1 = fg->stop_rgba[i + 1u];
            float len = (fg->stop_off[i + 1u] - fg->stop_off[i]) * 255.0f;
            if (len < 1.0f) len = 1.0f;
            const float a0 = (float)(c0 & 0xFFu) * (1.0f / 255.0f), a1 = (float)(c1 & 0xFFu) * (1.0f / 255.0f);
            float most = 0.0f;
            for (uint32_t k = 0; k < 4u; ++k) {
                const float v0 = k ? (float)((c0 >> (k * 8u)) & 0xFFu) : 255.0f;
                const float v1 = k ? (float)((c1 >> (k * 8u)) & 0xFFu) : 255.0f;
                slope[k] = (v1 * a1 - v0 * a0) / len;
                if (fabsf(v1 - v0) > most) most = fabsf(v1 - v0);
            }
            const float curve = fabsf(a1 - a0) * most;
            if (curve * wide * wide > 16.0f * len * len) wide = len * 4.0f / sqrtf(curve);
        }
        for (uint32_t k = 0; k < 4u; ++k) {
            if (fabsf(slope[k] - before[k]) > bend) bend = fabsf(slope[k] - before[k]);
            before[k] = slope[k];
        }
    }
    lut->wide = (uint8_t)wide;
    lut->reach = (bend * wide > 16.0f) ? (uint8_t)(16.0f / bend) : (uint8_t)wide;
    if (fg->linear_rgb) lut->wide = lut->reach = straight_run(lut->rgba);
}

static void build_screen_grad(
    svg_render_scratch_t *ctx,
    const fill_grad_t *fg,
    const ir_matrix2d_t *m,
    const viewport_xform_t *vp,
    uint8_t opacity_u8,
    bool swap,
    screen_grad_t *out
) {
    memset(out, 0, sizeof(*out));
    out->is_radial = fg->is_radial;
    out->spread = fg->spread;

    if (!fg->is_radial) {
        float sx0, sy0, sx1, sy1;
        transform_to_screen(m, vp, fg->x0, fg->y0, &sx0, &sy0);
        transform_to_screen(m, vp, fg->x1, fg->y1, &sx1, &sy1);
        float dx = sx1 - sx0;
        float dy = sy1 - sy0;
        float len_sq = dx * dx + dy * dy;
        out->x0 = sx0;
        out->y0 = sy0;
        if (len_sq < 1e-8f) {
            out->degenerate = true;
        } else {
            float inv = 1.0f / len_sq;
            out->dx_norm = dx * inv;
            out->dy_norm = dy * inv;
        }
    } else {
        float scx, scy, sfx, sfy, spx, spy, sqx, sqy;
        transform_to_screen(m, vp, fg->x0, fg->y0, &scx, &scy);
        transform_to_screen(m, vp, fg->x1, fg->y1, &sfx, &sfy);
        transform_to_screen(m, vp, q16_add(fg->x0, fg->ax), q16_add(fg->y0, fg->ay), &spx, &spy);
        transform_to_screen(m, vp, q16_add(fg->x0, fg->bx), q16_add(fg->y0, fg->by), &sqx, &sqy);
        float a00 = spx - scx, a10 = spy - scy;
        float a01 = sqx - scx, a11 = sqy - scy;
        float det = a00 * a11 - a01 * a10;
        out->x0 = scx;
        out->y0 = scy;
        if (fabsf(det) < 1e-8f) {
            out->degenerate = true;
        } else {
            float idet = 1.0f / det;
            out->im00 =  a11 * idet;
            out->im01 = -a01 * idet;
            out->im10 = -a10 * idet;
            out->im11 =  a00 * idet;
            float dfx = sfx - scx, dfy = sfy - scy;
            float fu = out->im00 * dfx + out->im01 * dfy;
            float fv = out->im10 * dfx + out->im11 * dfy;
            float f2 = fu * fu + fv * fv;
            if (f2 >= 0.998f) {
                float s = 0.999f / sqrtf(f2);
                fu *= s;
                fv *= s;
                f2 = fu * fu + fv * fv;
            }
            out->fu = fu;
            out->fv = fv;
            out->neg_c = 1.0f - f2;
            out->inv_neg_c = 1.0f / out->neg_c;
            out->tiny = out->im00 * out->im00 + out->im10 * out->im10 > 1.0f / 256.0f;
            out->is_concentric = (fabsf(fu) < 1e-6f && fabsf(fv) < 1e-6f);
        }
    }
    if (!fg->is_radial && !out->degenerate && fabsf(out->dx_norm) < 1e-6f) {
        out->is_vertical = true;
    }

    /* 同じ色の表が残っていれば使う。なければ、いちばん長く使っていない所に作る */
    svg_render_grad_lut_t *lut = &ctx->grad_luts[0];
    for (size_t i = 0u; i < SVG_RENDER_GRAD_LUTS; ++i) {
        svg_render_grad_lut_t *e = &ctx->grad_luts[i];
        if (e->used != 0u && e->stop_count == fg->stop_count && e->opacity == opacity_u8 &&
            e->swap == swap && e->dither == ctx->dither && e->linear_rgb == fg->linear_rgb &&
            memcmp(e->stop_off, fg->stop_off, fg->stop_count * sizeof(float)) == 0 &&
            memcmp(e->stop_rgba, fg->stop_rgba, fg->stop_count * sizeof(uint32_t)) == 0) {
            lut = e;
            break;
        }
        if (e->used < lut->used) lut = e;
        if (i + 1u == SVG_RENDER_GRAD_LUTS) {
            fill_grad_lut(lut, fg, opacity_u8, swap, ctx->dither);
        }
    }
    lut->used = ++ctx->grad_lut_clock;
    out->all_opaque = lut->all_opaque;
    out->lut = lut->rgba;
    out->lut565 = lut->out.c565;
    out->mix = lut->dither ? (const svg_mix_t *)lut->out.mix : NULL;
    out->stops = lut;
}

static inline float apply_grad_spread(float t, uint8_t spread) {
    if (spread == IR_GRAD_SPREAD_REPEAT) {
        t -= floorf(t);
    } else if (spread == IR_GRAD_SPREAD_REFLECT) {
        t -= 2.0f * floorf(t * 0.5f);
        if (t > 1.0f) t = 2.0f - t;
    }
    if (t <= 0.0f) return 0.0f;
    if (t >= 1.0f) return 1.0f;
    return t;
}

static inline float eval_radial_t(const screen_grad_t *sg, float u, float v) {
    if (sg->is_concentric) {
        float a = u * u + v * v;
        /* 1 で止めると、終わりをまたぐ 8 画素の傾きが緩くなってしまう。遠ければ何でもよい */
        if (sg->spread == IR_GRAD_SPREAD_PAD && a >= 4.0f) return 2.0f;
        return sqrtf(a);
    }
    float du = u - sg->fu;
    float dv = v - sg->fv;
    float a = du * du + dv * dv;
    float b = sg->fu * du + sg->fv * dv;
    float disc = b * b + a * sg->neg_c;
    if (disc < 0.0f) disc = 0.0f;
    return (b + sqrtf(disc)) * sg->inv_neg_c;
}

static inline void write_grad_idx_pixel(
    uint16_t *row,
    int32_t x,
    uint32_t idx,
    uint8_t cov8,
    const screen_grad_t *sg,
    bool swap,
    const uint8_t *mm
) {
    uint32_t rgba = sg->lut[idx];
    uint32_t sa = rgba & 0xFFu;
    uint32_t eff = (cov8 == 255u) ? sa : div255_exact(sa * (uint32_t)cov8 + 127u);
    if (mm) eff = div255_exact(eff * (uint32_t)mm[x] + 127u);
    uint8_t eff_a = (uint8_t)eff;
    if (eff_a == 255u) {
        row[x] = sg->lut565[idx];
    } else if (eff_a > 0u) {
        row[x] = blend_pixel(row[x], (rgba & 0xFFFFFF00u) | (uint32_t)eff_a, swap);
    }
}

typedef enum { GRAD_SAME, GRAD_LINE, GRAD_EACH } grad_block_t;

/* x から 8 画素の LUT 番号。8 画素の両端だけ厳密に解き、間は直線でつなぐ。
 * GRAD_SAME: 8 画素とも out[0]。GRAD_LINE: line[0] から line[1] ずつ進めた値の上位 16 bit。GRAD_EACH: out[0..7] */
static inline grad_block_t grad_block_indices(
    const screen_grad_t *sg, int32_t x, int32_t y, uint8_t *out, int32_t line_q[2]
) {
    float px = (float)x + 0.5f - sg->x0;
    float py = (float)y + 0.5f - sg->y0;
    if (sg->degenerate) {
        out[0] = 255u;
        return GRAD_SAME;
    }
    const bool pad = sg->spread == IR_GRAD_SPREAD_PAD;
    float t0, t1, u = 0.0f, v = 0.0f;
    bool line = true;
    if (!sg->is_radial) {
        t0 = px * sg->dx_norm + py * sg->dy_norm;
        t1 = t0 + 7.0f * sg->dx_norm;
        if (pad && t0 <= 0.0f && t1 <= 0.0f) {
            out[0] = 0u;
            return GRAD_SAME;
        }
    } else {
        u = sg->im00 * px + sg->im01 * py;
        v = sg->im10 * px + sg->im11 * py;
        t0 = eval_radial_t(sg, u, v);
        t1 = eval_radial_t(sg, u + sg->im00 * 7.0f, v + sg->im10 * 7.0f);
        line = !sg->tiny && t0 > 0.15f && t1 > 0.15f && fabsf(t1 - t0) < 0.25f && (pad || floorf(t0) == floorf(t1));
    }
    if (pad && !sg->tiny && t0 >= 1.0f && t1 >= 1.0f) {
        out[0] = 255u;
        return GRAD_SAME;
    }
    if (!pad) {
        float base = 2.0f * floorf(t0 * 0.5f);
        t0 -= base;
        t1 -= base;
    }
    if (!line || fabsf(t0) > 64.0f || fabsf(t1 - t0) > 2.0f) {
        for (int32_t i = 0; i < 8; ++i, u += sg->im00, v += sg->im10) {
            float t = sg->is_radial ? eval_radial_t(sg, u, v) : t0 + (float)i * sg->dx_norm;
            out[i] = (uint8_t)(apply_grad_spread(t, sg->spread) * 255.0f + 0.5f);
        }
        return GRAD_EACH;
    }
    /* 番号に端数 16 bit を付けた整数で進める */
    const int32_t one = 255 << 16;
    int32_t q = (int32_t)(t0 * (float)one) + 0x8000;
    const int32_t dq = (int32_t)((t1 - t0) * ((float)one / 7.0f));
    if (pad) {
        if (t0 >= 0.0f && t0 <= 1.0f && t1 >= 0.0f && t1 <= 1.0f) {
            line_q[0] = q;
            line_q[1] = dq;
            return GRAD_LINE;
        }
        for (int32_t i = 0; i < 8; ++i, q += dq) {
            int32_t n = q >> 16;
            out[i] = (uint8_t)((n < 0) ? 0 : (n > 255) ? 255 : n);
        }
        return GRAD_EACH;
    }
    q -= 0x8000;
    for (int32_t i = 0; i < 8; ++i, q += dq) {
        int32_t m = (q < 0) ? q + 2 * one : (q >= 2 * one) ? q - 2 * one : q;
        if (sg->spread == IR_GRAD_SPREAD_REFLECT) {
            if (m > one) m = 2 * one - m;
        } else if (m >= one) {
            m -= one;
        }
        out[i] = (uint8_t)((m + 0x8000) >> 16);
    }
    return GRAD_EACH;
}

/* 8 画素の左端 (x) での位置。x は 8 の倍数なので、どこから描き始めても同じ値になる */
static inline float grad_block_t0(const screen_grad_t *sg, int32_t x, float py) {
    const float px = (float)x + 0.5f - sg->x0;
    if (!sg->is_radial) return px * sg->dx_norm + py * sg->dy_norm;
    return eval_radial_t(sg, sg->im00 * px + sg->im01 * py, sg->im10 * px + sg->im11 * py);
}

/* 色の決まった区画 blocks 個を塗る。x0..x1 からはみ出す両端は、写しの上で計算して要る所だけ戻す */
static void fill_grad_blocks(
    uint16_t *row, int32_t bx, size_t blocks, const uint16_t *const *ends,
    int32_t x0, int32_t x1, int32_t y, bool opaque, bool swap
) {
    while (blocks > 0u) {
        if (!swap && bx >= x0 && bx + 7 <= x1) {
            size_t n = (size_t)(x1 + 1 - bx) >> 3;
            if (n > blocks) n = blocks;
            svg_pie_mix_line(row + bx, n, ends, (uint32_t)y, opaque);
            bx += (int32_t)(n << 3);
            ends += n;
            blocks -= n;
            continue;
        }
        uint16_t SVG_PIE_ALIGN16 tmp[8] = { 0 };
        const int32_t s = (bx < x0) ? x0 - bx : 0;
        const int32_t e = (bx + 7 > x1) ? x1 - bx : 7;
        for (int32_t i = s; i <= e; ++i) tmp[i] = swap ? bswap16(row[bx + i]) : row[bx + i];
        svg_pie_mix_line(tmp, 1u, ends, (uint32_t)y, opaque);
        for (int32_t i = s; i <= e; ++i) row[bx + i] = swap ? bswap16(tmp[i]) : tmp[i];
        bx += 8;
        ends++;
        blocks--;
    }
}

static inline void grad_put(uint16_t *px, const svg_mix_t mix, int32_t x, int32_t y, bool swap) {
    uint16_t c = svg_pie_mix_pixel(swap ? bswap16(*px) : *px, mix, (uint32_t)x, (uint32_t)y);
    *px = swap ? bswap16(c) : c;
}

/* 覆い・マスク・切り抜きのない 1 行 (pad)。8 画素の両端だけ解き、間の色は直線でつなぐ */
/* 番号 i0 から i1 までを直線で結んでよいか。番号は 0..255 に収める前のもの (端で止まる所も折れ目になる) */
static inline int32_t grad_index_clamp(int32_t i) {
    return (i < 0) ? 0 : (i > 255) ? 255 : i;
}

static inline int32_t grad_index(float t) {
    return (t <= -4.0f) ? -1020 : (t >= 4.0f) ? 1020 : (int32_t)(t * 255.0f + 1024.5f) - 1024;
}

static inline bool grad_line_ok(const svg_render_grad_lut_t *lut, int32_t i0, int32_t i1) {
    const int32_t lo = (i0 < i1) ? i0 : i1, hi = (i0 < i1) ? i1 : i0;
    if (hi - lo <= (int32_t)lut->reach) return true;
    if (hi - lo > (int32_t)lut->wide) return false;
    for (uint32_t k = 0; k < lut->stop_count; ++k) {
        if ((int32_t)lut->stop_at[k] > lo && (int32_t)lut->stop_at[k] < hi) return false;
    }
    return true;
}

static void fill_grad_run(
    uint16_t *row, int32_t x0, int32_t x1, int32_t y, const screen_grad_t *sg, bool swap
) {
    const float py = (float)y + 0.5f - sg->y0;
    if (sg->degenerate || sg->is_vertical) {
        const float t = sg->degenerate ? 1.0f : py * sg->dy_norm;
        const uint32_t idx = (uint32_t)(apply_grad_spread(t, IR_GRAD_SPREAD_PAD) * 255.0f + 0.5f);
        if (sg->mix[idx][0] == 128u) return;
        if (swap) {
            for (int32_t x = x0; x <= x1; ++x) grad_put(&row[x], sg->mix[idx], x, y, true);
            return;
        }
        svg_mix_flat_t f;
        svg_pie_mix_flat_set(&f, sg->mix[idx], (uint32_t)y, true);
        svg_pie_mix_flat(row, x0, x1 + 1, &f);
        return;
    }
    const uint16_t *ends[33];
    size_t n = 0u;
    int32_t from = 0;
    const int32_t first = x0 & ~7;
    if (!sg->is_radial) {
        /* 番号に端数 12 bit を付けた整数で、8 画素ずつ進める。行の左端から数えるので、塗り始めの場所によらない */
        const float q0 = grad_block_t0(sg, 0, py) * (255.0f * 4096.0f) + 2048.0f;
        const float dq = sg->dx_norm * (8.0f * 255.0f * 4096.0f);
        if (fabsf(q0) < 5e8f && fabsf(dq) < 5e6f) {
            const int32_t step = (int32_t)dq;
            int32_t q = (int32_t)q0 + (first >> 3) * step;
            int32_t raw0 = q >> 12, i0 = grad_index_clamp(raw0);
            for (int32_t bx = first; bx <= x1; bx += 8) {
                q += step;
                const int32_t raw1 = q >> 12, i1 = grad_index_clamp(raw1);
                const bool ok = i0 == i1 || grad_line_ok(sg->stops, raw0, raw1);
                if (n == 32u || (n > 0u && (!ok || (i0 == i1 && sg->mix[i0][0] == 128u)))) {
                    fill_grad_blocks(row, from, n, ends, x0, x1, y, sg->all_opaque, swap);
                    n = 0u;
                }
                if (!ok) {
                    const int32_t e = (bx + 7 > x1) ? x1 - bx : 7;
                    for (int32_t i = (bx < x0) ? x0 - bx : 0; i <= e; ++i) {
                        int32_t k = (q - step + (i * step >> 3)) >> 12;
                        k = (k < 0) ? 0 : (k > 255) ? 255 : k;
                        grad_put(&row[bx + i], sg->mix[k], i, y, swap);
                    }
                } else if (n > 0u || i0 != i1 || sg->mix[i0][0] != 128u) {
                    if (n == 0u) {
                        from = bx;
                        ends[0] = sg->mix[i0];
                    }
                    ends[++n] = sg->mix[i1];
                }
                i0 = i1;
                raw0 = raw1;
            }
            if (n > 0u) fill_grad_blocks(row, from, n, ends, x0, x1, y, sg->all_opaque, swap);
            return;
        }
    }
    float t1 = grad_block_t0(sg, first, py);
    int32_t raw1 = grad_index(t1), i1 = grad_index_clamp(raw1);
    for (int32_t bx = first; bx <= x1; bx += 8) {
        const float t0 = t1;
        const int32_t i0 = i1, raw0 = raw1;
        t1 = grad_block_t0(sg, bx + 8, py);
        raw1 = grad_index(t1);
        i1 = grad_index_clamp(raw1);
        const bool same = i0 == i1 && (i0 == 0 || i0 == 255) && !sg->tiny;
        const bool skip = same && sg->mix[i0][0] == 128u;
        const bool line = same || (!sg->tiny && grad_line_ok(sg->stops, raw0, raw1) &&
                                   (!sg->is_radial || (t0 > 0.15f && t1 > 0.15f)));
        if (line && !skip) {
            if (n == 0u) {
                from = bx;
                ends[0] = sg->mix[i0];
            }
            ends[++n] = sg->mix[i1];
            if (n < 32u) continue;
        }
        if (n > 0u) {
            fill_grad_blocks(row, from, n, ends, x0, x1, y, sg->all_opaque, swap);
            n = 0u;
        }
        if (line) continue;
        uint8_t idx[8];
        int32_t q[2];
        const grad_block_t kind = grad_block_indices(sg, bx, y, idx, q);
        const int32_t e = (bx + 7 > x1) ? x1 - bx : 7;
        for (int32_t i = (bx < x0) ? x0 - bx : 0; i <= e; ++i) {
            const uint32_t k = (kind == GRAD_LINE) ? (uint32_t)(q[0] + i * q[1]) >> 16 : idx[(kind == GRAD_SAME) ? 0 : i];
            grad_put(&row[bx + i], sg->mix[k], i, y, swap);
        }
    }
    if (n > 0u) fill_grad_blocks(row, from, n, ends, x0, x1, y, sg->all_opaque, swap);
}

/* cm の [x, end) で、値 v (0 か 255) がどこまで続くか */
static int32_t clip_run(const uint8_t *cm, int32_t x, int32_t end, uint8_t v) {
    const uint32_t v4 = v * 0x01010101u;
    while (x < end && cm[x] == v) {
        if (((uintptr_t)(cm + x) & 3u) == 0u) {
            uint32_t q;
            while (x + 4 <= end && (memcpy(&q, __builtin_assume_aligned(cm + x, 4), 4), q == v4)) x += 4;
            if (x >= end || cm[x] != v) break;
        }
        x++;
    }
    return x;
}

/* 輪郭の 1 画素。何度も通るので、呼び出しにしない */
static SVG_FX_INLINE void fill_grad_pixel(uint16_t *row, int32_t x, int32_t y, uint32_t sa, const screen_grad_t *sg, bool swap) {
    const float t = sg->degenerate ? 1.0f : grad_block_t0(sg, x, (float)y + 0.5f - sg->y0);
    const uint32_t rgba = sg->lut[(uint32_t)(apply_grad_spread(t, sg->spread) * 255.0f + 0.5f)];
    sa = div255_exact((rgba & 0xFFu) * sa + 127u);
    if (sa == 0u) return;
    svg_mix_t mix;
    grad_mix(rgba, sa, mix);
    grad_put(&row[x], mix, x, y, swap);
}

/* ディザつきの 1 行。8 の倍数の x で区切るので、帯・部分描画でも同じ番号になる */
static void fill_grad_span_dither(
    uint16_t *row, int32_t x0, int32_t x1, int32_t y, uint8_t cov8,
    const screen_grad_t *sg, bool swap, const uint8_t *cm, const uint8_t *mm
) {
    const bool plain = cov8 == 255u && !mm;
    if (plain && sg->spread == IR_GRAD_SPREAD_PAD) {
        if (!cm) {
            fill_grad_run(row, x0, x1, y, sg, swap);
            return;
        }
        for (int32_t s, e = x0; (s = clip_run(cm, e, x1 + 1, 0u)) <= x1;) {
            e = clip_run(cm, s, x1 + 1, 0xFFu);
            fill_grad_run(row, s, e - 1, y, sg, swap);
        }
        return;
    }
    for (int32_t bx = x0 & ~7; bx <= x1; bx += 8) {
        uint8_t idx[8];
        int32_t line[2];
        const grad_block_t kind = grad_block_indices(sg, bx, y, idx, line);
        if (kind == GRAD_SAME && (sg->lut[idx[0]] & 0xFFu) == 0u) continue;
        if (kind == GRAD_LINE) {
            int32_t q = line[0];
            for (int32_t i = 0; i < 8; ++i, q += line[1]) idx[i] = (uint8_t)(q >> 16);
        } else if (kind == GRAD_SAME) {
            memset(idx + 1, idx[0], 7u);
        }
        const int32_t e = (bx + 7 > x1) ? x1 - bx : 7;
        for (int32_t i = (bx < x0) ? x0 - bx : 0; i <= e; ++i) {
            const int32_t x = bx + i;
            if (cm && !cm[x]) continue;
            if (plain) {
                grad_put(&row[x], sg->mix[idx[i]], x, y, swap);
                continue;
            }
            const uint32_t rgba = sg->lut[idx[i]];
            uint32_t sa = rgba & 0xFFu;
            if (cov8 != 255u) sa = div255_exact(sa * (uint32_t)cov8 + 127u);
            if (mm) sa = div255_exact(sa * (uint32_t)mm[x] + 127u);
            if (sa == 0u) continue;
            svg_mix_t mix;
            grad_mix(rgba, sa, mix);
            grad_put(&row[x], mix, x, y, swap);
        }
    }
}

static void fill_grad_span(
    uint16_t *row,
    int32_t x0,
    int32_t x1,
    int32_t y,
    uint8_t cov8,
    const screen_grad_t *sg,
    bool swap,
    const uint8_t *cm,
    const uint8_t *mm
) {
    if (x0 > x1 || cov8 == 0u) return;
    if (sg->mix) {
        fill_grad_span_dither(row, x0, x1, y, cov8, sg, swap, cm, mm);
        return;
    }
    /* Issue #55: 垂直 linearGradient (dx_norm == 0) は 1行 = 1定数色 */
    if ((!sg->is_radial && sg->is_vertical) || sg->degenerate) {
        float t = sg->degenerate ? 1.0f : (((float)y + 0.5f - sg->y0) * sg->dy_norm);
        float tc = apply_grad_spread(t, sg->spread);
        uint32_t idx = (uint32_t)(tc * 255.0f + 0.5f);
        uint32_t rgba = sg->lut[idx];
        uint32_t sa = rgba & 0xFFu;
        uint32_t eff = (cov8 == 255u) ? sa : div255_exact(sa * (uint32_t)cov8 + 127u);
        if (eff == 0u) return;
        uint16_t c565 = sg->lut565[idx];
        if (!mm && eff == 255u) {
            if (!cm) {
                svg_pie_fill_u16(row + x0, (size_t)(x1 - x0 + 1), c565);
            } else {
                int32_t cx = x0;
                while (cx <= x1) {
                    while (cx <= x1 && !cm[cx]) cx++;
                    int32_t cs = cx;
                    while (cx <= x1 && cm[cx]) cx++;
                    if (cx > cs) svg_pie_fill_u16(row + cs, (size_t)(cx - cs), c565);
                }
            }
            return;
        }
        uint32_t rgb_only = rgba & 0xFFFFFF00u;
        for (int32_t x = x0; x <= x1; ++x) {
            if (cm && !cm[x]) continue;
            uint32_t px_eff = mm ? div255_exact(eff * (uint32_t)mm[x] + 127u) : eff;
            uint8_t eff_a = (uint8_t)px_eff;
            if (eff_a == 255u) row[x] = c565;
            else if (eff_a > 0u) row[x] = blend_pixel(row[x], rgb_only | (uint32_t)eff_a, swap);
        }
        return;
    }
    /* 8 の倍数の x で区切るので、どこから描き始めても同じ番号になる */
    const bool copy = sg->all_opaque && cov8 == 255u && !mm;
    for (int32_t bx = x0 & ~7; bx <= x1; bx += 8) {
        uint8_t idx[8];
        int32_t line[2];
        const grad_block_t kind = grad_block_indices(sg, bx, y, idx, line);
        if (kind == GRAD_LINE) {
            int32_t q = line[0];
            for (int32_t i = 0; i < 8; ++i, q += line[1]) idx[i] = (uint8_t)(q >> 16);
        } else if (kind == GRAD_SAME) {
            memset(idx + 1, idx[0], 7u);
        }
        const int32_t e = (bx + 7 > x1) ? x1 - bx : 7;
        for (int32_t i = (bx < x0) ? x0 - bx : 0; i <= e; ++i) {
            if (cm && !cm[bx + i]) continue;
            if (copy) row[bx + i] = sg->lut565[idx[i]];
            else write_grad_idx_pixel(row, bx + i, idx[i], cov8, sg, swap, mm);
        }
    }
}

/* いちばん下の 1 の位置。命令がないチップでは、ライブラリの関数より短い掛け算の形を使う */
static inline int32_t low_bit(uint32_t v) {
#if defined(__riscv) && !defined(__riscv_zbb)
    static const uint8_t k_pos[32] = { 0,  1,  28, 2,  29, 14, 24, 3,  30, 22, 20, 15, 25, 17, 4,  8,
                                       31, 27, 13, 23, 21, 19, 16, 7,  26, 12, 18, 6,  11, 5,  10, 9 };
    return k_pos[((v & (0u - v)) * 0x077CB531u) >> 27];
#else
    return (int32_t)__builtin_ctz(v);
#endif
}

/* 半透明の単色。長ければ、下地の値ごとの答えを先に作っておき、掛け算をしない (結果は同じ) */
static void blend_solid_span(svg_render_scratch_t *ctx, uint16_t *dst, size_t n, uint32_t rgba, bool swap) {
#if defined(SVG_PIE_P4)
    if (!swap) {
        if ((rgba & 0xFFu) == 0u) return;
        svg_mix_flat_t *const flat = (svg_mix_flat_t *)(((uintptr_t)ctx->solid_mix_room + 15u) & ~(uintptr_t)15u);
        if (ctx->solid_key != rgba) {
            svg_mix_t mix;
            grad_mix(rgba, rgba & 0xFFu, mix);
            svg_pie_mix_flat_set(flat, mix, 0u, false);
            ctx->solid_key = rgba;
        }
        /* どの列も同じ値なので、境界に合わせて区切れば x は何でもよい */
        const int32_t x = (int32_t)(((uintptr_t)dst & 15u) >> 1);
        svg_pie_mix_flat(dst - x, x, x + (int32_t)n, flat);
        return;
    }
#elif !defined(CONFIG_IDF_TARGET_ESP32S3)
    if (!swap && (rgba & 0xFFu) != 0u && (ctx->solid_key == rgba || n >= 48u)) {
        if (ctx->solid_key != rgba) {
            for (uint32_t i = 0; i < 64u; ++i) {
                ctx->solid_g[i] = blend_rgb565_native((uint16_t)(i << 5), rgba) & 0x07E0u;
                if (i < 32u) {
                    uint16_t c = blend_rgb565_native((uint16_t)((i << 11) | i), rgba);
                    ctx->solid_r[i] = c & 0xF800u;
                    ctx->solid_b[i] = c & 0x001Fu;
                }
            }
            ctx->solid_key = rgba;
        }
        for (size_t i = 0; i < n; ++i) {
            uint32_t d = dst[i];
            dst[i] = (uint16_t)(ctx->solid_r[d >> 11] | ctx->solid_g[(d >> 5) & 63u] | ctx->solid_b[d & 31u]);
        }
        return;
    }
#endif
    (void)ctx;
    svg_pie_blend_const_rgb565(dst, n, rgba, swap);
}

/* 輪郭と輪郭のあいだ [x0, x1)。どの画素も同じ濃さ */
static void fill_aa_run(
    svg_render_scratch_t *ctx, uint16_t *row, int32_t x0, int32_t x1, int32_t y, uint32_t eff_a,
    uint32_t rgb_only, uint16_t solid565, const screen_grad_t *sg, bool swap, const uint8_t *cm, const uint8_t *mm
) {
    if (x0 >= x1) return;
    if (sg) {
        fill_grad_span(row, x0, x1 - 1, y, (uint8_t)eff_a, sg, swap, cm, mm);
        return;
    }
    if (mm && !cm) {
        svg_pie_blend_cover_rgb565(row + x0, mm + x0, (size_t)(x1 - x0), rgb_only, eff_a, swap);
        return;
    }
    if (mm) {
        for (int32_t x = x0; x < x1; ++x) {
            if (cm && !cm[x]) continue;
            const uint32_t ma = (eff_a == 255u) ? mm[x] : div255_exact(eff_a * (uint32_t)mm[x] + 127u);
            if (ma == 255u) row[x] = solid565;
            else if (ma > 0u) row[x] = blend_pixel(row[x], rgb_only | ma, swap);
        }
        return;
    }
    for (int32_t s = x0, e; s < x1; s = e) {
        e = x1;
        if (cm) {
            s = clip_run(cm, s, x1, 0u);
            if (s >= x1) break;
            e = clip_run(cm, s, x1, 0xFFu);
        }
        if (eff_a == 255u) svg_pie_fill_u16(row + s, (size_t)(e - s), solid565);
        else blend_solid_span(ctx, row + s, (size_t)(e - s), rgb_only | eff_a, swap);
    }
}

/* 輪郭の上の 1 画素。濃さ eff_a で塗る */
static SVG_FX_INLINE void fill_aa_pixel(uint16_t *row, int32_t c, int32_t y, uint32_t eff_a, uint32_t rgb_only, uint16_t solid565,
                                 const screen_grad_t *sg, bool swap, const uint8_t *cm, const uint8_t *mm) {
    if (eff_a == 0u || (cm && !cm[c])) return;
    if (sg && sg->mix && !mm && eff_a != 255u) {
        fill_grad_pixel(row, c, y, eff_a, sg, swap);
    } else if (sg) {
        fill_grad_span(row, c, c, y, (uint8_t)eff_a, sg, swap, NULL, mm);
    } else {
        const uint32_t fa = mm ? div255_exact(eff_a * (uint32_t)mm[c] + 127u) : eff_a;
        if (fa == 255u) {
            row[c] = solid565;
        } else if (fa > 0u) {
            row[c] = blend_pixel(row[c], rgb_only | fa, swap);
        }
    }
}

static inline uint32_t cover_of(int32_t acc, uint8_t fill_rule) {
    int32_t cov = (acc < 0) ? -acc : acc;
    if (fill_rule == IR_FILL_EVENODD) {
        cov &= 0x1FFFF;
        if (cov > 0x10000) cov = 0x20000 - cov;
    } else if (cov > 0x10000) {
        cov = 0x10000;
    }
    return ((uint32_t)cov * 255u + 0x8000u) >> 16;
}

/* 行 y の濃さの変わり目を書き出す。area と touched は 0 に戻る */
static void sink_row(shape_sink_t *o, int32_t y, int32_t *area, uint32_t *touched, int32_t first_word, int32_t last_word,
                     int32_t scan_end, uint8_t fill_rule) {
    if (y < o->y0 + o->row) { /* 同じ行をもう一度塗ることになった */
        o->too_many = true;
        return;
    }
    while (o->y0 + o->row <= y) o->row_at[o->row++] = o->n;
    int32_t acc = 0, at = 0;
    for (int32_t tw = first_word; tw <= last_word; ++tw) {
        uint32_t bits = touched[tw];
        touched[tw] = 0u;
        for (; bits != 0u; bits &= bits - 1u) {
            const int32_t c = (tw << 5) + low_bit(bits), add = area[c];
            if (add == 0) continue;
            area[c] = 0;
            if (c >= scan_end) continue;
            acc += add;
            for (; c - at >= 255 && o->n < o->cap; at += 255) o->cover[o->n++] = 255u << 8;
            if (o->n >= o->cap) {
                o->no_room = true;
                continue;
            }
            o->cover[o->n++] = (uint16_t)(((uint32_t)(c - at) << 8) | cover_of(acc, fill_rule));
            at = c;
        }
    }
}

static void rasterize_fill_aa(
    path_builder_t *pb,
    const render_target_t *rt,
    uint32_t fill_rgba,
    uint8_t fill_rule,
    const screen_grad_t *sg
) {
    svg_render_scratch_t *ctx = pb->ctx;
    int32_t y_start = floor_i32(pb->min_y);
    int32_t y_end   = ceil_i32(pb->max_y);
    if (y_start < (int32_t)rt->clip_y0) y_start = (int32_t)rt->clip_y0;
    if (y_end >= (int32_t)rt->clip_y1) y_end = (int32_t)rt->clip_y1 - 1;
    if (y_start > y_end) return;

    int32_t w = (int32_t)ctx->width;
    int32_t clip_x0 = (int32_t)rt->clip_x0;
    int32_t clip_x1 = (int32_t)rt->clip_x1;
    if (clip_x0 >= clip_x1) return;
    int32_t x_min = floor_i32(pb->min_x);
    int32_t x_max = ceil_i32(pb->max_x) + 1;
    if (x_min < 0) x_min = 0;
    if (x_max > w) x_max = w;
    if (x_max <= clip_x0 || x_min >= clip_x1) return;
    int32_t scan_end = (x_max < clip_x1) ? x_max : clip_x1;

    uint32_t base_a = sg ? 255u : (fill_rgba & 0xFFu);
    uint32_t rgb_only = fill_rgba & 0xFFFFFF00u;
    uint16_t solid565 = encode_pixel(rgba8888_to_rgb565(fill_rgba), rt->swap);
    int32_t *area = ctx->aa_row.area;
    float wf = (float)w;
    /* area は行の初めにいつも 0。書いた列を 1 bit ずつ覚え、そこだけ読んで 0 に戻す */
    uint32_t *touched = ctx->aa_touched;
    const int32_t first_word = ((x_min > 0) ? x_min - 1 : 0) >> 5, last_word = (x_max + 1) >> 5;
    memset(touched, 0, sizeof(ctx->aa_touched));
    memset(area + ((x_min > 0) ? x_min - 1 : 0), 0, (size_t)(x_max - x_min + ((x_min > 0) ? 3 : 2)) * sizeof(area[0]));

    uint16_t *active = ctx->active_edges;
    size_t n_active = 0u;

    for (int32_t y = y_start; y <= y_end; ++y) {
        float yf0 = (float)y;
        float yf1 = (float)(y + 1);

        const int32_t edge_row = (y - y_start) % (int32_t)SVG_RENDER_EDGE_ROWS;
        if (edge_row == 0) {
            edges_by_row(pb, y, false);
            n_active = 0u;
        }
        n_active = edges_enter(ctx, n_active, edge_row);
        if (n_active == 0u) continue;

        size_t w_idx = 0u;
        for (size_t k = 0u; k < n_active; ++k) {
            uint16_t idx = active[k];
            const svg_render_edge_t *e = &ctx->edges[idx];
            if (e->y1 <= yf0) continue;

            float cy0 = (e->y0 > yf0) ? e->y0 : yf0;
            float cy1 = (e->y1 < yf1) ? e->y1 : yf1;
            /* 高さは両端を先に整数にしてから引く。つながった辺の合計がちょうど 1 行になる */
            int32_t d = (int32_t)((cy1 - yf0) * 65536.0f) - (int32_t)((cy0 - yf0) * 65536.0f);
            if (d > 0) {
                float dxdy = e->dxdy;
                float xt = e->x0 + (cy0 - e->y0) * dxdy;
                float xb_raw = e->x0 + (cy1 - e->y0) * dxdy;
                float xa = (xt < xb_raw) ? xt : xb_raw;
                float xb = (xt < xb_raw) ? xb_raw : xt;
                if (e->dir < 0) d = -d;

                if (xb <= 0.0f) {
                    area[0] += d;
                    touched[0] |= 1u;
                } else if (xa < wf) {
                    if (xa < 0.0f) {
                        int32_t d_left = (int32_t)((float)d * ((0.0f - xa) / (xb - xa)));
                        area[0] += d_left;
                        touched[0] |= 1u;
                        d -= d_left;
                        xa = 0.0f;
                    }
                    if (xb > wf) {
                        d = (int32_t)((float)d * ((wf - xa) / (xb - xa)));
                        xb = wf;
                    }

                    /* Raph Levien font-rs / mu_ttf 方式: 台形面積を隣接ピクセルへ解析配分 */
                    int32_t ia = (int32_t)xa;
                    int32_t ib = (int32_t)xb;
                    if ((float)ib < xb) ib++;
                    const int32_t last = (ib <= ia + 1) ? ia + 1 : ib;
                    {
                        int32_t tw = ia >> 5;
                        uint32_t from = ~0u << (ia & 31);
                        for (; tw < last >> 5; ++tw, from = ~0u) touched[tw] |= from;
                        touched[tw] |= from & (~0u >> (31 - (last & 31)));
                    }
                    if (ib <= ia + 1) {
                        int32_t xm = (int32_t)((xa + xb) * 8192.0f) - (ia << 14); /* 中点、端数 14 bit */
                        int32_t right = (d * xm) >> 14;
                        area[ia]     += d - right;
                        area[ia + 1] += right;
                    } else {
                        float s = 1.0f / (xb - xa);
                        float df = (float)d;
                        float xaf = 1.0f - (xa - (float)ia);
                        float xbf = xb - (float)ib + 1.0f;
                        int32_t d0 = (int32_t)(df * 0.5f * s * xaf * xaf);
                        int32_t dm = (int32_t)(df * 0.5f * s * xbf * xbf);
                        area[ia] += d0;
                        area[ib] += dm;
                        d -= d0 + dm;
                        if (ib > ia + 2) {
                            int32_t d1 = (int32_t)(df * s * (0.5f + xaf)) - d0;
                            area[ia + 1] += d1;
                            d -= d1;
                            int32_t ds = (int32_t)(df * s);
                            for (int32_t m = ia + 2; m < ib - 1; ++m) {
                                area[m] += ds;
                                d -= ds;
                            }
                        }
                        area[ib - 1] += d;
                    }
                }
            }

            if (e->y1 > yf1) {
                active[w_idx++] = idx;
            }
        }
        n_active = w_idx;

        if (pb->sink) {
            sink_row(pb->sink, y, area, touched, first_word, last_word, scan_end, fill_rule);
            continue;
        }
        uint16_t *row = rt->fb + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->stride_px;
        const uint8_t *cm = rt->has_path_clip ? ensure_clip_row(ctx, y, rt) : NULL;
        const uint8_t *mm = rt->mask_buf ? (rt->mask_buf + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->mask_stride) : NULL;
        int32_t acc = 0;
        uint32_t eff_a = 0u;
        int32_t x = x_min; /* ここより左は塗り終えた */
        for (int32_t tw = first_word; tw <= last_word; ++tw) {
            uint32_t bits = touched[tw];
            touched[tw] = 0u;
            for (; bits != 0u; bits &= bits - 1u) {
                const int32_t c = (tw << 5) + low_bit(bits);
                const int32_t add = area[c];
                if (add == 0) continue;
                area[c] = 0;
                if (c >= scan_end) continue;
                if (c > x && eff_a != 0u) {
                    fill_aa_run(ctx, row, (x < clip_x0) ? clip_x0 : x, c, y, eff_a, rgb_only, solid565, sg, rt->swap, cm, mm);
                }
                x = c + 1;
                acc += add;
                const uint32_t cov8 = cover_of(acc, fill_rule);
                eff_a = (base_a == 255u) ? cov8 : div255_exact(base_a * cov8 + 127u);
                if (c >= clip_x0) fill_aa_pixel(row, c, y, eff_a, rgb_only, solid565, sg, rt->swap, cm, mm);
            }
        }
        if (x < scan_end && eff_a != 0u) {
            fill_aa_run(ctx, row, (x < clip_x0) ? clip_x0 : x, scan_end, y, eff_a, rgb_only, solid565, sg, rt->swap, cm, mm);
        }
    }
}

static void rasterize_fill(
    path_builder_t *pb,
    const render_target_t *rt,
    uint32_t fill_rgba,
    uint8_t fill_rule,
    const screen_grad_t *sg
) {
    svg_render_scratch_t *ctx = pb->ctx;
    if ((!sg && (fill_rgba & 0xFFu) == 0u) || pb->edge_count < 2) return;
    if (ctx->antialias && ctx->width <= SVG_RENDER_MAX_WIDTH) {
        rasterize_fill_aa(pb, rt, fill_rgba, fill_rule, sg);
        return;
    }

    int32_t clip_x0 = (int32_t)rt->clip_x0;
    int32_t clip_x1 = (int32_t)rt->clip_x1;
    if (clip_x0 >= clip_x1) return;
    if (pb->max_x < (float)clip_x0 || pb->min_x > (float)clip_x1) return;

    int32_t y_start = floor_i32(pb->min_y);
    int32_t y_end   = ceil_i32(pb->max_y);
    if (y_start < (int32_t)rt->clip_y0) y_start = (int32_t)rt->clip_y0;
    if (y_end >= (int32_t)rt->clip_y1) y_end = (int32_t)rt->clip_y1 - 1;
    if (y_start > y_end) return;

    bool opaque = ((fill_rgba & 0xFFu) == 255u);
    uint16_t solid565 = encode_pixel(rgba8888_to_rgb565(fill_rgba), rt->swap);

    uint16_t *active = ctx->active_edges;
    size_t n_active = 0u;

    for (int32_t y = y_start; y <= y_end; ++y) {
        /* ensure_clip_row は ctx->crossings を再利用するため、交点収集前にクリップ行を確定する */
        const uint8_t *cm = rt->has_path_clip ? ensure_clip_row(ctx, y, rt) : NULL;
        float sy = (float)y + 0.5f;

        /* 半開区間 [y0, y1) に該当する新規エッジを AET へ追加 */
        const int32_t edge_row = (y - y_start) % (int32_t)SVG_RENDER_EDGE_ROWS;
        if (edge_row == 0) {
            edges_by_row(pb, y, true);
            n_active = 0u;
        }
        n_active = edges_enter(ctx, n_active, edge_row);

        size_t n_cross = 0u;
        size_t w_idx = 0u;
        for (size_t k = 0u; k < n_active; ++k) {
            uint16_t idx = active[k];
            const svg_render_edge_t *e = &ctx->edges[idx];
            if (sy >= e->y1) continue;
            active[w_idx++] = idx;
            if (n_cross < SVG_RENDER_MAX_CROSSINGS) {
                ctx->crossings[n_cross].x = e->x0 + (sy - e->y0) * e->dxdy;
                ctx->crossings[n_cross].dir = e->dir;
                ctx->crossings[n_cross].edge = idx;
                n_cross++;
            }
        }
        n_active = w_idx;
        if (n_cross < 2) continue;

        /* 挿入ソート (ゼロヒープ、少数交点で高速) */
        for (size_t i = 1; i < n_cross; ++i) {
            svg_render_crossing_t key = ctx->crossings[i];
            size_t j = i;
            while (j > 0 && (ctx->crossings[j - 1].x > key.x ||
                             (ctx->crossings[j - 1].x == key.x && ctx->crossings[j - 1].edge > key.edge))) {
                ctx->crossings[j] = ctx->crossings[j - 1];
                j--;
            }
            ctx->crossings[j] = key;
        }
        /* 並べた順を残すと、次の行はほぼ並んだ状態から始まる (Issue #31) */
        if (n_cross == n_active) {
            for (size_t i = 0; i < n_cross; ++i) active[i] = ctx->crossings[i].edge;
        }

        uint16_t *row = rt->fb + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->stride_px;
        int32_t winding = 0;
        for (size_t i = 0; i + 1 < n_cross; ++i) {
            winding += (int32_t)ctx->crossings[i].dir;
            bool inside = (fill_rule == IR_FILL_EVENODD) ? (((i + 1) & 1u) != 0u) : (winding != 0);
            if (!inside) continue;

            int32_t x0 = ceil_i32(ctx->crossings[i].x - 0.5f);
            int32_t x1 = floor_i32(ctx->crossings[i + 1].x - 0.5f);
            if (x0 < clip_x0) x0 = clip_x0;
            if (x1 >= clip_x1) x1 = clip_x1 - 1;
            if (x0 > x1) continue;

            if (sg) {
                const uint8_t *mm = rt->mask_buf ? (rt->mask_buf + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->mask_stride) : NULL;
                fill_grad_span(row, x0, x1, y, 255u, sg, rt->swap, cm, mm);
            } else if (rt->mask_buf) {
                const uint8_t *mm = rt->mask_buf + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->mask_stride;
                uint32_t base_a = fill_rgba & 0xFFu;
                uint32_t rgb_only = fill_rgba & 0xFFFFFF00u;
                for (int32_t mx = x0; mx <= x1; ++mx) {
                    if (cm && !cm[mx]) continue;
                    uint8_t ma = opaque ? mm[mx] : (uint8_t)div255_exact(base_a * (uint32_t)mm[mx] + 127u);
                    if (ma == 255u) row[mx] = solid565;
                    else if (ma > 0u) row[mx] = blend_pixel(row[mx], rgb_only | (uint32_t)ma, rt->swap);
                }
            } else if (!cm) {
                size_t span_len = (size_t)(x1 - x0 + 1);
                if (opaque) {
                    svg_pie_fill_u16(row + x0, span_len, solid565);
                } else {
                    blend_solid_span(ctx, row + x0, span_len, fill_rgba, rt->swap);
                }
            } else {
                int32_t cx = x0;
                while (cx <= x1) {
                    while (cx <= x1 && !cm[cx]) cx++;
                    int32_t cs = cx;
                    while (cx <= x1 && cm[cx]) cx++;
                    if (cx > cs) {
                        size_t sub_len = (size_t)(cx - cs);
                        if (opaque) {
                            svg_pie_fill_u16(row + cs, sub_len, solid565);
                        } else {
                            blend_solid_span(ctx, row + cs, sub_len, fill_rgba, rt->swap);
                        }
                    }
                }
            }
        }
    }
}

/* =========================================================================
 * ストロークラスタライザ (カプセル距離判定による滑らかな線幅描画)
 * ========================================================================= */
/* 行 y_start..y_end のうち、行の中央が lo より上にない最初の行。なければ y_end + 1。
 * (float)y + 0.5f < lo で読み飛ばすのと同じ行になる (lo が数でなければ、読み飛ばさない) */
static int32_t stroke_first_row(float lo, int32_t y_start, int32_t y_end) {
    if (lo > (float)(y_end + 1)) return y_end + 1;
    if (!(lo > (float)y_start)) return y_start;
    int32_t y = (int32_t)lo - 1;
    if (y < y_start) y = y_start;
    while (y <= y_end && (float)y + 0.5f < lo) y++;
    return y;
}

/* 行の中央が hi より下にない最後の行。なければ y_start - 1 */
static int32_t stroke_last_row(float hi, int32_t y_start, int32_t y_end) {
    if (!(hi < (float)(y_end + 1))) return y_end;
    if (hi < (float)y_start) return y_start - 1;
    int32_t y = (int32_t)hi + 1;
    if (y > y_end) y = y_end;
    while (y >= y_start && (float)y + 0.5f > hi) y--;
    return y;
}

/* 列 [a, b) を、濃さ cov で塗る。cov は 0 に戻す */
static void stroke_blend_run(uint16_t *row, uint8_t *cov, int32_t a, int32_t b, uint32_t base_a, uint32_t rgb_only, bool swap) {
    svg_pie_blend_cover_rgb565(row + a, cov + a, (size_t)(b - a), rgb_only, base_a, swap);
    memset(cov + a, 0, (size_t)(b - a));
}

enum { STROKE_POINT, STROKE_UPRIGHT, STROKE_SLANT };

#ifndef SVG_STROKE_PARTS_MAX_R
#define SVG_STROKE_PARTS_MAX_R 1000.0f /* これより太い線は、画素ごとに線分からの距離を求める (試験では 0 にして比べる相手にする) */
#endif

typedef struct {
    float outer, outer_sq, inner_sq;
    float one;      /* 固定小数点の 1.0 */
    uint32_t outer_fx, one_fx, half_fx;
    uint32_t frac;
} stroke_radius_t;

/* 端 (ex, ey) より先にある列 xa..xb。端からの距離で決まる */
static inline void stroke_cap_row(uint8_t *cov_row, int32_t xa, int32_t xb, float ex, float cy, const stroke_radius_t *r) {
    const float cy2 = cy * cy;
    if (!(cy2 < r->outer_sq)) return;
    float px = (float)xa + 0.5f;
    for (int32_t x = xa; x <= xb; ++x, px += 1.0f) {
        if (cov_row[x] == 255u) continue;
        const float cx = ex - px;
        const float d2 = cx * cx + cy2;
        if (d2 >= r->outer_sq) continue;
        uint8_t c;
        if (d2 <= r->inner_sq) {
            c = 255u;
        } else {
            float f = r->outer - sqrtf(d2);
            if (f < 0.0f) f = 0.0f;
            else if (f > 1.0f) f = 1.0f;
            c = (uint8_t)(f * 255.0f + 0.5f);
        }
        if (c > cov_row[x]) cov_row[x] = c;
    }
}

/* 線分 1 本が行 (中央 py) の列 x0..x1 に掛かる濃さ。
 * 端の真横より外は端からの距離、あいだは線からの距離。線からの距離は列について 1 次式なので、平方根も画素ごとの掛け算もいらない。
 * 固定小数点の値は、画面の端で止めた anchor の列から数える。描く範囲 (x0, x1) が変わっても、同じ画素は同じ値になる。
 * 範囲: 半径 outer は 1000 未満 (呼ぶ側で確かめる)。距離は outer + 2 未満の列だけを通るので、frac が 20 でも 2^30 を超えない。
 *       nx_fx は 2^frac 以下、anchor からの列数は画面の幅以下。途中の積は 64 bit で求める */
static inline void stroke_seg_row(uint8_t *cov_row, const svg_render_seg_t *s, const svg_render_stroke_pre_t *p,
                                  int32_t x0, int32_t x1, float py, float x_mid, int32_t w, const stroke_radius_t *r) {
    const float vy = py - s->y0;
    int32_t m0 = x0, m1 = x1; /* 線分の横にある列。その左が x0..m0-1、右が m1+1..x1 */
    bool left_is_end = false; /* 左にあるのが終点 */
    if (p->kind == STROKE_SLANT) {
        const float t0 = s->x0 - vy * p->t_slope, t1 = t0 + p->t_span;
        const float lo = ((t0 < t1) ? t0 : t1) - 0.5f, hi = ((t0 < t1) ? t1 : t0) - 0.5f;
        left_is_end = p->t_span < 0.0f;
        /* 数でなければ、あいだを空にして両方の端で塗る。端からの距離は線分からの距離より近くならないので、濃くなりすぎない */
        if (!(lo <= (float)x0)) m0 = !(lo < (float)(x1 + 1)) ? x1 + 1 : ceil_i32(lo);
        if (!(hi >= (float)x1)) m1 = !(hi > (float)(x0 - 1)) ? x0 - 1 : floor_i32(hi);
    } else {
        const float t = (p->kind == STROKE_UPRIGHT) ? vy * (s->y1 - s->y0) * p->inv_len_sq : -1.0f;
        if (!(t >= 0.0f)) {
            m0 = x1 + 1;
        } else if (t > 1.0f) {
            m0 = x1 + 1;
            left_is_end = true;
        }
    }
    /* 終点が次の線分の始点なら、終点より先は次の線分に任せる。そこは次の線分からの距離のほうが近いか同じで、
     * 終点から届く画素のある行には、次の線分も必ず来ている (線分は stroke_pad だけ外の行まで集めてある) */
    if (m0 > x0 && !(left_is_end && p->no_end_cap)) {
        stroke_cap_row(cov_row, x0, m0 - 1, left_is_end ? s->x1 : s->x0, (left_is_end ? s->y1 : s->y0) - py, r);
    }
    if (m1 < x1 && !(!left_is_end && p->no_end_cap)) {
        stroke_cap_row(cov_row, m1 + 1, x1, left_is_end ? s->x0 : s->x1, (left_is_end ? s->y0 : s->y1) - py, r);
    }
    if (m0 > m1) return;

    /* 線がこの行を横切る列にいちばん近い、画面の中の列 */
    const int32_t anchor = (!p->diag || !(x_mid > 0.0f)) ? 0 : !(x_mid < (float)(w - 1)) ? w - 1 : (int32_t)x_mid;
    const float b = p->nx * ((float)anchor + 0.5f - s->x0) + vy * p->ny;
    if (!(fabsf(b) < r->outer + 2.0f)) return; /* 画面のどの列も線から遠い */
    uint32_t d = (uint32_t)(int32_t)((int64_t)(int32_t)(b * r->one) + (int64_t)p->nx_fx * (int64_t)(m0 - anchor));
    const uint32_t step = (uint32_t)p->nx_fx, outer = r->outer_fx, one = r->one_fx, half = r->half_fx, frac = r->frac;
    for (int32_t x = m0; x <= m1; ++x, d += step) {
        const uint32_t dist = ((int32_t)d < 0) ? 0u - d : d;
        if (dist >= outer) continue;
        const uint32_t f = outer - dist;
        const uint32_t c = (f >= one) ? 255u : (f * 255u + half) >> frac;
        if (c > cov_row[x]) cov_row[x] = (uint8_t)c;
    }
}

typedef struct {
    int32_t x0, x1, y0, y1; /* 描く列と行。どちらも端を含む */
    bool by_parts;
} stroke_area_t;

/* 線分 segs[i] (全部で count 本) について、行ごとに変わらない値を求める */
static void stroke_prepare(const svg_render_seg_t *segs, size_t i, size_t count, const stroke_radius_t *r, const stroke_area_t *area, svg_render_stroke_pre_t *p) {
    const svg_render_seg_t *s = &segs[i];
    p->no_end_cap = i + 1u < count && s[1].x0 == s->x1 && s[1].y0 == s->y1;
    const float sy0 = (s->y0 < s->y1) ? s->y0 : s->y1;
    const float sy1 = (s->y0 > s->y1) ? s->y0 : s->y1;
    const float sx0 = (s->x0 < s->x1) ? s->x0 : s->x1;
    const float sx1 = (s->x0 > s->x1) ? s->x0 : s->x1;
    int32_t x0 = floor_i32(sx0 - r->outer);
    int32_t x1 = ceil_i32(sx1 + r->outer);
    if (x0 < area->x0) x0 = area->x0;
    if (x1 > area->x1) x1 = area->x1;
    p->y0 = (int16_t)stroke_first_row(sy0 - r->outer, area->y0, area->y1);
    p->y1 = (int16_t)stroke_last_row(sy1 + r->outer, area->y0, area->y1);
    if (x0 > x1) { /* どの行でも塗る列がない */
        p->y0 = 1;
        p->y1 = 0;
        return;
    }
    p->x0 = (int16_t)x0;
    p->x1 = (int16_t)x1;
    if (p->y0 > p->y1) return; /* 掛かる行がない */
    const float dx = s->x1 - s->x0;
    const float dy = s->y1 - s->y0;
    const float len_sq = dx * dx + dy * dy;
    if (!area->by_parts) {
        p->inv_len_sq = (len_sq > 1e-6f) ? (1.0f / len_sq) : 0.0f;
        p->diag = fabsf(dy) > 1e-5f;
        if (p->diag) {
            p->slope = dx / dy;
            p->hx = r->outer * sqrtf(len_sq) / fabsf(dy);
        }
        return;
    }
    /* 割り算は 3 回まで: 長さ、dy、dx の逆数 */
    p->kind = STROKE_POINT;
    p->diag = 0u; /* 点は、囲む列をそのまま使う */
    if (len_sq > 1e-6f) {
        const float len = sqrtf(len_sq), inv_len = 1.0f / len;
        p->ny = dx * inv_len;
        p->nx = 0.0f;
        p->nx_fx = 0;
        p->diag = fabsf(dy) > 1e-5f;
        if (p->diag) { /* ほぼ水平な線分は、横にいるあいだ距離が変わらないとみなす (差は 1e-5 画素より小さい) */
            const float inv_dy = 1.0f / dy;
            p->slope = dx * inv_dy;
            p->hx = r->outer * len * fabsf(inv_dy);
            p->nx = -dy * inv_len;
            p->nx_fx = (int32_t)(p->nx * r->one);
        }
        if (fabsf(dx) > 1e-9f) {
            const float inv_dx = 1.0f / dx;
            p->kind = STROKE_SLANT;
            p->t_slope = dy * inv_dx;
            p->t_span = len_sq * inv_dx;
        } else {
            p->kind = STROKE_UPRIGHT;
            p->inv_len_sq = inv_len * inv_len;
        }
    }
}

static SVG_FX_NOINLINE void rasterize_stroke_aa(
    path_builder_t *pb,
    const render_target_t *rt,
    uint32_t stroke_rgba,
    float stroke_width_px
) {
    svg_render_scratch_t *ctx = pb->ctx;
    uint32_t base_a = stroke_rgba & 0xFFu;
    float half_w = stroke_width_px * 0.5f;
    if (stroke_width_px < 1.0f) {
        base_a = (uint32_t)((float)base_a * stroke_width_px + 0.5f);
        if (base_a == 0u) return;
        half_w = 0.5f;
    }

    float r_outer = half_w + 0.5f;
    float r_outer_sq = r_outer * r_outer;
    float r_inner = half_w - 0.5f;
    float r_inner_sq = (r_inner > 0.0f) ? (r_inner * r_inner) : 0.0f;

    float min_yf = 1e9f, max_yf = -1e9f;
    for (size_t i = 0; i < pb->seg_count; ++i) {
        const svg_render_seg_t *s = &ctx->stroke_segs[i];
        float sy0 = (s->y0 < s->y1) ? s->y0 : s->y1;
        float sy1 = (s->y0 > s->y1) ? s->y0 : s->y1;
        if (sy0 < min_yf) min_yf = sy0;
        if (sy1 > max_yf) max_yf = sy1;
    }

    int32_t y_start = floor_i32(min_yf - r_outer);
    int32_t y_end   = ceil_i32(max_yf + r_outer);
    if (y_start < (int32_t)rt->clip_y0) y_start = (int32_t)rt->clip_y0;
    if (y_end >= (int32_t)rt->clip_y1) y_end = (int32_t)rt->clip_y1 - 1;
    if (y_start > y_end) return;
    const int32_t clip_x0 = (int32_t)rt->clip_x0, clip_x1 = (int32_t)rt->clip_x1;
    if (clip_x0 >= clip_x1) return;

    /* 太さが 2000 画素を超える線は、画素ごとに線分からの距離を求める元のやり方で塗る */
    const bool by_parts = r_outer < SVG_STROKE_PARTS_MAX_R;
    stroke_radius_t radius = { r_outer, r_outer_sq, r_inner_sq, 0.0f, 0u, 0u, 0u, (r_outer < 60.0f) ? 24u : 20u };
    radius.one_fx = 1u << radius.frac;
    radius.half_fx = radius.one_fx >> 1;
    radius.one = (float)radius.one_fx;
    radius.outer_fx = by_parts ? (uint32_t)(r_outer * radius.one) : 0u;

    /* 行ごとに変わらない値は、線分ごとに 1 度だけ求める。控えに入りきらない線分は、下で行ごとに求める */
    const stroke_area_t area = { clip_x0, clip_x1 - 1, y_start, y_end, by_parts };
    svg_render_stroke_pre_t *const pre = ctx->stroke_pre;
    const size_t kept = (pb->seg_count < SVG_RENDER_STROKE_PRE) ? pb->seg_count : SVG_RENDER_STROKE_PRE;
    for (size_t i = 0; i < kept; ++i) stroke_prepare(ctx->stroke_segs, i, pb->seg_count, &radius, &area, &pre[i]);

    uint32_t rgb_only = stroke_rgba & 0xFFFFFF00u;
    uint8_t *cov_row = ctx->aa_row.cov;
    int32_t w = (int32_t)ctx->width;
    memset(cov_row, 0, (size_t)w);
    /* 線分が掛かった列を 1 bit ずつ覚え、そこだけ塗って 0 に戻す。線のない列を読まずに済む */
    uint32_t *touched = ctx->aa_touched;
    memset(touched, 0, sizeof(ctx->aa_touched));
    const int32_t first_word = clip_x0 >> 5, last_word = (clip_x1 - 1) >> 5;

    for (int32_t y = y_start; y <= y_end; ++y) {
        float py = (float)y + 0.5f;
        bool any = false;

        for (size_t i = 0; i < pb->seg_count; ++i) {
            const svg_render_seg_t *s = &ctx->stroke_segs[i];
            const svg_render_stroke_pre_t *p;
            svg_render_stroke_pre_t late;
            if (i < kept) {
                p = &pre[i];
            } else {
                stroke_prepare(ctx->stroke_segs, i, pb->seg_count, &radius, &area, &late);
                p = &late;
            }
            if (y < p->y0 || y > p->y1) continue;

            float dx = s->x1 - s->x0;
            float dy = s->y1 - s->y0;
            float inv_len_sq = p->inv_len_sq;

            int32_t x0 = p->x0;
            int32_t x1 = p->x1;
            float x_mid = 0.0f;
            if (p->diag) {
                x_mid = s->x0 + (py - s->y0) * p->slope;
                /* 帯の両端 lo, hi で列をせばめる。整数に入らないほど遠い値や数でない値は、変換せずに比べて決める
                 * (変換が上限で止まるチップでの結果と同じになる) */
                const float lo = x_mid - p->hx, hi = x_mid + p->hx;
                const int32_t x0_was = x0;
                if (!(lo <= (float)x0)) x0 = !(lo < (float)(x1 + 1)) ? x1 + 1 : floor_i32(lo);
                if (hi < (float)x1) x1 = !(hi > (float)(x0_was - 1)) ? x0_was - 1 : ceil_i32(hi);
            }
            if (x0 > x1) continue;

            any = true;
            {
                int32_t tw = x0 >> 5;
                uint32_t from = ~0u << (x0 & 31);
                for (; tw < x1 >> 5; ++tw, from = ~0u) touched[tw] |= from;
                touched[tw] |= from & (~0u >> (31 - (x1 & 31)));
            }

            if (by_parts) {
                stroke_seg_row(cov_row, s, p, x0, x1, py, x_mid, w, &radius);
                continue;
            }
            float vy = py - s->y0;
            float vy_dy = vy * dy;
            for (int32_t x = x0; x <= x1; ++x) {
                if (cov_row[x] == 255u) continue;
                float px = (float)x + 0.5f;
                float vx = px - s->x0;
                float t = (vx * dx + vy_dy) * inv_len_sq;
                if (t < 0.0f) t = 0.0f;
                else if (t > 1.0f) t = 1.0f;
                float cx = s->x0 + t * dx - px;
                float cy = s->y0 + t * dy - py;
                float d2 = cx * cx + cy * cy;
                if (d2 >= r_outer_sq) continue;
                uint8_t c;
                if (d2 <= r_inner_sq) {
                    c = 255u;
                } else {
                    float f = r_outer - sqrtf(d2);
                    if (f < 0.0f) f = 0.0f;
                    else if (f > 1.0f) f = 1.0f;
                    c = (uint8_t)(f * 255.0f + 0.5f);
                }
                if (c > cov_row[x]) cov_row[x] = c;
            }
        }

        if (!any) continue;
        uint16_t *row = rt->fb + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->stride_px;
        int32_t run = -1; /* 続いている列の始まり */
        for (int32_t tw = first_word; tw <= last_word + 1; ++tw) {
            uint32_t bits = 0u;
            if (tw <= last_word) {
                bits = touched[tw];
                touched[tw] = 0u;
            }
            const int32_t base = tw << 5;
            for (;;) {
                int32_t a = run, b;
                if (a < 0) {
                    if (bits == 0u) break;
                    a = base + low_bit(bits);
                    bits |= bits - 1u; /* 始まりより下を 1 で埋める。次は最初の 0 を探す */
                }
                if (bits == ~0u) { /* この語の終わりまで続く */
                    run = a;
                    break;
                }
                b = base + low_bit(~bits);
                bits &= bits + 1u; /* 終わりより下を 0 にする */
                run = -1;
                stroke_blend_run(row, cov_row, a, b, base_a, rgb_only, rt->swap);
            }
        }
    }
}

/* Issue #20: ストローク輪郭（butt/square/round cap + miter/bevel/round join）を
 * 凸ポリゴン群として ctx->edges に展開し、NONZERO 塗りで厳密ラスタライズする。 */
static void stroke_poly_flush_if_needed(
    path_builder_t *pb,
    const render_target_t *rt,
    uint32_t stroke_rgba,
    size_t needed_edges
) {
    if (pb->edge_count + needed_edges <= SVG_RENDER_MAX_EDGES) return;
    if (pb->sink) pb->sink->too_many = true;
    rasterize_fill(pb, rt, stroke_rgba, IR_FILL_NONZERO, pb->stroke_sg);
    pb->edge_count = 0;
    pb->min_x = 1e9f; pb->max_x = -1e9f;
    pb->min_y = 1e9f; pb->max_y = -1e9f;
}

static void stroke_emit_convex_poly(
    path_builder_t *pb,
    const render_target_t *rt,
    uint32_t stroke_rgba,
    const float *px,
    const float *py,
    size_t n
) {
    if (n < 3u) return;
    float area2 = 0.0f;
    for (size_t i = 0; i < n; ++i) {
        size_t j = (i + 1u < n) ? (i + 1u) : 0u;
        area2 += px[i] * py[j] - px[j] * py[i];
    }
    if (fabsf(area2) < 1e-6f) return;

    stroke_poly_flush_if_needed(pb, rt, stroke_rgba, n);
    if (area2 > 0.0f) {
        for (size_t i = 0; i < n; ++i) {
            size_t j = (i + 1u < n) ? (i + 1u) : 0u;
            pb_add_segment(pb, px[i], py[i], px[j], py[j], false);
        }
    } else {
        for (size_t i = 0; i < n; ++i) {
            size_t j = (i == 0u) ? (n - 1u) : (i - 1u);
            pb_add_segment(pb, px[i], py[i], px[j], py[j], false);
        }
    }
}

/* (vx, vy) を角度 da だけ回して (ex, ey) に着く扇形。da は刻みを決めるだけなので、おおよそでよい */
static void stroke_emit_round_fan(
    path_builder_t *pb,
    const render_target_t *rt,
    uint32_t stroke_rgba,
    float cx, float cy,
    float vx, float vy,
    float ex, float ey,
    float da
) {
    /* 整数にする前に比べる。数でない値も 13 になり、px からはみ出さない */
    const float parts = fabsf(da) * (1.0f / 0.35f);
    const int steps = (parts < 12.0f) ? (int)parts + 1 : 13;
    const float a = da / (float)steps, a2 = a * a;
    const float sn = a * (1.0f - a2 * (1.0f / 6.0f) * (1.0f - a2 * (1.0f / 20.0f)));
    const float cs = 1.0f - a2 * 0.5f * (1.0f - a2 * (1.0f / 12.0f));
    float px[16], py[16];
    px[0] = cx; py[0] = cy;
    for (int i = 0; i < steps; ++i) {
        px[i + 1] = cx + vx;
        py[i + 1] = cy + vy;
        const float t = vx * cs - vy * sn;
        vy = vx * sn + vy * cs;
        vx = t;
    }
    px[steps + 1] = cx + ex;
    py[steps + 1] = cy + ey;
    stroke_emit_convex_poly(pb, rt, stroke_rgba, px, py, (size_t)(steps + 2));
}

/* 長さ 1 の 2 本の向きの差。誤差は 0.005 rad まで */
static float stroke_turn(float cross, float dot) {
    const float s = fabsf(cross), c = fabsf(dot);
    const float z = (s < c) ? s / c : c / s;
    float a = z * (0.9724f - 0.1919f * z * z);
    if (s >= c) a = 1.5707963f - a;
    if (dot < 0.0f) a = 3.1415927f - a;
    return (cross < 0.0f) ? -a : a;
}

static void stroke_emit_cap(
    path_builder_t *pb,
    const render_target_t *rt,
    uint32_t stroke_rgba,
    float x, float y,
    float dx, float dy,
    float hw,
    uint8_t linecap
) {
    if (linecap == IR_LINECAP_BUTT) return;
    float nx = -dy, ny = dx;
    if (linecap == IR_LINECAP_SQUARE) {
        float px[4] = {
            x + nx * hw,
            x - nx * hw,
            x + dx * hw - nx * hw,
            x + dx * hw + nx * hw
        };
        float py[4] = {
            y + ny * hw,
            y - ny * hw,
            y + dy * hw - ny * hw,
            y + dy * hw + ny * hw
        };
        stroke_emit_convex_poly(pb, rt, stroke_rgba, px, py, 4u);
    } else if (linecap == IR_LINECAP_ROUND) {
        stroke_emit_round_fan(pb, rt, stroke_rgba, x, y, nx * hw, ny * hw, -nx * hw, -ny * hw, -3.14159265f);
    }
}

static void stroke_emit_join(
    path_builder_t *pb,
    const render_target_t *rt,
    uint32_t stroke_rgba,
    float x, float y,
    float d1x, float d1y,
    float d2x, float d2y,
    float hw,
    uint8_t linejoin,
    float miter_limit
) {
    float cross = d1x * d2y - d1y * d2x;
    float dot   = d1x * d2x + d1y * d2y;
    if (fabsf(cross) < 1e-5f) {
        if (dot < 0.0f && linejoin == IR_LINEJOIN_ROUND) {
            stroke_emit_round_fan(pb, rt, stroke_rgba, x, y, d1y * hw, -d1x * hw, -d1y * hw, d1x * hw, 3.14159265f);
        }
        return;
    }

    float n1x, n1y, n2x, n2y;
    if (cross > 0.0f) {
        n1x =  d1y; n1y = -d1x;
        n2x =  d2y; n2y = -d2x;
    } else {
        n1x = -d1y; n1y =  d1x;
        n2x = -d2y; n2y =  d2x;
    }
    float o1x = x + n1x * hw, o1y = y + n1y * hw;
    float o2x = x + n2x * hw, o2y = y + n2y * hw;

    if (linejoin == IR_LINEJOIN_ROUND) {
        stroke_emit_round_fan(pb, rt, stroke_rgba, x, y, n1x * hw, n1y * hw, n2x * hw, n2y * hw, stroke_turn(cross, dot));
        return;
    }

    if (linejoin == IR_LINEJOIN_MITER) {
        float denom = 1.0f + (n1x * n2x + n1y * n2y);
        if (denom > 1e-6f && (2.0f / denom) <= (miter_limit * miter_limit)) {
            float scale = hw / denom;
            float mx = x + (n1x + n2x) * scale;
            float my = y + (n1y + n2y) * scale;
            float px[4] = { x, o1x, mx, o2x };
            float py[4] = { y, o1y, my, o2y };
            stroke_emit_convex_poly(pb, rt, stroke_rgba, px, py, 4u);
            return;
        }
    }

    float px[3] = { x, o1x, o2x };
    float py[3] = { y, o1y, o2y };
    stroke_emit_convex_poly(pb, rt, stroke_rgba, px, py, 3u);
}

static void rasterize_stroke_poly(
    path_builder_t *pb,
    const render_target_t *rt,
    uint32_t stroke_rgba,
    float stroke_width_px,
    uint8_t linecap,
    uint8_t linejoin,
    float miter_limit
) {
    svg_render_scratch_t *ctx = pb->ctx;
    float hw = stroke_width_px * 0.5f;
    if (hw < 0.5f) hw = 0.5f;
    if (miter_limit < 1.0f) miter_limit = 1.0f;

    pb->edge_count = 0;
    pb->min_x = 1e9f; pb->max_x = -1e9f;
    pb->min_y = 1e9f; pb->max_y = -1e9f;

    size_t i = 0;
    while (i < pb->seg_count) {
        size_t j = i + 1u;
        while (j < pb->seg_count && !(ctx->stroke_segs[j].flags & SVG_SEG_FLAG_SUBPATH_START)) {
            j++;
        }
        bool is_closed = ((ctx->stroke_segs[j - 1u].flags & SVG_SEG_FLAG_SUBPATH_CLOSE) != 0u);

        float first_dx = 0.0f, first_dy = 0.0f, first_x = 0.0f, first_y = 0.0f;
        float prev_dx = 0.0f, prev_dy = 0.0f, prev_x1 = 0.0f, prev_y1 = 0.0f;
        bool has_prev = false;

        for (size_t k = i; k < j; ++k) {
            const svg_render_seg_t *s = &ctx->stroke_segs[k];
            float dx = s->x1 - s->x0;
            float dy = s->y1 - s->y0;
            float len = sqrtf(dx * dx + dy * dy);
            if (len < 1e-5f) continue;
            dx /= len;
            dy /= len;

            float nx = -dy * hw, ny = dx * hw;
            float qx[4] = { s->x0 + nx, s->x1 + nx, s->x1 - nx, s->x0 - nx };
            float qy[4] = { s->y0 + ny, s->y1 + ny, s->y1 - ny, s->y0 - ny };
            stroke_emit_convex_poly(pb, rt, stroke_rgba, qx, qy, 4u);

            if (!has_prev) {
                first_dx = dx; first_dy = dy;
                first_x = s->x0; first_y = s->y0;
                has_prev = true;
            } else {
                stroke_emit_join(pb, rt, stroke_rgba, s->x0, s->y0,
                                 prev_dx, prev_dy, dx, dy, hw, linejoin, miter_limit);
            }
            prev_dx = dx; prev_dy = dy;
            prev_x1 = s->x1; prev_y1 = s->y1;
        }

        if (has_prev) {
            if (is_closed) {
                stroke_emit_join(pb, rt, stroke_rgba, first_x, first_y,
                                 prev_dx, prev_dy, first_dx, first_dy, hw, linejoin, miter_limit);
            } else {
                stroke_emit_cap(pb, rt, stroke_rgba, first_x, first_y, -first_dx, -first_dy, hw, linecap);
                stroke_emit_cap(pb, rt, stroke_rgba, prev_x1, prev_y1,  prev_dx,  prev_dy,  hw, linecap);
            }
        }
        i = j;
    }

    if (pb->edge_count > 0) {
        rasterize_fill(pb, rt, stroke_rgba, IR_FILL_NONZERO, pb->stroke_sg);
    }
}

/* 角も端も丸い線を、点からの距離で描くか */
static bool stroke_by_distance(const render_target_t *rt, uint8_t linecap, uint8_t linejoin, const screen_grad_t *sg) {
    return linecap == IR_LINECAP_ROUND && linejoin == IR_LINEJOIN_ROUND && !rt->has_path_clip && rt->mask_buf == NULL && sg == NULL;
}

static void rasterize_stroke(
    path_builder_t *pb,
    const render_target_t *rt,
    uint32_t stroke_rgba,
    float stroke_width_px,
    uint8_t linecap,
    uint8_t linejoin,
    float miter_limit
) {
    svg_render_scratch_t *ctx = pb->ctx;
    if ((stroke_rgba & 0xFFu) == 0u || stroke_width_px <= 0.0f || pb->seg_count == 0) return;
    if (!stroke_by_distance(rt, linecap, linejoin, pb->stroke_sg)) {
        rasterize_stroke_poly(pb, rt, stroke_rgba, stroke_width_px, linecap, linejoin, miter_limit);
        return;
    }
    if (ctx->antialias && ctx->width <= SVG_RENDER_MAX_WIDTH) {
        rasterize_stroke_aa(pb, rt, stroke_rgba, stroke_width_px);
        return;
    }

    float half_w = stroke_width_px * 0.5f;
    if (half_w < 0.5f) half_w = 0.5f;
    float half_w_sq = half_w * half_w;

    bool opaque = ((stroke_rgba & 0xFFu) == 255u);
    uint16_t solid565 = encode_pixel(rgba8888_to_rgb565(stroke_rgba), rt->swap);

    for (size_t i = 0; i < pb->seg_count; ++i) {
        const svg_render_seg_t *s = &ctx->stroke_segs[i];
        float min_x_f = (s->x0 < s->x1 ? s->x0 : s->x1) - half_w;
        float max_x_f = (s->x0 > s->x1 ? s->x0 : s->x1) + half_w;
        float min_y_f = (s->y0 < s->y1 ? s->y0 : s->y1) - half_w;
        float max_y_f = (s->y0 > s->y1 ? s->y0 : s->y1) + half_w;

        int32_t x0 = floor_i32(min_x_f);
        int32_t x1 = ceil_i32(max_x_f);
        int32_t y0 = floor_i32(min_y_f);
        int32_t y1 = ceil_i32(max_y_f);

        if (x0 < (int32_t)rt->clip_x0) x0 = (int32_t)rt->clip_x0;
        if (y0 < (int32_t)rt->clip_y0) y0 = (int32_t)rt->clip_y0;
        if (x1 >= (int32_t)rt->clip_x1) x1 = (int32_t)rt->clip_x1 - 1;
        if (y1 >= (int32_t)rt->clip_y1) y1 = (int32_t)rt->clip_y1 - 1;
        if (x0 > x1 || y0 > y1) continue;

        float dx = s->x1 - s->x0;
        float dy = s->y1 - s->y0;
        float len_sq = dx * dx + dy * dy;
        float inv_len_sq = (len_sq > 1e-6f) ? (1.0f / len_sq) : 0.0f;
        bool use_diag_bounds = (fabsf(dy) > 1e-5f);
        float slope_x = use_diag_bounds ? (dx / dy) : 0.0f;
        float hx = use_diag_bounds ? (half_w * sqrtf(len_sq) / fabsf(dy)) : 0.0f;

        for (int32_t y = y0; y <= y1; ++y) {
            float py = (float)y + 0.5f;
            int32_t rx0 = x0;
            int32_t rx1 = x1;
            if (use_diag_bounds) {
                float x_mid = s->x0 + (py - s->y0) * slope_x;
                int32_t cx0 = floor_i32(x_mid - hx);
                int32_t cx1 = ceil_i32(x_mid + hx);
                if (cx0 > rx0) rx0 = cx0;
                if (cx1 < rx1) rx1 = cx1;
                if (rx0 > rx1) continue;
            }
            uint16_t *row = rt->fb + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->stride_px;
            float vy = py - s->y0;
            float vy_dy = vy * dy;
            for (int32_t x = rx0; x <= rx1; ++x) {
                float px = (float)x + 0.5f;
                float vx = px - s->x0;
                float t = (vx * dx + vy_dy) * inv_len_sq;
                if (t < 0.0f) t = 0.0f;
                else if (t > 1.0f) t = 1.0f;
                float cx = s->x0 + t * dx - px;
                float cy = s->y0 + t * dy - py;
                if (cx * cx + cy * cy <= half_w_sq) {
                    row[x] = opaque ? solid565 : blend_pixel(row[x], stroke_rgba, rt->swap);
                }
            }
        }
    }
}

/* =========================================================================
 * 公開 API 実装
 * ========================================================================= */
static void node_table_reset(svg_render_node_table_t *t) {
    for (size_t i = 0; i < IR_MAX_NODES; ++i) {
        t->xforms[i] = matrix_identity();
        t->xform_override[i] = false;
        t->style_override[i] = false;
    }
    t->path_count = 0u;
}

static const ir_node_path_payload_t *node_table_find_path(const svg_render_node_table_t *t, uint16_t node_id) {
    if (node_id == 0u) return NULL;
    for (uint16_t i = 0u; i < t->path_count; ++i) {
        if (t->paths[i].node_id == node_id) return &t->paths[i];
    }
    return NULL;
}

static void ctx_lock(svg_renderer_ctx_t *ctx)   { if (ctx->lock)   ctx->lock(ctx->lock_arg); }
static void ctx_unlock(svg_renderer_ctx_t *ctx) { if (ctx->unlock) ctx->unlock(ctx->lock_arg); }

void svg_renderer_init(svg_renderer_ctx_t *ctx, uint16_t *fb, uint16_t width, uint16_t height) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    ctx->framebuffer = fb;
    ctx->width = width;
    ctx->height = height;
    ctx->swap_rgb565_bytes = false;
    node_table_reset(&ctx->node_tables[0]);
    node_table_reset(&ctx->node_tables[1]);
    ctx->scene_gen++;
    ctx->path_box_valid = false;
    ctx->has_last_frame = false;
    ctx->slot_scene_id[0] = 0;
    ctx->slot_scene_id[1] = 0;
    memset(ctx->node_dirty, 0, sizeof(ctx->node_dirty));
}

void svg_renderer_set_byte_swap(svg_renderer_ctx_t *ctx, bool swap_bytes) {
    if (!ctx) return;
    ctx->swap_rgb565_bytes = swap_bytes;
}

void svg_renderer_set_antialias(svg_renderer_ctx_t *ctx, bool enable) {
    if (!ctx) return;
    if (ctx->antialias != enable) {
        ctx->antialias = enable;
        ctx->scene_gen++;
        ctx->path_box_valid = false;
    }
}

void svg_renderer_set_dither(svg_renderer_ctx_t *ctx, bool enable) {
    if (!ctx) return;
    if (ctx->dither != enable) {
        ctx->dither = enable;
        ctx->has_last_frame = false; /* 次の差分描画は全面を描き直す */
    }
}

void svg_renderer_set_filter_memory(svg_renderer_ctx_t *ctx, void *memory, size_t bytes, svg_render_scratch_t *scratch) {
    if (!ctx) return;
    const size_t skip = (16u - ((uintptr_t)memory & 15u)) & 15u;
    const bool ok = memory != NULL && bytes > skip;
    ctx->filter_memory = ok ? (uint8_t *)memory + skip : NULL;
    ctx->filter_bytes = ok ? (bytes - skip) & ~(size_t)15u : 0u;
    ctx->filter_scratch = scratch;
    for (size_t i = 0u; i < SVG_RENDER_MAX_FILTERS; ++i) memset(ctx->filters[i].image, 0, sizeof(ctx->filters[i].image));
    ctx->has_last_frame = false;
    ctx->scene_gen++;
    ctx->path_box_valid = false;
}

void svg_renderer_set_lock(svg_renderer_ctx_t *ctx, svg_renderer_lock_fn lock, svg_renderer_lock_fn unlock, void *arg) {
    if (!ctx) return;
    ctx->lock = lock;
    ctx->unlock = unlock;
    ctx->lock_arg = arg;
}

void svg_renderer_attach_ir_buffers(
    svg_renderer_ctx_t *ctx,
    uint8_t *buf_a,
    uint8_t *buf_b,
    size_t buf_cap
) {
    if (!ctx) return;
    ctx->ir_slots[0] = buf_a;
    ctx->ir_slots[1] = buf_b;
    ctx->ir_slot_cap = buf_cap;
    ctx->ir_slot_len[0] = 0;
    ctx->ir_slot_len[1] = 0;
    ctx->active_slot = 0;
    ctx->pending_swap = false;
    ctx->commit_requested = false;
    node_table_reset(&ctx->node_tables[0]);
    node_table_reset(&ctx->node_tables[1]);
}

/* spec/renderer_protocol.qnt の sceneFull / nodeUpdate / commit に対応。ロック下で呼ぶ。 */
static bool apply_validated(svg_renderer_ctx_t *ctx, const ir_packet_header_t *hp, const uint8_t *payload) {
    const ir_packet_header_t hdr = *hp;
    /* NODE_* の宛先: 未表示の新シーンがあればそちら（裏）、なければ表 */
    svg_render_node_table_t *latest =
        &ctx->node_tables[ctx->pending_swap ? (1u - ctx->active_slot) : ctx->active_slot];

    switch (hdr.pkt_type) {
        case IR_PKT_SCENE_FULL: {
            uint8_t back = (uint8_t)(1u - ctx->active_slot);
            if (!ctx->ir_slots[back] || hdr.payload_len > ctx->ir_slot_cap) {
                return false;
            }
            if (hdr.payload_len > 0) {
                memcpy(ctx->ir_slots[back], payload, hdr.payload_len);
            }
            ctx->ir_slot_len[back] = hdr.payload_len;
            node_table_reset(&ctx->node_tables[back]);
            ctx->pending_swap = true;
            ctx->commit_requested = false; /* 未適用の COMMIT は新シーンで上書きされた: 最新優先 */
            ctx->slot_scene_id[back] = ++ctx->next_scene_id;
            memset(ctx->node_dirty[back], 0, sizeof(ctx->node_dirty[back]));
            ctx->scene_gen++;
            return true;
        }
        case IR_PKT_NODE_XFORM: {
            if (hdr.payload_len != sizeof(ir_node_xform_payload_t)) return false;
            ir_node_xform_payload_t p;
            memcpy(&p, payload, sizeof(p));
            if (p.node_id >= IR_MAX_NODES) return false;
            latest->xforms[p.node_id] = p.transform;
            latest->xform_override[p.node_id] = true;
            ctx->node_dirty[ctx->pending_swap ? (1u - ctx->active_slot) : ctx->active_slot][p.node_id] = true;
            ctx->scene_gen++;
            return true;
        }
        case IR_PKT_NODE_STYLE: {
            if (hdr.payload_len != sizeof(ir_node_style_payload_t)) return false;
            ir_node_style_payload_t p;
            memcpy(&p, payload, sizeof(p));
            if (p.node_id >= IR_MAX_NODES) return false;
            latest->styles[p.node_id] = p;
            latest->style_override[p.node_id] = true;
            ctx->node_dirty[ctx->pending_swap ? (1u - ctx->active_slot) : ctx->active_slot][p.node_id] = true;
            ctx->scene_gen++;
            return true;
        }
        case IR_PKT_NODE_PATH: {
            if (hdr.payload_len != sizeof(ir_node_path_payload_t)) return false;
            ir_node_path_payload_t p;
            memcpy(&p, payload, sizeof(p));
            if (p.node_id == 0u || p.node_id >= IR_MAX_NODES || p.term_count > IR_MORPH_MAX_TERMS) return false;
            uint16_t at = 0u;
            while (at < latest->path_count && latest->paths[at].node_id != p.node_id) at++;
            if (at >= SVG_RENDER_MAX_PATH_NODES) return false;
            latest->paths[at] = p;
            if (at == latest->path_count) latest->path_count++;
            ctx->node_dirty[ctx->pending_swap ? (1u - ctx->active_slot) : ctx->active_slot][p.node_id] = true;
            ctx->scene_gen++;
            return true;
        }
        case IR_PKT_FRAME_COMMIT: {
            if (hdr.payload_len != 0) return false;
            /* 切替は render_active 冒頭（フレーム境界）で行う。描画中の表スロットを裏にしない。 */
            ctx->commit_requested = ctx->pending_swap;
            return true;
        }
        default:
            return false;
    }
}

bool svg_renderer_apply_packet(svg_renderer_ctx_t *ctx, const uint8_t *pkt_buf, size_t pkt_len) {
    if (!ctx) return false;

    ir_packet_header_t hdr;
    const uint8_t *payload = NULL;
    if (!ir_packet_validate(pkt_buf, pkt_len, &hdr, &payload)) {
        return false;
    }
    ctx_lock(ctx);
    bool ok = apply_validated(ctx, &hdr, payload);
    ctx_unlock(ctx);
    return ok;
}

bool svg_renderer_apply_cobs_frame(
    svg_renderer_ctx_t *ctx,
    const uint8_t *cobs_buf,
    size_t cobs_len,
    uint8_t *scratch_pkt_buf,
    size_t scratch_cap
) {
    if (!ctx || !cobs_buf || !scratch_pkt_buf) return false;
    size_t dec_len = ir_cobs_decode(cobs_buf, cobs_len, scratch_pkt_buf, scratch_cap);
    if (dec_len == 0) return false;
    return svg_renderer_apply_packet(ctx, scratch_pkt_buf, dec_len);
}


static int16_t clamp_y_i16(float v) {
    if (v <= -32768.0f) return -32768;
    if (v >= 32767.0f)  return 32767;
    return (int16_t)v;
}

static void fill_band_solid(
    const render_target_t *rt,
    uint16_t width,
    uint16_t eff_band_h,
    uint16_t enc_color
) {
    if (rt->clip_x0 == 0 && rt->clip_x1 == width && rt->stride_px == width) {
        svg_pie_fill_u16(rt->fb, (size_t)eff_band_h * (size_t)width, enc_color);
    } else if (rt->clip_x0 < rt->clip_x1) {
        size_t span = (size_t)(rt->clip_x1 - rt->clip_x0);
        for (uint16_t r = 0; r < eff_band_h; ++r) {
            uint16_t *row = rt->fb + (size_t)r * (size_t)rt->stride_px;
            svg_pie_fill_u16(row + rt->clip_x0, span, enc_color);
        }
    }
}

/* Issue #11: 先頭図形が「画面全部を覆う・不透明・ノード外の静的矩形」かを高速判定する。
 * 該当する場合は out_pos_after に IR_OP_DRAW_PATH 直後の位置と直前状態を返す。 */
static bool detect_fullscreen_opaque_bg(
    const svg_render_scratch_t *ctx,
    const uint8_t *ir_buf,
    size_t ir_len,
    viewport_xform_t *io_vp,
    uint32_t *io_fill_rgba,
    uint8_t  *io_fill_rule,
    uint32_t *io_stroke_rgba,
    float    *io_stroke_width,
    size_t   *out_pos_after
) {
    viewport_xform_t vp = { 1.0f, 0.0f, 0.0f };
    ir_matrix2d_t ident = matrix_identity();
    uint32_t fill_rgba = 0xFFFFFFFFu;
    uint8_t  fill_rule = IR_FILL_NONZERO;
    uint32_t stroke_rgba = 0u;
    float    stroke_width = 0.0f;

    float pts_x[5], pts_y[5];
    int n_pts = 0;
    bool closed = false;
    size_t pos = 0;

    while (pos < ir_len) {
        uint8_t op = ir_buf[pos++];
        switch (op) {
            case IR_OP_SET_VIEWBOX: {
                if (pos + 16u > ir_len) return false;
                q16_16_t qvx, qvy, qvw, qvh;
                memcpy(&qvx, ir_buf + pos, 4); pos += 4;
                memcpy(&qvy, ir_buf + pos, 4); pos += 4;
                memcpy(&qvw, ir_buf + pos, 4); pos += 4;
                memcpy(&qvh, ir_buf + pos, 4); pos += 4;
                float vx = Q16_16_TO_FLOAT(qvx);
                float vy = Q16_16_TO_FLOAT(qvy);
                float vw = Q16_16_TO_FLOAT(qvw);
                float vh = Q16_16_TO_FLOAT(qvh);
                if (vw > 1e-4f && vh > 1e-4f) {
                    float sx = (float)ctx->width / vw;
                    float sy = (float)ctx->height / vh;
                    float s = (sx < sy) ? sx : sy;
                    vp.scale = s;
                    vp.off_x = ((float)ctx->width  - vw * s) * 0.5f - vx * s;
                    vp.off_y = ((float)ctx->height - vh * s) * 0.5f - vy * s;
                }
                break;
            }
            case IR_OP_SET_FILL: {
                if (pos + 5u > ir_len) return false;
                memcpy(&fill_rgba, ir_buf + pos, 4); pos += 4;
                fill_rule = ir_buf[pos++] & 1u;
                break;
            }
            case IR_OP_SET_STROKE: {
                if (pos + 8u > ir_len) return false;
                q16_16_t qw;
                memcpy(&stroke_rgba, ir_buf + pos, 4); pos += 4;
                memcpy(&qw, ir_buf + pos, 4); pos += 4;
                stroke_width = Q16_16_TO_FLOAT(qw);
                break;
            }
            case IR_OP_SET_STROKE_STYLE: {
                if (pos + 6u > ir_len) return false;
                pos += 6u;
                break;
            }
            case IR_OP_MOVE_TO: {
                if (n_pts != 0 || pos + 8u > ir_len) return false;
                q16_16_t qx, qy;
                memcpy(&qx, ir_buf + pos, 4); pos += 4;
                memcpy(&qy, ir_buf + pos, 4); pos += 4;
                transform_to_screen(&ident, &vp, qx, qy, &pts_x[0], &pts_y[0]);
                n_pts = 1;
                break;
            }
            case IR_OP_LINE_TO: {
                if (n_pts == 0 || n_pts >= 5 || closed || pos + 8u > ir_len) return false;
                q16_16_t qx, qy;
                memcpy(&qx, ir_buf + pos, 4); pos += 4;
                memcpy(&qy, ir_buf + pos, 4); pos += 4;
                transform_to_screen(&ident, &vp, qx, qy, &pts_x[n_pts], &pts_y[n_pts]);
                n_pts++;
                break;
            }
            case IR_OP_CLOSE_PATH: {
                if (n_pts < 4) return false;
                closed = true;
                break;
            }
            case IR_OP_DRAW_PATH: {
                if ((fill_rgba & 0xFFu) != 255u) return false;
                if ((stroke_rgba & 0xFFu) != 0u && stroke_width > 0.0f) return false;
                if (n_pts == 5) {
                    if (fabsf(pts_x[4] - pts_x[0]) > 1e-4f || fabsf(pts_y[4] - pts_y[0]) > 1e-4f) {
                        return false;
                    }
                    n_pts = 4;
                }
                if (n_pts != 4) return false;

                /* 4辺がすべて水平または垂直かつ交互であることを確認 */
                int prev_horiz = -1;
                float rx_min = pts_x[0], rx_max = pts_x[0];
                float ry_min = pts_y[0], ry_max = pts_y[0];
                for (int k = 0; k < 4; ++k) {
                    int nk = (k + 1) & 3;
                    float dx = fabsf(pts_x[nk] - pts_x[k]);
                    float dy = fabsf(pts_y[nk] - pts_y[k]);
                    int horiz;
                    if (dy < 1e-4f && dx > 1e-4f) horiz = 1;
                    else if (dx < 1e-4f && dy > 1e-4f) horiz = 0;
                    else return false;
                    if (prev_horiz == horiz) return false;
                    prev_horiz = horiz;
                    if (pts_x[k] < rx_min) rx_min = pts_x[k];
                    if (pts_x[k] > rx_max) rx_max = pts_x[k];
                    if (pts_y[k] < ry_min) ry_min = pts_y[k];
                    if (pts_y[k] > ry_max) ry_max = pts_y[k];
                }
                if (rx_min <= 0.0f && rx_max >= (float)ctx->width &&
                    ry_min <= 0.0f && ry_max >= (float)ctx->height) {
                    *io_vp = vp;
                    *io_fill_rgba = fill_rgba;
                    *io_fill_rule = fill_rule;
                    *io_stroke_rgba = stroke_rgba;
                    *io_stroke_width = stroke_width;
                    *out_pos_after = pos;
                    return true;
                }
                return false;
            }
            default:
                /* BEGIN_NODE / CUBIC_TO 等があれば通常経路へ */
                return false;
        }
    }
    return false;
}

/* Issue #14: Q16.16 飽和加算 & Q10.6 -> Q16.16 厳密変換 (C99 符号付きシフト UB 回避) */
static inline q16_16_t q16_add_sat(q16_16_t a, q16_16_t b) {
    int64_t s = (int64_t)a + (int64_t)b;
    if (s > INT32_MAX) return INT32_MAX;
    if (s < INT32_MIN) return INT32_MIN;
    return (q16_16_t)s;
}

static inline q16_16_t q10_6_to_q16(int16_t v) {
    return (q16_16_t)((int32_t)v * 1024);
}

/* IR_OP_PATH_MORPH: 直後のパスの点に、重み付きの差分を足す */
typedef struct {
    const uint8_t *deltas;
    uint16_t pt_count;
    uint16_t next_pt;
    uint8_t  shift;
    uint8_t  n;                          /* 有効な項の数。0 = 何もしない */
    uint8_t  key[IR_MORPH_MAX_TERMS];    /* 0 始まりに直した番号 */
    q16_16_t weight[IR_MORPH_MAX_TERMS];
} path_morph_t;

static bool read_path_morph(const uint8_t *ir_buf, size_t ir_len, size_t *pos_io,
                            const ir_node_path_payload_t *ov, path_morph_t *pm) {
    size_t pos = *pos_io;
    pm->n = 0u;
    if (pos + 4u > ir_len) return false;
    uint8_t key_count = ir_buf[pos];
    uint8_t shift = ir_buf[pos + 1u];
    uint16_t pts;
    memcpy(&pts, ir_buf + pos + 2u, 2u);
    pos += 4u;
    size_t bytes = (size_t)key_count * (size_t)pts * 4u;
    if (shift > 16u || bytes > ir_len - pos) return false;
    pm->deltas = ir_buf + pos;
    pm->pt_count = pts;
    pm->next_pt = 0u;
    pm->shift = shift;
    if (ov) {
        for (uint8_t i = 0u; i < ov->term_count && i < IR_MORPH_MAX_TERMS; ++i) {
            if (ov->key[i] == 0u || ov->key[i] > key_count || ov->weight[i] == 0) continue;
            pm->key[pm->n] = (uint8_t)(ov->key[i] - 1u);
            pm->weight[pm->n++] = ov->weight[i];
        }
    }
    *pos_io = pos + bytes;
    return true;
}

/* 絶対座標のジオメトリ命令 1 つの座標を out[24] へ写し、差分を足す。対象外の命令なら 0 を返す。 */
static size_t morph_geom_op(path_morph_t *pm, uint8_t op, const uint8_t *ir_buf, size_t ir_len, size_t pos, uint8_t out[24]) {
    size_t npts = (op == IR_OP_MOVE_TO || op == IR_OP_LINE_TO) ? 1u
                : (op == IR_OP_QUAD_TO) ? 2u : (op == IR_OP_CUBIC_TO) ? 3u : 0u;
    if (npts == 0u || pos + npts * 8u > ir_len) return 0u;
    for (size_t i = 0u; i < npts; ++i) {
        q16_16_t q[2];
        memcpy(q, ir_buf + pos + i * 8u, 8u);
        if (pm->next_pt < pm->pt_count) {
            int64_t sx = 0, sy = 0;
            for (uint8_t t = 0u; t < pm->n; ++t) {
                int16_t d[2];
                memcpy(d, pm->deltas + ((size_t)pm->key[t] * pm->pt_count + pm->next_pt) * 4u, 4u);
                sx += (int64_t)pm->weight[t] * d[0];
                sy += (int64_t)pm->weight[t] * d[1];
            }
            /* 重み Q16.16 x 差分 (Q16.16 >> shift)。4 項でも 2^49 未満なので桁あふれしない */
            int64_t div = (int64_t)1 << (16u - pm->shift);
            sx = sx / div + q[0];
            sy = sy / div + q[1];
            q[0] = (sx > INT32_MAX) ? INT32_MAX : (sx < INT32_MIN) ? INT32_MIN : (q16_16_t)sx;
            q[1] = (sy > INT32_MAX) ? INT32_MAX : (sy < INT32_MIN) ? INT32_MIN : (q16_16_t)sy;
            pm->next_pt++;
        }
        memcpy(out + i * 8u, q, 8u);
    }
    return npts * 8u;
}

/* IR_OP_PATH_DASH を読む。dash が NULL なら読み飛ばすだけ。scale = パス座標 -> 画面 */
static bool read_path_dash(const uint8_t *ir_buf, size_t ir_len, size_t *pos_io,
                           const ir_node_path_payload_t *ov, float scale, path_dash_t *dash) {
    size_t pos = *pos_io;
    if (pos + 5u > ir_len) return false;
    uint8_t count = ir_buf[pos++];
    if (count > IR_MAX_DASH_ENTRIES || (count & 1u) || (size_t)count * 4u + 4u > ir_len - pos) return false;
    if (dash) {
        q16_16_t q;
        memcpy(&q, ir_buf + pos, 4u);
        if (ov && (ov->flags & IR_PATH_FLAG_DASH_OFFSET)) q = ov->dash_offset;
        dash->offset = Q16_16_TO_FLOAT(q) * scale;
        dash->total = 0.0f;
        for (uint8_t i = 0u; i < count; ++i) {
            memcpy(&q, ir_buf + pos + 4u + (size_t)i * 4u, 4u);
            dash->pat[i] = (q > 0) ? Q16_16_TO_FLOAT(q) * scale : 0.0f;
            dash->total += dash->pat[i];
        }
        /* 1 周期が画面で 0.05px 未満なら実線と区別がつかない */
        dash->count = (dash->total > 0.05f) ? count : 0u;
    }
    *pos_io = pos + 4u + (size_t)count * 4u;
    return true;
}

typedef struct {
    path_builder_t         *pb;
    const ir_matrix2d_t    *active_xform;
    const viewport_xform_t *vp;
    q16_16_t ir_cur_x, ir_cur_y;
    q16_16_t ir_start_x, ir_start_y;
    float    cur_x, cur_y;
    float    start_x, start_y;
    bool     has_subpath;
    bool     subpath_closed;
} render_geom_state_t;

static bool exec_render_geom_op(
    uint8_t op,
    const uint8_t *ir_buf,
    size_t limit_len,
    size_t *pos_io,
    q16_16_t off_x,
    q16_16_t off_y,
    render_geom_state_t *gs
) {
    size_t pos = *pos_io;
    switch (op) {
        case IR_OP_MOVE_TO:
        case IR_OP_REL_MOVE_TO: {
            q16_16_t qx, qy;
            if (op == IR_OP_MOVE_TO) {
                if (pos + 8u > limit_len) return false;
                memcpy(&qx, ir_buf + pos, 4); pos += 4;
                memcpy(&qy, ir_buf + pos, 4); pos += 4;
            } else {
                if (pos + 4u > limit_len) return false;
                int16_t dx, dy;
                memcpy(&dx, ir_buf + pos, 2); pos += 2;
                memcpy(&dy, ir_buf + pos, 2); pos += 2;
                qx = q16_add_sat(gs->ir_cur_x, q10_6_to_q16(dx));
                qy = q16_add_sat(gs->ir_cur_y, q10_6_to_q16(dy));
            }
            if (gs->has_subpath && !gs->subpath_closed) {
                pb_add_line(gs->pb, gs->cur_x, gs->cur_y, gs->start_x, gs->start_y, false);
            }
            gs->ir_cur_x = gs->ir_start_x = qx;
            gs->ir_cur_y = gs->ir_start_y = qy;
            transform_to_screen(gs->active_xform, gs->vp,
                                q16_add_sat(qx, off_x), q16_add_sat(qy, off_y),
                                &gs->cur_x, &gs->cur_y);
            gs->start_x = gs->cur_x;
            gs->start_y = gs->cur_y;
            gs->has_subpath = true;
            gs->subpath_closed = false;
            gs->pb->next_seg_subpath_start = true;
            gs->pb->subpath_seg = gs->pb->seg_count;
            *pos_io = pos;
            return true;
        }
        case IR_OP_LINE_TO:
        case IR_OP_REL_LINE_TO: {
            q16_16_t qx, qy;
            if (op == IR_OP_LINE_TO) {
                if (pos + 8u > limit_len) return false;
                memcpy(&qx, ir_buf + pos, 4); pos += 4;
                memcpy(&qy, ir_buf + pos, 4); pos += 4;
            } else {
                if (pos + 4u > limit_len) return false;
                int16_t dx, dy;
                memcpy(&dx, ir_buf + pos, 2); pos += 2;
                memcpy(&dy, ir_buf + pos, 2); pos += 2;
                qx = q16_add_sat(gs->ir_cur_x, q10_6_to_q16(dx));
                qy = q16_add_sat(gs->ir_cur_y, q10_6_to_q16(dy));
            }
            float nx, ny;
            transform_to_screen(gs->active_xform, gs->vp,
                                q16_add_sat(qx, off_x), q16_add_sat(qy, off_y),
                                &nx, &ny);
            if (!gs->has_subpath) {
                gs->ir_start_x = gs->ir_cur_x = qx;
                gs->ir_start_y = gs->ir_cur_y = qy;
                gs->start_x = gs->cur_x = nx;
                gs->start_y = gs->cur_y = ny;
                gs->has_subpath = true;
            } else {
                pb_add_line(gs->pb, gs->cur_x, gs->cur_y, nx, ny, true);
                gs->ir_cur_x = qx;
                gs->ir_cur_y = qy;
                gs->cur_x = nx;
                gs->cur_y = ny;
            }
            *pos_io = pos;
            return true;
        }
        case IR_OP_QUAD_TO:
        case IR_OP_REL_QUAD_TO: {
            q16_16_t qx1, qy1, qx2, qy2;
            if (op == IR_OP_QUAD_TO) {
                if (pos + 16u > limit_len) return false;
                memcpy(&qx1, ir_buf + pos, 4); pos += 4;
                memcpy(&qy1, ir_buf + pos, 4); pos += 4;
                memcpy(&qx2, ir_buf + pos, 4); pos += 4;
                memcpy(&qy2, ir_buf + pos, 4); pos += 4;
            } else {
                if (pos + 8u > limit_len) return false;
                int16_t d1x, d1y, d2x, d2y;
                memcpy(&d1x, ir_buf + pos, 2); pos += 2;
                memcpy(&d1y, ir_buf + pos, 2); pos += 2;
                memcpy(&d2x, ir_buf + pos, 2); pos += 2;
                memcpy(&d2y, ir_buf + pos, 2); pos += 2;
                qx1 = q16_add_sat(gs->ir_cur_x, q10_6_to_q16(d1x));
                qy1 = q16_add_sat(gs->ir_cur_y, q10_6_to_q16(d1y));
                qx2 = q16_add_sat(gs->ir_cur_x, q10_6_to_q16(d2x));
                qy2 = q16_add_sat(gs->ir_cur_y, q10_6_to_q16(d2y));
            }
            float x1, y1, x2, y2;
            transform_to_screen(gs->active_xform, gs->vp,
                                q16_add_sat(qx1, off_x), q16_add_sat(qy1, off_y),
                                &x1, &y1);
            transform_to_screen(gs->active_xform, gs->vp,
                                q16_add_sat(qx2, off_x), q16_add_sat(qy2, off_y),
                                &x2, &y2);
            if (!gs->has_subpath) {
                gs->ir_start_x = gs->ir_cur_x = qx2;
                gs->ir_start_y = gs->ir_cur_y = qy2;
                gs->start_x = gs->cur_x = x2;
                gs->start_y = gs->cur_y = y2;
                gs->has_subpath = true;
            } else {
                float c1x = gs->cur_x + (2.0f / 3.0f) * (x1 - gs->cur_x);
                float c1y = gs->cur_y + (2.0f / 3.0f) * (y1 - gs->cur_y);
                float c2x = x2 + (2.0f / 3.0f) * (x1 - x2);
                float c2y = y2 + (2.0f / 3.0f) * (y1 - y2);
                pb_flatten_cubic(gs->pb, gs->cur_x, gs->cur_y, c1x, c1y, c2x, c2y, x2, y2, true);
                gs->ir_cur_x = qx2;
                gs->ir_cur_y = qy2;
                gs->cur_x = x2;
                gs->cur_y = y2;
            }
            *pos_io = pos;
            return true;
        }
        case IR_OP_CUBIC_TO:
        case IR_OP_REL_CUBIC_TO: {
            q16_16_t qx1, qy1, qx2, qy2, qx3, qy3;
            if (op == IR_OP_CUBIC_TO) {
                if (pos + 24u > limit_len) return false;
                memcpy(&qx1, ir_buf + pos, 4); pos += 4;
                memcpy(&qy1, ir_buf + pos, 4); pos += 4;
                memcpy(&qx2, ir_buf + pos, 4); pos += 4;
                memcpy(&qy2, ir_buf + pos, 4); pos += 4;
                memcpy(&qx3, ir_buf + pos, 4); pos += 4;
                memcpy(&qy3, ir_buf + pos, 4); pos += 4;
            } else {
                if (pos + 12u > limit_len) return false;
                int16_t d1x, d1y, d2x, d2y, d3x, d3y;
                memcpy(&d1x, ir_buf + pos, 2); pos += 2;
                memcpy(&d1y, ir_buf + pos, 2); pos += 2;
                memcpy(&d2x, ir_buf + pos, 2); pos += 2;
                memcpy(&d2y, ir_buf + pos, 2); pos += 2;
                memcpy(&d3x, ir_buf + pos, 2); pos += 2;
                memcpy(&d3y, ir_buf + pos, 2); pos += 2;
                qx1 = q16_add_sat(gs->ir_cur_x, q10_6_to_q16(d1x));
                qy1 = q16_add_sat(gs->ir_cur_y, q10_6_to_q16(d1y));
                qx2 = q16_add_sat(gs->ir_cur_x, q10_6_to_q16(d2x));
                qy2 = q16_add_sat(gs->ir_cur_y, q10_6_to_q16(d2y));
                qx3 = q16_add_sat(gs->ir_cur_x, q10_6_to_q16(d3x));
                qy3 = q16_add_sat(gs->ir_cur_y, q10_6_to_q16(d3y));
            }
            float x1, y1, x2, y2, x3, y3;
            transform_to_screen(gs->active_xform, gs->vp,
                                q16_add_sat(qx1, off_x), q16_add_sat(qy1, off_y),
                                &x1, &y1);
            transform_to_screen(gs->active_xform, gs->vp,
                                q16_add_sat(qx2, off_x), q16_add_sat(qy2, off_y),
                                &x2, &y2);
            transform_to_screen(gs->active_xform, gs->vp,
                                q16_add_sat(qx3, off_x), q16_add_sat(qy3, off_y),
                                &x3, &y3);
            if (!gs->has_subpath) {
                gs->ir_start_x = gs->ir_cur_x = qx3;
                gs->ir_start_y = gs->ir_cur_y = qy3;
                gs->start_x = gs->cur_x = x3;
                gs->start_y = gs->cur_y = y3;
                gs->has_subpath = true;
            } else {
                pb_flatten_cubic(gs->pb, gs->cur_x, gs->cur_y, x1, y1, x2, y2, x3, y3, true);
                gs->ir_cur_x = qx3;
                gs->ir_cur_y = qy3;
                gs->cur_x = x3;
                gs->cur_y = y3;
            }
            *pos_io = pos;
            return true;
        }
        case IR_OP_CLOSE_PATH: {
            if (gs->has_subpath && !gs->subpath_closed) {
                if (fabsf(gs->cur_x - gs->start_x) > 1e-4f || fabsf(gs->cur_y - gs->start_y) > 1e-4f) {
                    pb_add_line(gs->pb, gs->cur_x, gs->cur_y, gs->start_x, gs->start_y, true);
                }
                if (gs->pb->seg_count > gs->pb->subpath_seg && gs->pb->dash.count == 0u) {
                    gs->pb->ctx->stroke_segs[gs->pb->seg_count - 1u].flags |= SVG_SEG_FLAG_SUBPATH_CLOSE;
                }
                gs->ir_cur_x = gs->ir_start_x;
                gs->ir_cur_y = gs->ir_start_y;
                gs->cur_x = gs->start_x;
                gs->cur_y = gs->start_y;
                gs->subpath_closed = true;
                gs->pb->next_seg_subpath_start = true;
                gs->pb->subpath_seg = gs->pb->seg_count;
            }
            *pos_io = pos;
            return true;
        }
        default:
            return false;
    }
}

/* =========================================================================
 * 途中の画素の控え (pool)
 * ========================================================================= */
static void *pool_take(svg_render_scratch_t *ctx, size_t bytes) {
    uint8_t *base = ctx->pool + ((16u - ((uintptr_t)ctx->pool & 15u)) & 15u); /* malloc の場所は 16 バイトにそろわないことがある */
    bytes = (bytes + 15u) & ~(size_t)15u;
    if (ctx->pool_used + bytes > SVG_RENDER_POOL_BYTES) {
        if (ctx->may_split) ctx->want_split = true;
        return NULL;
    }
    uint8_t *p = base + ctx->pool_used;
    ctx->pool_used += (uint32_t)bytes;
    return p;
}

/* =========================================================================
 * まとめて掛ける不透明度 (IR_OP_PUSH_GROUP)
 * ========================================================================= */
#define SVG_RENDER_GROUP_MIN_ROWS 4u /* これより細くなるなら、外側から行を減らす */

static void group_save(const render_target_t *rt, svg_render_group_t *g) {
    for (uint32_t y = g->y0; y < g->y1; ++y) {
        memcpy(g->back + (size_t)(y - g->y0) * g->stride,
               rt->fb + (size_t)(y - rt->band_y) * (size_t)rt->stride_px + g->x0, (size_t)(g->x1 - g->x0) * 2u);
    }
}

/* 下地を控える。場所がなく、行を減らしてやり直せるなら false。
 * 控えが入りきらないときは行を分け、rt を最初の分だけに狭める (続きは group_close が始める) */
static bool group_open(svg_render_scratch_t *ctx, render_target_t *rt, const svg_path_box_t *box,
                       uint32_t opacity, uint8_t *io_each, svg_render_group_t *g) {
    memset(g, 0, sizeof(*g));
    g->pool_mark = ctx->pool_used;
    g->outer = *io_each;
    g->opacity = (uint8_t)opacity;
    if (opacity < 255u && !(box && (box->flags & SVG_PATH_BOX_APART))) {
        int32_t x0 = rt->clip_x0, x1 = rt->clip_x1, y0 = rt->clip_y0, y1 = rt->clip_y1;
        if (box) {
            if (box->x0 > x0) x0 = box->x0;
            if (box->x1 < x1) x1 = box->x1;
            if (box->y0 > y0) y0 = box->y0;
            if (box->y1 < y1) y1 = box->y1;
        }
        if (x0 >= x1 || y0 >= y1) return true;
        g->skip = (uint8_t)(x0 & 7);
        x0 &= ~7; /* 8 画素ずつの命令が使えるように、画面と並びをそろえる */
        const uint32_t stride = (uint32_t)(x1 - x0 + 7) & ~7u;
        uint32_t rows = (uint32_t)(y1 - y0);
        const uint32_t room = SVG_RENDER_POOL_BYTES - ctx->pool_used;
        if (rows * stride * 2u > room) {
            /* 中身にもグループやマスクがあるかもしれないので、少し残す */
            const uint32_t fit = room / 4u * 3u / (stride * 2u);
            if (fit >= SVG_RENDER_GROUP_MIN_ROWS || (fit > 0u && !ctx->may_split)) rows = fit;
        }
        g->back = (uint16_t *)pool_take(ctx, (size_t)stride * rows * 2u);
        if (g->back) {
            g->x0 = (uint16_t)x0; g->x1 = (uint16_t)x1;
            g->y0 = (uint16_t)y0; g->y1 = (uint16_t)((uint32_t)y0 + rows);
            g->stride = (uint16_t)stride;
            g->rows = (uint16_t)rows;
            g->next_y = g->y1;
            g->end_y = (uint16_t)y1;
            g->clip_y0 = rt->clip_y0;
            g->clip_y1 = rt->clip_y1;
            if (g->next_y < g->end_y) {
                rt->clip_y0 = g->y0;
                rt->clip_y1 = g->y1;
            }
            group_save(rt, g);
            return true;
        }
        if (ctx->want_split) return false;
    }
    *io_each = (uint8_t)div255_exact((uint32_t)*io_each * opacity + 127u);
    return true;
}

/* 中身を描き終えた。行が残っていれば、次の分を控えて true を返す (中身をもう 1 度描く) */
static bool group_close(svg_render_scratch_t *ctx, render_target_t *rt, uint8_t *io_each, svg_render_group_t *g) {
    if (g->back) {
        for (uint32_t y = g->y0; y < g->y1; ++y) {
            /* 範囲の外は、ほかのコアが描いているかもしれないので書かない */
            svg_fx_lerp(rt->fb + (size_t)(y - rt->band_y) * (size_t)rt->stride_px + g->x0 + g->skip,
                        g->back + (size_t)(y - g->y0) * g->stride + g->skip, (size_t)(g->x1 - g->x0) - g->skip, g->opacity,
                        (uint32_t)g->x0 + g->skip, y, ctx->dither, rt->swap);
        }
        if (g->next_y < g->end_y) { /* 残りの行のために、中身をもう 1 度描く */
            g->y0 = g->next_y;
            g->y1 = (uint16_t)((g->end_y - g->y0 > g->rows) ? g->y0 + g->rows : g->end_y);
            g->next_y = g->y1;
            rt->clip_y0 = g->y0;
            rt->clip_y1 = g->y1;
            group_save(rt, g);
            return true;
        }
        rt->clip_y0 = g->clip_y0;
        rt->clip_y1 = g->clip_y1;
    }
    *io_each = g->outer;
    ctx->pool_used = g->pool_mark;
    return false;
}

/* =========================================================================
 * マスク: 絵の明るさを濃さにする
 * ========================================================================= */
/* 明るさ (54 R + 183 G + 19 B + 128) >> 8 の R, G, B は、5, 6, 5 bit を 8 bit に延ばした値。
 * G = 32 gh + 4 gl + (gh >> 1) (gh, gl は上の 3 bit と下の 3 bit) なので、画素の上の 8 bit と下の 8 bit に分けて表を引ける */
#define LUM_HI(i) (uint16_t)(54u * (((i) >> 3 << 3) | ((i) >> 5)) + 183u * (32u * ((i) & 7u) + (((i) & 7u) >> 1)))
#define LUM_LO(i) (uint16_t)(732u * ((i) >> 5) + 19u * ((((i) & 31u) << 3) | (((i) & 31u) >> 2)))
#define LUM_4(f, i)  f(i), f((i) + 1u), f((i) + 2u), f((i) + 3u)
#define LUM_16(f, i) LUM_4(f, i), LUM_4(f, (i) + 4u), LUM_4(f, (i) + 8u), LUM_4(f, (i) + 12u)
#define LUM_64(f, i) LUM_16(f, i), LUM_16(f, (i) + 16u), LUM_16(f, (i) + 32u), LUM_16(f, (i) + 48u)
static const uint16_t k_lum_hi[256] = { LUM_64(LUM_HI, 0u), LUM_64(LUM_HI, 64u), LUM_64(LUM_HI, 128u), LUM_64(LUM_HI, 192u) };
static const uint16_t k_lum_lo[256] = { LUM_64(LUM_LO, 0u), LUM_64(LUM_LO, 64u), LUM_64(LUM_LO, 128u), LUM_64(LUM_LO, 192u) };

/* 列 [x0, x1) の絵 pic を濃さ dst にする。outer は外側のマスク (なければ NULL) */
static void mask_from_picture(uint8_t *dst, const uint16_t *pic, const uint8_t *outer, uint32_t x0, uint32_t x1) {
    if (!outer) {
        for (uint32_t x = x0; x < x1; ++x) {
            const uint32_t p = pic[x];
            dst[x] = (uint8_t)(((uint32_t)k_lum_hi[p >> 8] + k_lum_lo[p & 0xFFu] + 128u) >> 8);
        }
        return;
    }
    for (uint32_t x = x0; x < x1; ++x) {
        const uint32_t p = pic[x];
        const uint32_t lum = ((uint32_t)k_lum_hi[p >> 8] + k_lum_lo[p & 0xFFu] + 128u) >> 8;
        dst[x] = (uint8_t)div255_exact(lum * (uint32_t)outer[x] + 127u);
    }
}

/* pos は命令の次。end は POP_GROUP の位置。taken: ノードの不透明度をここで使った */
static bool read_group(const uint8_t *ir_buf, size_t ir_len, size_t pos, const svg_render_node_table_t *nt, uint16_t node,
                       uint32_t *opacity, size_t *end, bool *taken) {
    if (pos + 4u > ir_len) return false;
    uint16_t len;
    memcpy(&len, ir_buf + pos + 2u, 2u);
    *opacity = ir_buf[pos];
    *end = pos + 4u + len;
    *taken = (ir_buf[pos + 1u] & IR_GROUP_NODE_OPACITY) != 0u;
    if (*end >= ir_len || ir_buf[*end] != IR_OP_POP_GROUP) return false;
    if (*taken && node > 0u && node < IR_MAX_NODES && nt->style_override[node] && (nt->styles[node].mask & IR_STYLE_MASK_OPACITY)) {
        *opacity = nt->styles[node].opacity_u8;
    }
    return true;
}

/* =========================================================================
 * フィルター (IR_OP_FILTER)
 * ========================================================================= */
typedef struct {
    uint8_t  layer_count;
    uint8_t  param_count;
    uint8_t  flags;
    ir_matrix2d_t matrix;
    q16_16_t region[4];
    float    val[IR_MAX_FILTER_PARAMS + 1u]; /* [0] = 0 */
    ir_filter_layer_t layer[IR_MAX_FILTER_LAYERS];
    size_t   body, end; /* 中身の始まりと、END_FILTER の位置 */
} filter_def_t;

/* pos は命令の次。ov があれば値を置き換える */
static bool read_filter(const uint8_t *ir_buf, size_t ir_len, size_t pos, const ir_node_path_payload_t *ov, filter_def_t *out) {
    ir_filter_head_t h;
    if (pos + sizeof(h) > ir_len) return false;
    memcpy(&h, ir_buf + pos, sizeof(h));
    pos += sizeof(h);
    if (h.layer_count > IR_MAX_FILTER_LAYERS || h.param_count > IR_MAX_FILTER_PARAMS ||
        pos + (size_t)h.param_count * 4u + (size_t)h.layer_count * sizeof(ir_filter_layer_t) + h.byte_len + 1u > ir_len) {
        return false;
    }
    out->layer_count = h.layer_count;
    out->param_count = h.param_count;
    out->flags = h.flags;
    out->matrix = h.matrix;
    memcpy(out->region, h.region, sizeof(out->region));
    out->val[0] = 0.0f;
    for (uint32_t i = 0u; i < h.param_count; ++i, pos += 4u) {
        q16_16_t q;
        memcpy(&q, ir_buf + pos, 4u);
        out->val[i + 1u] = Q16_16_TO_FLOAT(q);
    }
    if (ov) {
        for (uint32_t i = 0u; i < ov->term_count; ++i) {
            if (ov->key[i] > 0u && ov->key[i] <= h.param_count) out->val[ov->key[i]] = Q16_16_TO_FLOAT(ov->weight[i]);
        }
    }
    memcpy(out->layer, ir_buf + pos, (size_t)h.layer_count * sizeof(ir_filter_layer_t));
    pos += (size_t)h.layer_count * sizeof(ir_filter_layer_t);
    for (uint32_t i = 0u; i < h.layer_count; ++i) {
        const ir_filter_layer_t *l = &out->layer[i];
        const uint8_t n = h.param_count;
        if (l->sx > n || l->sy > n || l->dx > n || l->dy > n || l->scale > n || l->fx > n || l->fy > n ||
            l->seed > n || l->gain > n || l->bias > n) return false;
    }
    out->body = pos;
    out->end = pos + h.byte_len;
    return ir_buf[out->end] == IR_OP_END_FILTER;
}

/* フィルターの座標 -> 画面。x' = m[0] x + m[2] y + m[4], y' = m[1] x + m[3] y + m[5] */
static void filter_to_screen(const filter_def_t *f, const ir_matrix2d_t *node, const viewport_xform_t *vp, float m[6]) {
    const ir_matrix2d_t a = matrix_mul_q16(node, &f->matrix);
    m[0] = Q16_16_TO_FLOAT(a.a) * vp->scale;
    m[1] = Q16_16_TO_FLOAT(a.b) * vp->scale;
    m[2] = Q16_16_TO_FLOAT(a.c) * vp->scale;
    m[3] = Q16_16_TO_FLOAT(a.d) * vp->scale;
    m[4] = Q16_16_TO_FLOAT(a.tx) * vp->scale + vp->off_x;
    m[5] = Q16_16_TO_FLOAT(a.ty) * vp->scale + vp->off_y;
}

/* 1 枚の見せ方を、画面の画素で表したもの */
typedef struct {
    bool     blurred;
    float    dx, dy;
    uint32_t shift;         /* 2^shift 分の 1 に縮めてぼかす */
    float    sx, sy;        /* 縮めた絵での標準偏差 */
    float    reach_x, reach_y; /* ぼかしが届く画素数 */
    float    warp;          /* ゆがみで動く画素数の上限 */
} filter_plan_t;

/*
 * ぼかした絵は細かい模様を持たないので、縮めて作っても見た目は変わらない。
 * 線と塗りの形から描くので、縮めた絵の 1 画素は元の形の面積の平均にちょうどなる。
 * その平均で分散が 1/12、戻すときの直線補間で 1/6 (縮めた画素が単位) だけ余分にぼけるので、先に引いておく。
 */
static void plan_shift(filter_plan_t *p, float sx, float sy, uint32_t shift) {
    const float k = 1.0f / (float)(1u << shift), extra = shift ? 0.25f : 0.0f;
    sx *= k;
    sy *= k;
    p->shift = shift;
    p->sx = (sx * sx > extra) ? sqrtf(sx * sx - extra) : 0.0f;
    p->sy = (sy * sy > extra) ? sqrtf(sy * sy - extra) : 0.0f;
    p->reach_x = (ceilf(p->sx * 3.0f) + 1.5f) * (float)(1u << shift);
    p->reach_y = (ceilf(p->sy * 3.0f) + 1.5f) * (float)(1u << shift);
}

static void plan_layer(const filter_def_t *f, const ir_filter_layer_t *l, const float m[6], filter_plan_t *p) {
    memset(p, 0, sizeof(*p));
    const float dx = f->val[l->dx], dy = f->val[l->dy], sx = fabsf(f->val[l->sx]), sy = fabsf(f->val[l->sy]);
    p->dx = m[0] * dx + m[2] * dy;
    p->dy = m[1] * dx + m[3] * dy;
    const float ux = sqrtf(m[0] * m[0] * sx * sx + m[2] * m[2] * sy * sy);
    const float uy = sqrtf(m[1] * m[1] * sx * sx + m[3] * m[3] * sy * sy);
    if (l->octaves > 0u) {
        const float s = fabsf(f->val[l->scale]) * 0.5f;
        const float wx = fabsf(m[0]) + fabsf(m[2]), wy = fabsf(m[1]) + fabsf(m[3]);
        p->warp = s * ((wx > wy) ? wx : wy);
    }
    if (ux < 0.3f && uy < 0.3f) return; /* 見えないほど小さい */
    p->blurred = true;
    const float least = (ux < uy) ? ux : uy, most = (ux < uy) ? uy : ux;
    uint32_t shift = 0u;
    while (shift < 6u && (least * 0.5f >= 1.6f * (float)(1u << shift) || most > 10.0f * (float)(1u << shift))) shift++;
    plan_shift(p, ux, uy, shift);
}

/* 縮める倍率を決め直す */
static void plan_again(const filter_def_t *f, const ir_filter_layer_t *l, const float m[6], uint32_t shift, filter_plan_t *p) {
    plan_layer(f, l, m, p);
    const float sx = f->val[l->sx], sy = f->val[l->sy];
    plan_shift(p, sqrtf(m[0] * m[0] * sx * sx + m[2] * m[2] * sy * sy), sqrtf(m[1] * m[1] * sx * sx + m[3] * m[3] * sy * sy), shift);
}

/* -------------------------------------------------------------------------
 * ゆがみ (feTurbulence + feDisplacementMap)
 *
 * 仕様は「結果の点 p の色 = 元の点 p + s (n(p) - 0.5) の色」。画素ごとに計算すると、
 * 全画素でノイズが要り、縁もぎざぎざになる。ここでは形のほうを逆向きに動かす:
 *   元の点 q は p = q - s (n(q) - 0.5) へ行く (n の変化がゆるやかなら同じ)。
 * ノイズを計算するのは線の上の点だけで、縁は普通の図形と同じになめらかになる。
 * ------------------------------------------------------------------------- */
typedef struct fx_warp {
    const svg_fx_noise_t *noise;
    svg_fx_noise_t *own;    /* 作業場所で作った表。中にある別のゆがみが作り替えるので、使う前に確かめる。NULL なら変わらない表 */
    float    seed;
    uint8_t  channels;      /* ir_filter_layer_t の noise */
    float    inv[6];        /* 画面 -> ノイズの座標 */
    float    mx[4];         /* ノイズの値 -> 画面のずれ */
    uint32_t octaves;
    bool     turbulence;
    float    step;          /* 線を刻む長さ (画素) */
    float    pad;           /* 動く画素数の上限 */
} fx_warp_t;

static const svg_fx_noise_t *find_noise(const svg_fx_noise_t *tables, float seed, uint32_t noise) {
    for (uint32_t i = 0u; tables && i < SVG_RENDER_NOISE_TABLES; ++i) {
        if (svg_fx_noise_is(&tables[i], (int32_t)seed, (noise >> 1) & 3u, (noise >> 3) & 3u)) return &tables[i];
    }
    return NULL;
}

/* この画面で使う乱数表を用意する。描く前に呼ぶ。入りきらない分は、描くときに作業場所で作る */
static void keep_noise(svg_renderer_ctx_t *ctx, float seed, uint32_t noise) {
    const svg_fx_noise_t *found = find_noise(ctx->noises, seed, noise);
    uint32_t at = found ? (uint32_t)(found - ctx->noises) : 0u;
    if (!found) {
        for (uint32_t i = 1u; i < SVG_RENDER_NOISE_TABLES; ++i) {
            if (ctx->noise_clock - ctx->noise_used[i] > ctx->noise_clock - ctx->noise_used[at]) at = i;
        }
        if (ctx->noises[at].ready && ctx->noise_used[at] == ctx->noise_clock) return;
        svg_fx_noise_init(&ctx->noises[at], seed, (noise >> 1) & 3u, (noise >> 3) & 3u);
    }
    ctx->noise_used[at] = ctx->noise_clock;
}

static bool warp_set(fx_warp_t *w, svg_render_scratch_t *ctx, const filter_def_t *f, const ir_filter_layer_t *l,
                     const float m[6], const filter_plan_t *p) {
    const float det = m[0] * m[3] - m[2] * m[1];
    if (l->octaves == 0u || p->warp < 0.05f || fabsf(det) < 1e-9f) return false;
    w->noise = find_noise(ctx->noises, f->val[l->seed], l->noise);
    w->own = w->noise ? NULL : &ctx->noise;
    w->seed = f->val[l->seed];
    w->channels = (uint8_t)l->noise;
    if (w->own) w->noise = w->own;
    w->octaves = (l->octaves > 6u) ? 6u : l->octaves;
    w->turbulence = (l->noise & 1u) != 0u;
    const float fx = fabsf(f->val[l->fx]), fy = fabsf(f->val[l->fy]), id = 1.0f / det;
    w->inv[0] = m[3] * id * fx;
    w->inv[2] = -m[2] * id * fx;
    w->inv[4] = (m[2] * m[5] - m[3] * m[4]) * id * fx;
    w->inv[1] = -m[1] * id * fy;
    w->inv[3] = m[0] * id * fy;
    w->inv[5] = (m[1] * m[4] - m[0] * m[5]) * id * fy;
    const float s = f->val[l->scale];
    for (uint32_t i = 0u; i < 4u; ++i) w->mx[i] = m[i] * s;
    w->pad = p->warp + 1.0f;
    /* 刻んだ線と本当の位置との差は、刻みの長さの 2 乗に比例する。測ると、ほとんどの点で
     * 0.27 * ずれの幅 * (目盛りの細かさ * 刻み)^2 * (2^重ね - 1) 画素に収まる。曲線を折れ線に直すときと同じくらいの 0.2 画素を許す */
    float most = 0.0f;
    for (uint32_t i = 0u; i < 4u; ++i) if (fabsf(w->inv[i]) > most) most = fabsf(w->inv[i]);
    w->step = sqrtf(0.2f / (0.54f * p->warp * most * most * (float)((1u << w->octaves) - 1u) + 1e-9f));
    if (w->step < 2.0f) w->step = 2.0f;
    if (w->step > 24.0f) w->step = 24.0f;
    return true;
}

static void warp_point(const fx_warp_t *w, float x, float y, float *ox, float *oy) {
    float n[2];
    svg_fx_noise(w->noise, w->inv[0] * x + w->inv[2] * y + w->inv[4], w->inv[1] * x + w->inv[3] * y + w->inv[5],
                 w->octaves, w->turbulence, n);
    n[0] -= 0.5f;
    n[1] -= 0.5f;
    *ox = x - (w->mx[0] * n[0] + w->mx[2] * n[1]);
    *oy = y - (w->mx[1] * n[0] + w->mx[3] * n[1]);
}

/* 絵を重ねるときに使う行。線分の置き場はいま空いている */
typedef uint16_t fx_row_t[SVG_RENDER_MAX_WIDTH];
typedef struct {
    fx_row_t src[2][4]; /* 絵の 2 行を、画面の画素まで横に引き伸ばしたもの */
    fx_row_t out[4];    /* svg_fx_mix に渡す面 */
} fx_rows_t;
IR_STATIC_ASSERT(sizeof(((svg_render_scratch_t *)0)->stroke_segs) >= sizeof(fx_rows_t) + 16u + 32u, filter_rows_fit);

static inline fx_rows_t *fx_rows(svg_render_scratch_t *ctx) {
    return (fx_rows_t *)(void *)(((uintptr_t)ctx->stroke_segs + 15u) & ~(uintptr_t)15u);
}

/* 絵の行 vi を、画面の画素 [cx0, cx1) まで横に引き伸ばす。濃さのある範囲を io_x に返す。なければ false */
static bool fx_stretch(const svg_filter_image_t *im, const uint8_t *row, bool tint, float u0, float du, int32_t u0_q, int32_t du_q,
                       int32_t cx0, int32_t cx1, fx_row_t *out, int32_t io_x[2]) {
    const uint16_t *const px = (const uint16_t *)(const void *)row;
    const int32_t w = im->w, planes = tint ? 1 : 4;
    int32_t t0 = 0, t1 = w - 1;
    if (im->tint) {
        while (t0 < w && row[t0] == 0u) t0++;
        while (t1 > t0 && row[t1] == 0u) t1--;
    } else {
        while (t0 < w && px[4 * t0] == 0u) t0++;
        while (t1 > t0 && px[4 * t1] == 0u) t1--;
    }
    if (t0 == w) return false;
    /* 絵の t0 - 1 から t1 + 1 までにあたる画素 */
    int32_t x0 = ceil_i32(((float)(t0 - 1) - u0) / du), x1 = ceil_i32(((float)(t1 + 1) - u0) / du);
    if (x0 < cx0) x0 = cx0;
    if (x1 > cx1) x1 = cx1;
    if (x0 >= x1) return false;
    for (int32_t k = 0; k < planes; ++k) {
        memset(&out[k][cx0], 0, (size_t)(x0 - cx0) * 2u);
        memset(&out[k][x1], 0, (size_t)(cx1 - x1) * 2u);
    }
    io_x[0] = x0;
    io_x[1] = x1;
    int32_t u = (int32_t)(u0_q + (int64_t)du_q * x0); /* 絵の幅に収まる */
    if (du_q == 0x10000 && (u & 0xFFFF) == 0 && (u >> 16) >= 0 && (u >> 16) + (x1 - x0) <= w) { /* 等倍 */
        const int32_t ui = u >> 16;
        if (im->tint) {
            for (int32_t i = 0; i < x1 - x0; ++i) out[0][x0 + i] = (uint16_t)((row[ui + i] * 257u) >> 1);
        } else {
            const uint16_t *p = px + 4 * ui;
            for (int32_t x = x0; x < x1; ++x, p += 4) {
                for (int32_t k = 0; k < planes; ++k) out[k][x] = p[k];
            }
        }
        return true;
    }
    for (int32_t x = x0; x < x1;) {
        const int32_t ui = u >> 16;
        int32_t run = (int32_t)(((uint32_t)(0x10000 - (u & 0xFFFF)) + (uint32_t)du_q - 1u) / (uint32_t)du_q);
        if (run > x1 - x) run = x1 - x;
        const bool in0 = ui >= 0 && ui < w, in1 = ui + 1 >= 0 && ui + 1 < w;
        for (int32_t k = 0; k < planes; ++k) {
            const uint32_t va = !in0 ? 0u : im->tint ? (row[ui] * 257u) >> 1 : px[4 * ui + k];
            const uint32_t vb = !in1 ? 0u : im->tint ? (row[ui + 1] * 257u) >> 1 : px[4 * (ui + 1) + k];
            /* 値は 63488 までなので、途中の値は 31 bit に収まる。最後に 1 つ余分に足す分だけがあふれ、それは使わない */
            uint32_t q = (va << 15) + (uint32_t)(((int32_t)vb - (int32_t)va) * ((u & 0xFFFF) >> 1));
            const uint32_t s = (vb - va) * (uint32_t)(du_q >> 1);
            uint16_t *o = &out[k][x];
            for (int32_t i = 0; i < run; ++i, q += s) o[i] = (uint16_t)(q >> 15);
        }
        x += run;
        u += du_q * run;
    }
    return true;
}

/* 縮めた絵を、画面 (または別の縮めた絵) の範囲 rt に重ねる。tint なら濃さだけを使い、color で塗る。
 * rt の画素 x は、絵の du * x + u0 番目にあたる。
 *
 * 横の引き伸ばしは絵の 1 行につき 1 度だけで、画面の行ごとには、その 2 行を縦に混ぜるだけで済む */
static SVG_FX_NOINLINE void draw_image(svg_render_scratch_t *ctx, const render_target_t *rt, const svg_filter_image_t *im,
                                       float u0, float v0, float du, bool tint, uint32_t color, uint32_t opacity, float gain, float bias) {
    fx_rows_t *const rows = fx_rows(ctx);
    const uint8_t *pixels = ctx->filter_memory + im->off;
    /* 絵を用意したときと倍率が違いすぎれば描かない。壊れた IR で、途中で viewBox が変わったときだけ起きる。
     * 刻み du_q が 0 になると 0 で割り、大きすぎると絵の位置 (端数 16 bit) があふれる */
    if (!(du >= 1.0f / 1024.0f && du <= 4096.0f && fabsf(u0) <= 30000.0f)) return;
    /* 端数の端数は落とす。どの画素から始めても同じ値になる */
    const int32_t du_q = (int32_t)lrintf(du * 1024.0f) * 64, u0_q = (int32_t)lrintf(u0 * 1024.0f) * 64;
    const bool adjust = gain != 1.0f || bias != 0.0f;
    const int32_t cx0 = rt->clip_x0, cx1 = rt->clip_x1;
    /* 面ごとの、色の係数 (0..32768) と桁。濃さと色つきの絵は 32768 が 1.0 */
    uint32_t scale[4] = { 32768u, 32768u, 32768u, 32768u }, shift[4] = { 15u, 15u, 15u, 15u };
    if (tint) {
        scale[1] = ((color >> 24) * 31744u + 127u) / 255u, shift[1] = 14u;
        scale[2] = (((color >> 16) & 0xFFu) * 32256u + 127u) / 255u, shift[2] = 19u;
        scale[3] = (((color >> 8) & 0xFFu) * 31744u + 127u) / 255u, shift[3] = 18u;
    }
    const uint32_t op = opacity + (opacity >> 7); /* 0..256 */
    int32_t have[2] = { INT32_MIN, INT32_MIN }, span[2][2] = { { 0, 0 }, { 0, 0 } };
    bool full[2] = { false, false };

    for (int32_t y = rt->clip_y0; y < (int32_t)rt->clip_y1; ++y) {
        const float v = v0 + du * (float)y;
        const int32_t vi = floor_i32(v);
        if (vi < -1 || vi >= (int32_t)im->h) continue;
        const uint32_t f = (uint32_t)((v - (float)vi) * 256.0f);
        const uint32_t all = adjust ? 256u : op, part[2] = { ((256u - f) * all) >> 1, (f * all) >> 1 };
        uint32_t weight[2] = { 0u, 0u };
        int32_t x0 = cx1, x1 = cx0;
        for (int32_t i = 0; i < 2; ++i) {
            const int32_t r = vi + i, s = r & 1;
            if (r < 0 || r >= (int32_t)im->h || part[i] == 0u) continue;
            if (have[s] != r) {
                have[s] = r;
                full[s] = fx_stretch(im, pixels + (size_t)r * im->stride, tint, u0, du, u0_q, du_q, cx0, cx1, rows->src[s], span[s]);
            }
            if (!full[s]) continue;
            weight[s] = part[i];
            if (span[s][0] < x0) x0 = span[s][0];
            if (span[s][1] > x1) x1 = span[s][1];
        }
        if (x0 >= x1) continue;
        /* 片方しかなければ、ないほうの重みは 0。中身は読むだけで使わない */
        const uint8_t *cm = rt->has_path_clip ? ensure_clip_row(ctx, y, rt) : NULL;
        const uint8_t *mm = rt->mask_buf ? rt->mask_buf + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->mask_stride : NULL;
        const bool each = cm || mm || adjust;
        const int32_t from = x0 & ~7;
        const size_t blocks = (size_t)((x1 + 7) >> 3) - (size_t)(from >> 3);
        for (uint32_t k = 0u; k < 4u; ++k) {
            svg_fx_between(&rows->out[k][from], &rows->src[0][tint ? 0u : k][from], &rows->src[1][tint ? 0u : k][from], blocks,
                           (weight[0] * scale[k]) >> 15, (weight[1] * scale[k]) >> 15, (k == 0u && !each) ? 23u : shift[k]);
        }

        /* マスク・クリップ・濃さの調整 */
        if (each) {
            for (int32_t x = x0; x < x1; ++x) {
                uint32_t a = rows->out[0][x], k = adjust ? op : 256u;
                if (cm) k = (k * (cm[x] + (uint32_t)(cm[x] >> 7))) >> 8;
                if (mm) k = (k * (mm[x] + (uint32_t)(mm[x] >> 7))) >> 8;
                if (adjust && a > 0u) {
                    float n = (float)a * gain + bias * 32768.0f;
                    n = (n < 0.0f) ? 0.0f : (n > 32768.0f) ? 32768.0f : n;
                    const float r = n / (float)a;
                    a = (uint32_t)n;
                    for (int32_t c = 1; c < 4; ++c) {
                        const float q = (float)rows->out[c][x] * r;
                        rows->out[c][x] = (uint16_t)((q > 65535.0f) ? 65535.0f : q);
                    }
                }
                rows->out[0][x] = (uint16_t)((a * k + 32768u) >> 16);
                if (k < 256u) {
                    for (int32_t c = 1; c < 4; ++c) rows->out[c][x] = (uint16_t)((rows->out[c][x] * k) >> 8);
                }
            }
        }
        svg_fx_mix(rt->fb + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->stride_px, rows->out[0], SVG_RENDER_MAX_WIDTH,
                   (uint32_t)x0, (uint32_t)x1, (uint32_t)y, ctx->dither, rt->swap);
    }
}

/* 範囲を 1 色で塗る (feFlood) */
static SVG_FX_NOINLINE void draw_flood(svg_render_scratch_t *ctx, const render_target_t *rt, uint32_t color, uint32_t opacity) {
    fx_row_t *const out = fx_rows(ctx)->out;
    const uint32_t a8 = div255_exact((color & 0xFFu) * opacity + 127u), a = a8 + (a8 >> 7); /* 0..256 */
    const uint32_t v[4] = { a * 128u, ((color >> 24) * 63488u + 127u) / 255u * a, (((color >> 16) & 0xFFu) * 2016u + 127u) / 255u * a,
                            (((color >> 8) & 0xFFu) * 3968u + 127u) / 255u * a };
    for (int32_t y = rt->clip_y0; y < (int32_t)rt->clip_y1; ++y) {
        const uint8_t *cm = rt->has_path_clip ? ensure_clip_row(ctx, y, rt) : NULL;
        const uint8_t *mm = rt->mask_buf ? rt->mask_buf + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->mask_stride : NULL;
        if (cm || mm || y == (int32_t)rt->clip_y0) {
            for (int32_t x = rt->clip_x0; x < (int32_t)rt->clip_x1; ++x) {
                uint32_t k = 256u;
                if (cm) k = (k * (cm[x] + (uint32_t)(cm[x] >> 7))) >> 8;
                if (mm) k = (k * (mm[x] + (uint32_t)(mm[x] >> 7))) >> 8;
                for (uint32_t c = 0u; c < 4u; ++c) out[c][x] = (uint16_t)(((v[c] >> 8) * k) >> 8);
            }
        }
        svg_fx_mix(rt->fb + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->stride_px, out[0], SVG_RENDER_MAX_WIDTH,
                   rt->clip_x0, rt->clip_x1, (uint32_t)y, ctx->dither, rt->swap);
    }
}

/* 線分を刻み、それぞれの端を動かす。端の行き先は元の位置だけで決まるので、隣の線分とも、別の帯ともつながる */
static void pb_add_warped_line(path_builder_t *pb, float x0, float y0, float x1, float y1, bool for_stroke) {
    const fx_warp_t *w = pb->warp;
    if (pb->dash.count == 0u || !for_stroke) {
        const float pad = ((pb->stroke_pad > 0.0f) ? pb->stroke_pad : 0.0f) + w->pad;
        if (pb_outside(pb, (y0 < y1) ? y0 : y1, (y0 < y1) ? y1 : y0, pad)) return;
    }
    if (w->own) svg_fx_noise_init(w->own, w->seed, (w->channels >> 1) & 3u, (w->channels >> 3) & 3u); /* 同じ表なら何もしない */
    const float dx = x1 - x0, dy = y1 - y0, len = sqrtf(dx * dx + dy * dy);
    const float parts = len / w->step;
    const uint32_t n = (parts < 511.0f) ? (uint32_t)parts + 1u : 512u; /* 整数にする前に比べる */
    float px = pb->warp_to[0], py = pb->warp_to[1];
    if (x0 != pb->warp_at[0] || y0 != pb->warp_at[1]) warp_point(w, x0, y0, &px, &py);
    const float inv = 1.0f / (float)n;
    for (uint32_t i = 1u; i <= n; ++i) {
        const float t = (float)i * inv;
        float qx, qy;
        if (i == n) warp_point(w, x1, y1, &qx, &qy);
        else warp_point(w, x0 + dx * t, y0 + dy * t, &qx, &qy);
        pb_add_segment(pb, px, py, qx, qy, for_stroke);
        px = qx;
        py = qy;
    }
    pb->warp_at[0] = x1;
    pb->warp_at[1] = y1;
    pb->warp_to[0] = px;
    pb->warp_to[1] = py;
}

/* -------------------------------------------------------------------------
 * 取っておく形: 塗る範囲を、行ごとの濃さの変わり目として PSRAM に置き、同じ形をもう一度描くときに使う。
 * 描いている間は読むだけで、作るのは次の svg_renderer_begin_changes の中。どのコアから描いても同じものが見える。
 * ------------------------------------------------------------------------- */
#define SHAPE_FILL   1u
#define SHAPE_STROKE 2u
#define SHAPE_WISHES 64u
#define SHAPE_SEEN   1024u

/* 塗る範囲を決めるもの全部。memcmp で比べるので、詰め物のできない並びにする */
typedef struct {
    uint32_t               start, end;   /* IR の範囲。終わりは DRAW_PATH の次 */
    ir_matrix2d_t          xform;
    viewport_xform_t       vp;
    float                  width, miter; /* 線の幅 (画素) */
    uint8_t                cap, join, fill_rule, parts;
    float                  seed, inv[6], mx[4], step, pad; /* ゆがみ。なければ全部 0 */
    uint8_t                channels, octaves, turbulence, warped;
    ir_node_path_payload_t path;
} shape_key_t;
IR_STATIC_ASSERT(sizeof(shape_key_t) % 4u == 0u && sizeof(shape_key_t) == 140u, shape_key_has_no_padding);

typedef struct {
    shape_key_t key;
    uint32_t    hash;
    uint32_t    used;     /* 最後に使った clock */
    uint32_t    at, size; /* data の中の場所 (4 バイト単位)。size = 0 なら、作れなかった形 */
    int16_t     y0;
    uint16_t    rows;
} shape_t;

/* 描いていて見つからなかった形。2 つのコアが同時に書いて混ざっても、check が合わないので捨てられる */
typedef struct {
    shape_key_t key;
    uint32_t    hash;
    int16_t     y0;
    uint16_t    rows;
    uint32_t    check;
} shape_wish_t;

struct svg_render_shapes {
    uint32_t     clock;
    uint32_t     count;
    uint32_t     scene_id;                     /* どのシーンの形か */
    uint32_t     slot;
    uint32_t     top, cap;                     /* data の使った所と、全体 (4 バイト単位) */
    uint32_t     full_at;                      /* 場所が足りなくなったときの clock。0 なら空きがある */
    uint16_t     index[2u * SVG_RENDER_SHAPES]; /* hash から items の番号 + 1 */
    uint32_t     seen[SHAPE_SEEN];             /* 前に見つからなかった形の hash */
    shape_wish_t wishes[SHAPE_WISHES];
    shape_t      items[SVG_RENDER_SHAPES];
    uint32_t     data[];
};
IR_STATIC_ASSERT(sizeof(struct svg_render_shapes) + 16384u <= SVG_RENDER_SHAPE_MIN_BYTES, shape_tables_fit);

static uint32_t shape_hash(const shape_key_t *k) {
    uint32_t w[sizeof(shape_key_t) / 4u], h = 2166136261u;
    memcpy(w, k, sizeof(w));
    for (size_t i = 0u; i < sizeof(w) / 4u; ++i) {
        h = (h ^ w[i]) * 16777619u;
        h ^= h >> 15;
    }
    return h ? h : 1u;
}

static uint32_t wish_check(const shape_wish_t *w) {
    return (w->hash ^ ((uint32_t)(uint16_t)w->y0 << 16 | w->rows)) * 2654435761u + 1u;
}

static shape_t *shape_find(struct svg_render_shapes *t, const shape_key_t *k, uint32_t hash) {
    const uint32_t n = 2u * SVG_RENDER_SHAPES;
    for (uint32_t i = hash % n; t->index[i] != 0u; i = (i + 1u) % n) {
        shape_t *s = &t->items[t->index[i] - 1u];
        if (s->hash == hash && memcmp(&s->key, k, sizeof(*k)) == 0) return s;
    }
    return NULL;
}

static void shape_index_add(struct svg_render_shapes *t, uint32_t item) {
    const uint32_t n = 2u * SVG_RENDER_SHAPES;
    uint32_t i = t->items[item].hash % n;
    while (t->index[i] != 0u) i = (i + 1u) % n;
    t->index[i] = (uint16_t)(item + 1u);
}

/* 次の begin_changes で作ってもらう */
static void shape_wish(struct svg_render_shapes *t, const shape_key_t *k, uint32_t hash, int32_t y0, int32_t y1) {
    shape_wish_t *w = &t->wishes[hash % SHAPE_WISHES];
    if (w->hash == hash || y0 >= y1) return;
    w->key = *k;
    w->y0 = (int16_t)y0;
    w->rows = (uint16_t)(y1 - y0);
    w->hash = hash;
    w->check = wish_check(w);
}

/* 取っておいた形を探す。なければ、次に作ってもらうために控えて NULL を返す。stroke_px = 0 なら線はない */
static SVG_FX_NOINLINE const shape_t *shape_get(struct svg_render_shapes *t, uint32_t start, uint32_t end, const ir_matrix2d_t *xform,
                                                const viewport_xform_t *vp, const fx_warp_t *w, const ir_node_path_payload_t *path,
                                                bool fills, uint8_t fill_rule, float stroke_px, uint8_t cap, uint8_t join, float miter,
                                                int32_t y0, int32_t y1) {
    shape_key_t k;
    memset(&k, 0, sizeof(k));
    k.start = start;
    k.end = end;
    k.xform = *xform;
    k.vp = *vp;
    k.parts = (uint8_t)((fills ? SHAPE_FILL : 0u) | ((stroke_px > 0.0f) ? SHAPE_STROKE : 0u));
    if (fills) k.fill_rule = fill_rule;
    if (stroke_px > 0.0f) {
        k.width = stroke_px;
        k.miter = miter;
        k.cap = cap;
        k.join = join;
    }
    if (w) {
        k.seed = w->seed;
        memcpy(k.inv, w->inv, sizeof(k.inv));
        memcpy(k.mx, w->mx, sizeof(k.mx));
        k.step = w->step;
        k.pad = w->pad;
        k.channels = w->channels;
        k.octaves = (uint8_t)w->octaves;
        k.turbulence = w->turbulence;
        k.warped = 1u;
    }
    if (path) k.path = *path;
    const uint32_t hash = shape_hash(&k);
    shape_t *const s = shape_find(t, &k, hash);
    if (!s) {
        shape_wish(t, &k, hash, y0, y1);
        return NULL;
    }
    s->used = t->clock;
    return s->size ? s : NULL;
}

/* 取っておいた形を塗る。rasterize_fill_aa が描くのと同じ画素を、同じ計算で塗る */
static SVG_FX_NOINLINE void shape_fill(svg_render_scratch_t *ctx, const render_target_t *rt, const shape_t *shape, uint8_t part,
                                       uint32_t fill_rgba, const screen_grad_t *sg) {
    const int32_t y0 = shape->y0, rows = shape->rows;
    const uint32_t *row_at = ctx->shapes->data + shape->at;
    if (part == SHAPE_STROKE && (shape->key.parts & SHAPE_FILL)) row_at += (uint32_t)rows + 1u + (row_at[rows] + 1u) / 2u;
    const uint16_t *const cover = (const uint16_t *)(const void *)(row_at + rows + 1);
    const int32_t clip_x0 = (int32_t)rt->clip_x0;
    const int32_t scan_end = ((int32_t)ctx->width < (int32_t)rt->clip_x1) ? (int32_t)ctx->width : (int32_t)rt->clip_x1;
    const int32_t top = (y0 > (int32_t)rt->clip_y0) ? y0 : (int32_t)rt->clip_y0;
    const int32_t bottom = (y0 + rows < (int32_t)rt->clip_y1) ? y0 + rows : (int32_t)rt->clip_y1;
    const uint32_t base_a = sg ? 255u : (fill_rgba & 0xFFu), rgb_only = fill_rgba & 0xFFFFFF00u;
    const uint16_t solid565 = encode_pixel(rgba8888_to_rgb565(fill_rgba), rt->swap);
    for (int32_t y = top; y < bottom; ++y) {
        const uint16_t *e = cover + row_at[y - y0], *const end = cover + row_at[y - y0 + 1];
        if (e == end) continue;
        uint16_t *row = rt->fb + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->stride_px;
        const uint8_t *cm = rt->has_path_clip ? ensure_clip_row(ctx, y, rt) : NULL;
        const uint8_t *mm = rt->mask_buf ? (rt->mask_buf + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->mask_stride) : NULL;
        uint32_t eff_a = 0u;
        int32_t x = 0, c = 0;
        for (; e < end; ++e) {
            const uint32_t step = *e >> 8, cov8 = *e & 0xFFu;
            c += (int32_t)step;
            if (c >= scan_end) break;
            if (step == 255u) continue;
            if (c > x && eff_a != 0u) {
                fill_aa_run(ctx, row, (x < clip_x0) ? clip_x0 : x, c, y, eff_a, rgb_only, solid565, sg, rt->swap, cm, mm);
            }
            x = c + 1;
            eff_a = (base_a == 255u) ? cov8 : div255_exact(base_a * cov8 + 127u);
            if (c >= clip_x0) fill_aa_pixel(row, c, y, eff_a, rgb_only, solid565, sg, rt->swap, cm, mm);
        }
        if (x < scan_end && eff_a != 0u) {
            fill_aa_run(ctx, row, (x < clip_x0) ? clip_x0 : x, scan_end, y, eff_a, rgb_only, solid565, sg, rt->swap, cm, mm);
        }
    }
}

typedef struct {
    ir_matrix2d_t xform;
    uint16_t      node_id;
    bool          opacity_taken; /* このノードの不透明度は、グループがまとめて掛ける */
} node_stack_entry_t;

static inline int16_t clamp_i16(int32_t v) {
    return (int16_t)((v < -32768) ? -32768 : (v > 32767) ? 32767 : v);
}

/* 箱を広げる画素数。壊れた IR の大きすぎる値でも、足し算があふれない */
static inline int32_t pad_px(float v) {
    return (v > -20000.0f && v < 20000.0f) ? ceil_i32(v) : (v < 0.0f) ? -20000 : 20000;
}

/* IR の一部だけを、外側の状態を引き継いで描く */
typedef struct {
    size_t                    start;    /* 始まり。終わりは ir_len */
    const node_stack_entry_t *nodes;    /* 外側のノード [0..top]。NULL なら init_xform だけ */
    size_t                    top;
    const render_target_t    *rt;       /* 描き足す先。NULL なら、黒で消してから描く */
    const svg_path_box_t     *boxes;
    int32_t                   box_pad[4]; /* フィルターが中身を動かす画素数 (左、上、右、下)。boxes はこれを含まない */
    const fx_warp_t          *warp;
    bool                      recolor;  /* 色を color に替え、濃さだけを使う */
    uint32_t                  color;
    uint8_t                   each;     /* 1 つずつ掛ける不透明度 */
    uint8_t                   depth;    /* 何枚のフィルターの中か */
} render_sub_t;

static bool render_part(svg_render_scratch_t *ctx, const svg_render_node_table_t *nt, const uint8_t *ir_buf, size_t ir_len,
                        uint16_t *band_fb, uint16_t clip_x0, uint16_t clip_x1, uint16_t band_y, uint16_t band_h,
                        uint16_t stride_px, uint16_t clear_color, const viewport_xform_t *init_vp,
                        const ir_matrix2d_t *init_xform, const render_sub_t *sub);

static const svg_filter_t *find_filter(const svg_render_scratch_t *ctx, size_t op_off) {
    for (size_t i = 0u; i < ctx->filter_count; ++i) {
        if (ctx->filters[i].start_off == (uint32_t)op_off) return &ctx->filters[i];
    }
    return NULL;
}

static bool is_geom_op(uint8_t op);

/* 中身を、重ねる順に描く。色を替えた絵 (recolor) を作っている途中なら、どの重ねもその色にする */
static SVG_FX_NOINLINE bool draw_filter(svg_render_scratch_t *ctx, const svg_render_node_table_t *nt, const uint8_t *ir_buf,
                                        const filter_def_t *f, size_t op_off, const render_target_t *outer,
                                        const viewport_xform_t *vp, const render_sub_t *inherit) {
    const svg_filter_t *made = find_filter(ctx, op_off);
    render_target_t rt = *outer;
    float m[6];
    filter_to_screen(f, &inherit->nodes[inherit->top].xform, vp, m);
    const float to_main = ctx->filter_vp[0] / vp->scale; /* この絵の 1 画素 = 画面の何画素か */
    if (made && made->region.valid) {
        /* 範囲は画面の座標で持っている */
        const float ox = vp->off_x - ctx->filter_vp[1] / to_main, oy = vp->off_y - ctx->filter_vp[2] / to_main;
        const float r[4] = { (float)made->region.x0 / to_main + ox, (float)made->region.y0 / to_main + oy,
                             (float)made->region.x1 / to_main + ox, (float)made->region.y1 / to_main + oy };
        const int32_t x0 = floor_i32(r[0] + 0.5f), y0 = floor_i32(r[1] + 0.5f);
        const int32_t x1 = floor_i32(r[2] + 0.5f), y1 = floor_i32(r[3] + 0.5f);
        if (x0 > (int32_t)rt.clip_x0) rt.clip_x0 = (uint16_t)((x0 < (int32_t)rt.clip_x1) ? x0 : rt.clip_x1);
        if (y0 > (int32_t)rt.clip_y0) rt.clip_y0 = (uint16_t)((y0 < (int32_t)rt.clip_y1) ? y0 : rt.clip_y1);
        if (x1 < (int32_t)rt.clip_x1) rt.clip_x1 = (uint16_t)((x1 > (int32_t)rt.clip_x0) ? x1 : rt.clip_x0);
        if (y1 < (int32_t)rt.clip_y1) rt.clip_y1 = (uint16_t)((y1 > (int32_t)rt.clip_y0) ? y1 : rt.clip_y0);
    }
    if (rt.clip_x0 >= rt.clip_x1 || rt.clip_y0 >= rt.clip_y1) return true;
    ctx->clip_row_y = -1; /* クリップの行は、範囲が変わったら作り直す */

    bool drawn = false, ok = true;
    for (uint32_t i = 0u; i <= f->layer_count && ok; ++i) {
        ir_filter_layer_t l;
        memset(&l, 0, sizeof(l));
        if (i < f->layer_count) l = f->layer[i];
        else if (drawn) break; /* 何も描けなかったら、元の絵をそのまま描く */
        filter_plan_t p;
        plan_layer(f, &l, m, &p);
        const bool solid = (l.flags & (IR_FILTER_SOLID | IR_FILTER_FLOOD)) != 0u;
        const float gain = l.gain ? f->val[l.gain] : 1.0f, bias = f->val[l.bias];
        uint32_t opacity = inherit->each;
        if (solid) opacity = div255_exact(opacity * (l.rgba & 0xFFu) + 127u);
        if (l.flags & IR_FILTER_FLOOD) {
            draw_flood(ctx, &rt, (inherit->recolor ? inherit->color : l.rgba) | 0xFFu, opacity);
            drawn = true;
            continue;
        }
        if (p.blurred) {
            const svg_filter_image_t *im = made ? &made->image[i] : NULL;
            if (im) im = &made->image[im->from];
            if (!im || im->key == 0u) continue;
            drawn = true;
            /* 画面の座標 X = (x + 0.5 - off) * to_main + filter_off。絵の番号 = (X - ずれ - x0) / 2^shift - 0.5 */
            const float k = 1.0f / (float)(1u << im->shift), du = to_main * k;
            const float u0 = ((0.5f - vp->off_x - p.dx) * to_main + ctx->filter_vp[1] - (float)im->x0) * k - 0.5f;
            const float v0 = ((0.5f - vp->off_y - p.dy) * to_main + ctx->filter_vp[2] - (float)im->y0) * k - 0.5f;
            const uint32_t color = inherit->recolor ? inherit->color : (l.flags & IR_FILTER_SOLID) ? l.rgba : made->color;
            draw_image(ctx, &rt, im, u0, v0, du, inherit->recolor || im->tint, color, opacity, gain, bias);
            continue;
        }
        drawn = true;
        /* ぼかさない重ね: 中身をその場で描く */
        fx_warp_t warp;
        render_sub_t sub = *inherit;
        viewport_xform_t moved = *vp;
        moved.off_x += p.dx;
        moved.off_y += p.dy;
        sub.start = f->body;
        sub.rt = &rt;
        if (warp_set(&warp, ctx, f, &l, m, &p)) {
            warp.inv[4] -= warp.inv[0] * p.dx + warp.inv[2] * p.dy;
            warp.inv[5] -= warp.inv[1] * p.dx + warp.inv[3] * p.dy;
            sub.warp = &warp;
        }
        const float pad = (sub.warp == &warp) ? warp.pad : 0.0f;
        sub.box_pad[0] += pad_px(pad - p.dx);
        sub.box_pad[1] += pad_px(pad - p.dy);
        sub.box_pad[2] += pad_px(pad + p.dx);
        sub.box_pad[3] += pad_px(pad + p.dy);
        if ((l.flags & IR_FILTER_SOLID) && !inherit->recolor) {
            sub.recolor = true;
            sub.color = l.rgba;
        }
        float a = gain + bias;
        a = (a < 0.0f) ? 0.0f : (a > 1.0f) ? 1.0f : a;
        uint8_t each = 255u;
        svg_render_group_t g;
        if (!group_open(ctx, &rt, NULL, (uint32_t)((float)opacity * a + 0.5f), &each, &g)) {
            ok = false;
            break;
        }
        sub.each = each;
        do {
            ok = render_part(ctx, nt, ir_buf, f->end, rt.fb, rt.clip_x0, rt.clip_x1, rt.band_y,
                             (uint16_t)(rt.band_end_y - rt.band_y), rt.stride_px, 0u, &moved, NULL, &sub);
        } while (group_close(ctx, &rt, &each, &g) && ok);
    }
    ctx->clip_row_y = -1;
    return ok;
}

/* IR_OP_FILTER。*io_pos は op の直後から END_FILTER の直後へ進む */
static SVG_FX_NOINLINE bool filter_at(svg_render_scratch_t *ctx, const svg_render_node_table_t *nt, const uint8_t *ir_buf, size_t ir_len,
                                      size_t *io_pos, size_t op_off, const render_target_t *rt, const viewport_xform_t *vp,
                                      const render_sub_t *sub, const node_stack_entry_t *nodes, size_t top,
                                      const svg_path_box_t *boxes, const fx_warp_t *warp, uint8_t each) {
    filter_def_t f;
    if (!read_filter(ir_buf, ir_len, *io_pos, node_table_find_path(nt, nodes[top].node_id), &f)) return false;
    render_sub_t inner;
    memset(&inner, 0, sizeof(inner));
    inner.nodes = nodes;
    inner.top = top;
    inner.boxes = boxes;
    inner.warp = warp;
    if (sub) memcpy(inner.box_pad, sub->box_pad, sizeof(inner.box_pad));
    inner.recolor = sub && sub->recolor;
    inner.color = sub ? sub->color : 0u;
    inner.each = each;
    inner.depth = (uint8_t)((sub ? sub->depth : 0u) + 1u);
    if (inner.depth > IR_MAX_FILTER_DEPTH) return false;
    *io_pos = f.end + 1u;
    return draw_filter(ctx, nt, ir_buf, &f, op_off, rt, vp, &inner);
}

static bool render_part(
    svg_render_scratch_t *ctx,
    const svg_render_node_table_t *nt,
    const uint8_t *ir_buf,
    size_t ir_len,
    uint16_t *band_fb,
    uint16_t clip_x0,
    uint16_t clip_x1,
    uint16_t band_y,
    uint16_t band_h,
    uint16_t stride_px,
    uint16_t clear_color,
    const viewport_xform_t *init_vp,
    const ir_matrix2d_t *init_xform,
    const render_sub_t *sub
) {
    if (!ctx || !nt || !band_fb || !ir_buf || ctx->width == 0 || ctx->height == 0) {
        return false;
    }
    if (ir_len > IR_MAX_BUFFER_BYTES || band_h == 0 || (!sub && stride_px < ctx->width) || band_y >= ctx->height) {
        return false;
    }

    uint16_t band_end_y = (uint16_t)(((uint32_t)band_y + (uint32_t)band_h > (uint32_t)ctx->height)
                                     ? ctx->height : (band_y + band_h));
    uint16_t eff_band_h = (uint16_t)(band_end_y - band_y);

    if (clip_x1 > ctx->width) clip_x1 = ctx->width;
    if (clip_x0 >= clip_x1) return true;

    uint8_t saved_clip_depth = ctx->clip_depth;
    uint16_t saved_clip_edges = ctx->clip_edge_used;

    render_target_t rt;
    rt.fb = band_fb;
    rt.clip_x0 = clip_x0;
    rt.clip_x1 = clip_x1;
    rt.clip_y0 = band_y;
    rt.clip_y1 = band_end_y;
    rt.band_y = band_y;
    rt.band_end_y = band_end_y;
    rt.stride_px = stride_px;
    rt.swap = sub ? false : ctx->swap_rgb565_bytes;
    rt.has_path_clip = false;
    rt.mask_buf = NULL;
    rt.mask_stride = ctx->width;
    if (sub && sub->rt) rt = *sub->rt;
    if (!sub) {
        ctx->clip_depth = 0u;
        ctx->clip_edge_used = 0u;
        saved_clip_depth = 0u;
        saved_clip_edges = 0u;
    }
    struct {
        const uint8_t *outer;
        uint32_t       pool_mark;
        uint16_t       outer_stride;
    } masks[SVG_RENDER_MAX_MASK_DEPTH];
    size_t mask_n = 0u;
    const uint32_t group_base = ctx->group_used;
    uint8_t each = sub ? sub->each : 255u; /* 1 つずつ掛ける不透明度 */
    ctx->clip_row_y = -1;

    viewport_xform_t vp = { 1.0f, 0.0f, 0.0f };
    if (init_vp) vp = *init_vp;
    uint32_t fill_rgba = 0xFFFFFFFFu;
    fill_grad_t fill_grad, stroke_grad;
    memset(&fill_grad, 0, sizeof(fill_grad));
    stroke_grad.active = false;
    uint8_t  fill_rule = IR_FILL_NONZERO;
    bool     fill_explicit = false;
    bool     stroke_explicit = false;
    uint32_t stroke_rgba = 0u;
    float    stroke_width = 0.0f;
    uint8_t  stroke_cap = IR_LINECAP_BUTT;
    uint8_t  stroke_join = IR_LINEJOIN_MITER;
    float    stroke_miter_limit = 4.0f;
    size_t   pos = 0;

    /* Issue #11: 先頭が全画面不透明な静的背景矩形なら clear_color の二重書きを省略 */
    if (sub && sub->rt) {
        pos = sub->start;
    } else if (!sub && ctx->draw_over) {
        pos = 0u;
    } else if (!sub &&
        detect_fullscreen_opaque_bg(ctx, ir_buf, ir_len,
                                    &vp, &fill_rgba, &fill_rule,
                                    &stroke_rgba, &stroke_width, &pos)) {
        uint16_t enc_bg = encode_pixel(rgba8888_to_rgb565(fill_rgba), rt.swap);
        fill_band_solid(&rt, ctx->width, eff_band_h, enc_bg);
    } else {
        uint16_t enc_clear = encode_pixel(clear_color, rt.swap);
        fill_band_solid(&rt, ctx->width, eff_band_h, enc_clear);
        pos = sub ? sub->start : 0u;
    }

    node_stack_entry_t node_stack[IR_MAX_PATH_DEPTH];
    size_t nsp = 0;
    node_stack[0].node_id = 0;
    node_stack[0].opacity_taken = false;
    node_stack[0].xform = init_xform ? *init_xform : matrix_identity();
    if (sub && sub->nodes) {
        nsp = sub->top;
        memcpy(node_stack, sub->nodes, (nsp + 1u) * sizeof(node_stack[0]));
    }
    const size_t base_nsp = nsp;

    path_builder_t pb;
    pb.warp = sub ? sub->warp : NULL;
    pb.warp_pad = pb.warp ? pb.warp->pad : 0.0f;
    pb.warp_at[0] = pb.warp_at[1] = NAN;
    pb_reset(&pb, ctx);
    pb.cull_y0 = (float)band_y;
    pb.cull_y1 = (float)band_end_y;

    /* 範囲がクリップの外にあるパスは、座標の変換もせずに飛ばす (Issue #12, #36) */
    const svg_path_box_t *box = sub ? sub->boxes : ctx->path_boxes;
    const svg_path_box_t *box_end = box ? ctx->path_boxes + ctx->path_box_count : NULL;

    const uint32_t draw_from = sub ? 0u : ctx->draw_from, draw_to = sub ? UINT32_MAX : ctx->draw_to;

    const int32_t *const pad = (sub && (sub->box_pad[0] | sub->box_pad[1] | sub->box_pad[2] | sub->box_pad[3])) ? sub->box_pad : NULL;
    svg_path_box_t moved_box;

    /* 取っておいた形があるかもしれないパスは、形の命令を飛ばして DRAW_PATH から始める。なければ戻る */
    const svg_path_box_t *shape_box = NULL; /* 飛ばしたパス */
    size_t shape_from = 0u, shape_none = SIZE_MAX; /* その始まりと、取っておいた形がなかったパスの始まり */
    int32_t shape_y0 = 0, shape_y1 = 0;

    path_morph_t morph;
    memset(&morph, 0, sizeof(morph));

    render_geom_state_t gs;
    memset(&gs, 0, sizeof(gs));
    gs.pb = &pb;
    gs.vp = &vp;

    while (pos < ir_len) {
        const svg_path_box_t *cur_box = NULL; /* このグループ・フィルターの範囲 */
        while (box < box_end && box->start_off < (uint32_t)pos) box++;
        if (box < box_end && box->start_off == (uint32_t)pos) {
            const svg_path_box_t *b = cur_box = box++;
            if (pad) {
                moved_box = *b;
                moved_box.x0 = clamp_i16(b->x0 - pad[0]);
                moved_box.y0 = clamp_i16(b->y0 - pad[1]);
                moved_box.x1 = clamp_i16(b->x1 + pad[2]);
                moved_box.y1 = clamp_i16(b->y1 + pad[3]);
                moved_box.flags = 0u; /* 動いた先で重なるかもしれない */
                b = cur_box = &moved_box;
            }
            if ((int32_t)b->x1 <= (int32_t)rt.clip_x0 || (int32_t)b->x0 >= (int32_t)rt.clip_x1 ||
                (int32_t)b->y1 <= (int32_t)rt.clip_y0 || (int32_t)b->y0 >= (int32_t)rt.clip_y1 ||
                (uint32_t)b->end_off <= draw_from || b->start_off >= draw_to) {
                pos = (size_t)b->end_off;
                continue;
            }
            if (ctx->shapes && pos != shape_none && is_geom_op(ir_buf[pos]) && ir_buf[b->end_off - 1u] == IR_OP_DRAW_PATH &&
                (pb.warp || (size_t)b->end_off - pos >= SVG_RENDER_SHAPE_OPS)) {
                shape_box = box - 1;
                shape_from = pos;
                shape_y0 = (b->y0 > 0) ? b->y0 : 0;
                shape_y1 = (b->y1 < (int32_t)ctx->height) ? b->y1 : (int32_t)ctx->height;
                pos = (size_t)b->end_off - 1u;
            }
        }

        size_t op_off = pos;
        uint8_t op = ir_buf[pos++];
        const ir_matrix2d_t *active_xform = &node_stack[nsp].xform;
        uint16_t active_node = node_stack[nsp].node_id;

        switch (op) {
            case IR_OP_SET_VIEWBOX: {
                if (pos + sizeof(q16_16_t) * 4 > ir_len) return false;
                q16_16_t qvx, qvy, qvw, qvh;
                memcpy(&qvx, ir_buf + pos, 4); pos += 4;
                memcpy(&qvy, ir_buf + pos, 4); pos += 4;
                memcpy(&qvw, ir_buf + pos, 4); pos += 4;
                memcpy(&qvh, ir_buf + pos, 4); pos += 4;
                float vx = Q16_16_TO_FLOAT(qvx);
                float vy = Q16_16_TO_FLOAT(qvy);
                float vw = Q16_16_TO_FLOAT(qvw);
                float vh = Q16_16_TO_FLOAT(qvh);
                if (vw > 1e-4f && vh > 1e-4f) {
                    float sx = (float)ctx->width / vw;
                    float sy = (float)ctx->height / vh;
                    float s = (sx < sy) ? sx : sy;
                    vp.scale = s;
                    vp.off_x = ((float)ctx->width  - vw * s) * 0.5f - vx * s;
                    vp.off_y = ((float)ctx->height - vh * s) * 0.5f - vy * s;
                }
                break;
            }
            case IR_OP_BEGIN_NODE: {
                if (pos + sizeof(uint16_t) + sizeof(ir_matrix2d_t) > ir_len) return false;
                uint16_t node_id;
                ir_matrix2d_t base_xform;
                memcpy(&node_id, ir_buf + pos, sizeof(uint16_t));
                pos += sizeof(uint16_t);
                memcpy(&base_xform, ir_buf + pos, sizeof(ir_matrix2d_t));
                pos += sizeof(ir_matrix2d_t);

                if (nsp + 1 >= IR_MAX_PATH_DEPTH) return false;
                ir_matrix2d_t local_m = (node_id < IR_MAX_NODES && nt->xform_override[node_id])
                                        ? nt->xforms[node_id]
                                        : base_xform;
                node_stack[nsp + 1].node_id = node_id;
                node_stack[nsp + 1].opacity_taken = false;
                node_stack[nsp + 1].xform = matrix_mul_q16(&node_stack[nsp].xform, &local_m);
                nsp++;
                break;
            }
            case IR_OP_END_NODE: {
                if (nsp > base_nsp) nsp--;
                break;
            }
            case IR_OP_PUSH_GROUP: {
                uint32_t opacity;
                size_t   end;
                bool     taken;
                if (!read_group(ir_buf, ir_len, pos, nt, active_node, &opacity, &end, &taken)) return false;
                if (opacity == 0u) {
                    pos = end + 1u;
                    break;
                }
                pos += 4u;
                if (taken) node_stack[nsp].opacity_taken = true;
                if (ctx->group_used >= IR_MAX_PATH_DEPTH ||
                    !group_open(ctx, &rt, cur_box, opacity, &each, &ctx->groups[ctx->group_used])) return false;
                ctx->groups[ctx->group_used].body = (uint32_t)pos;
                ctx->groups[ctx->group_used++].box = box;
                break;
            }
            case IR_OP_POP_GROUP: {
                if (ctx->group_used <= group_base) break;
                svg_render_group_t *g = &ctx->groups[ctx->group_used - 1u];
                if (group_close(ctx, &rt, &each, g)) { /* 残りの行を描きに戻る */
                    pos = g->body;
                    box = g->box;
                } else {
                    ctx->group_used--;
                }
                break;
            }
            case IR_OP_FILTER: {
                pb_drop_pending(&pb);
                if (!filter_at(ctx, nt, ir_buf, ir_len, &pos, op_off, &rt, &vp, sub, node_stack, nsp,
                               (box < box_end) ? box : NULL, pb.warp, each)) return false;
                break;
            }
            case IR_OP_PUSH_CLIP: {
                if (pos + 1u > ir_len) return false;
                uint8_t clip_rule = ir_buf[pos++];
                if (gs.has_subpath && !gs.subpath_closed) {
                    pb_add_line(&pb, gs.cur_x, gs.cur_y, gs.start_x, gs.start_y, false);
                }
                if (ctx->clip_depth >= SVG_RENDER_MAX_CLIP_DEPTH) return false;
                uint8_t lvl = ctx->clip_depth++;
                ctx->clip_stack[lvl].prev_x0 = rt.clip_x0;
                ctx->clip_stack[lvl].prev_x1 = rt.clip_x1;
                ctx->clip_stack[lvl].prev_y0 = rt.clip_y0;
                ctx->clip_stack[lvl].prev_y1 = rt.clip_y1;
                ctx->clip_stack[lvl].prev_has_path_clip = rt.has_path_clip;
                ctx->clip_stack[lvl].edge_start = ctx->clip_edge_used;
                ctx->clip_stack[lvl].edge_count = 0u;
                ctx->clip_stack[lvl].fill_rule = clip_rule;
                ctx->clip_stack[lvl].is_rect = false;

                if (pb.edge_count < 2u) {
                    ctx->clip_stack[lvl].is_rect = true;
                    rt.clip_x0 = rt.clip_x1;
                    rt.clip_y0 = rt.clip_y1;
                } else {
                    bool is_aa_rect = (pb.edge_count == 2u &&
                                       fabsf(ctx->edges[0].x0 - ctx->edges[0].x1) < 1e-4f &&
                                       fabsf(ctx->edges[1].x0 - ctx->edges[1].x1) < 1e-4f &&
                                       fabsf(ctx->edges[0].y0 - ctx->edges[1].y0) < 1e-4f &&
                                       fabsf(ctx->edges[0].y1 - ctx->edges[1].y1) < 1e-4f);
                    int32_t rx0 = ceil_i32(pb.min_x - 0.5f);
                    int32_t rx1 = floor_i32(pb.max_x - 0.5f) + 1;
                    int32_t ry0 = ceil_i32(pb.min_y - 0.5f);
                    int32_t ry1 = floor_i32(pb.max_y - 0.5f) + 1;
                    if (!is_aa_rect) {
                        rx0 = floor_i32(pb.min_x);
                        rx1 = ceil_i32(pb.max_x);
                        ry0 = floor_i32(pb.min_y);
                        ry1 = ceil_i32(pb.max_y);
                    }
                    if (rx0 < (int32_t)rt.clip_x0) rx0 = (int32_t)rt.clip_x0;
                    if (rx1 > (int32_t)rt.clip_x1) rx1 = (int32_t)rt.clip_x1;
                    if (ry0 < (int32_t)rt.clip_y0) ry0 = (int32_t)rt.clip_y0;
                    if (ry1 > (int32_t)rt.clip_y1) ry1 = (int32_t)rt.clip_y1;
                    if (rx0 >= rx1 || ry0 >= ry1) {
                        rt.clip_x0 = rt.clip_x1;
                        rt.clip_y0 = rt.clip_y1;
                        ctx->clip_stack[lvl].is_rect = true;
                    } else {
                        rt.clip_x0 = (uint16_t)rx0;
                        rt.clip_x1 = (uint16_t)rx1;
                        rt.clip_y0 = (uint16_t)ry0;
                        rt.clip_y1 = (uint16_t)ry1;
                        if (is_aa_rect) {
                            ctx->clip_stack[lvl].is_rect = true;
                        } else {
                            size_t copy_n = pb.edge_count;
                            if (ctx->clip_edge_used + copy_n > SVG_RENDER_MAX_CLIP_EDGES) {
                                copy_n = SVG_RENDER_MAX_CLIP_EDGES - ctx->clip_edge_used;
                            }
                            if (copy_n > 0u) {
                                memcpy(&ctx->clip_edges[ctx->clip_edge_used], ctx->edges,
                                       copy_n * sizeof(svg_render_edge_t));
                                ctx->clip_stack[lvl].edge_count = (uint16_t)copy_n;
                                ctx->clip_edge_used = (uint16_t)(ctx->clip_edge_used + copy_n);
                            }
                            rt.has_path_clip = true;
                        }
                    }
                }
                ctx->clip_row_y = -1;
                pb_reset(&pb, ctx);
                morph.n = 0u;
                gs.ir_cur_x = gs.ir_cur_y = 0;
                gs.ir_start_x = gs.ir_start_y = 0;
                gs.has_subpath = false;
                gs.subpath_closed = false;
                break;
            }
            case IR_OP_POP_CLIP: {
                if (ctx->clip_depth > saved_clip_depth) {
                    uint8_t lvl = --ctx->clip_depth;
                    rt.clip_x0 = ctx->clip_stack[lvl].prev_x0;
                    rt.clip_x1 = ctx->clip_stack[lvl].prev_x1;
                    rt.clip_y0 = ctx->clip_stack[lvl].prev_y0;
                    rt.clip_y1 = ctx->clip_stack[lvl].prev_y1;
                    rt.has_path_clip = ctx->clip_stack[lvl].prev_has_path_clip;
                    ctx->clip_edge_used = ctx->clip_stack[lvl].edge_start;
                    ctx->clip_row_y = -1;
                }
                break;
            }
            case IR_OP_PUSH_MASK: {
                if (pos + 2u > ir_len) return false;
                uint16_t mask_len = 0u;
                memcpy(&mask_len, ir_buf + pos, 2u);
                pos += 2u;
                const size_t mask_end = pos + (size_t)mask_len;
                if (mask_end > ir_len || mask_n >= SVG_RENDER_MAX_MASK_DEPTH) return false;
                pb_drop_pending(&pb);
                /* 描く範囲の幅だけを使う。8 画素ずつの命令が使えるように、左端は画面の 8 の倍数に合わせる */
                const uint32_t left = rt.clip_x0 & ~7u, stride = ((uint32_t)rt.clip_x1 - left + 15u) & ~15u;
                masks[mask_n].outer = rt.mask_buf;
                masks[mask_n].outer_stride = rt.mask_stride;
                masks[mask_n].pool_mark = ctx->pool_used;
                uint8_t *dst_m = (uint8_t *)pool_take(ctx, (size_t)stride * eff_band_h);
                const uint32_t keep = ctx->pool_used;
                uint16_t *picture = dst_m ? (uint16_t *)pool_take(ctx, (size_t)stride * eff_band_h * 2u) : NULL;
                if (!picture) return false;
                dst_m -= left;
                picture -= left;
                render_sub_t inner;
                memset(&inner, 0, sizeof(inner));
                inner.start = pos;
                inner.each = 255u;
                inner.warp = pb.warp;
                if (rt.clip_x0 < rt.clip_x1 &&
                    !render_part(ctx, nt, ir_buf, mask_end, picture, rt.clip_x0, rt.clip_x1, band_y, eff_band_h,
                                 (uint16_t)stride, 0x0000u, &vp, active_xform, &inner)) {
                    return false;
                }
                pos = mask_end;
                for (uint16_t ry = 0; ry < eff_band_h; ++ry) {
                    const size_t row_off = (size_t)ry * (size_t)stride;
                    const uint8_t *prev_m = rt.mask_buf ? rt.mask_buf + (size_t)ry * (size_t)rt.mask_stride : NULL;
                    mask_from_picture(dst_m + row_off, picture + row_off, prev_m, rt.clip_x0, rt.clip_x1);
                }
                ctx->pool_used = keep;
                rt.mask_buf = dst_m;
                rt.mask_stride = (uint16_t)stride;
                mask_n++;
                break;
            }
            case IR_OP_POP_MASK: {
                if (mask_n > 0u) {
                    --mask_n;
                    rt.mask_buf = masks[mask_n].outer;
                    rt.mask_stride = masks[mask_n].outer_stride;
                    ctx->pool_used = masks[mask_n].pool_mark;
                }
                break;
            }
            case IR_OP_SET_FILL: {
                if (pos + sizeof(uint32_t) + sizeof(uint8_t) > ir_len) return false;
                memcpy(&fill_rgba, ir_buf + pos, sizeof(uint32_t));
                pos += sizeof(uint32_t);
                uint8_t raw_rule = ir_buf[pos++];
                fill_rule = raw_rule & 1u;
                fill_explicit = (raw_rule & IR_FILL_FLAG_EXPLICIT) != 0u;
                stroke_explicit = (raw_rule & IR_FILL_FLAG_STROKE_EXPLICIT) != 0u;
                fill_grad.active = false;
                break;
            }
            case IR_OP_SET_FILL_GRAD:
            case IR_OP_SET_FILL_RADIAL_GRAD:
            case IR_OP_SET_STROKE_GRAD:
            case IR_OP_SET_STROKE_RADIAL_GRAD: {
                const bool for_stroke = (op == IR_OP_SET_STROKE_GRAD || op == IR_OP_SET_STROKE_RADIAL_GRAD);
                fill_grad_t *pg = for_stroke ? &stroke_grad : &fill_grad;
                bool is_rad = (op == IR_OP_SET_FILL_RADIAL_GRAD || op == IR_OP_SET_STROKE_RADIAL_GRAD);
                size_t hdr_bytes = is_rad ? 34u : 18u;
                if (pos + hdr_bytes > ir_len) return false;
                uint8_t flags = ir_buf[pos++];
                if (!for_stroke) fill_rule = flags & 1u;
                pg->spread = (flags >> 1) & 3u;
                pg->linear_rgb = (flags & IR_GRAD_FLAG_LINEAR_RGB) != 0u;
                pg->is_radial = is_rad;
                q16_16_t qg[8];
                memcpy(qg, ir_buf + pos, is_rad ? 32u : 16u);
                pos += is_rad ? 32u : 16u;
                uint8_t scnt = ir_buf[pos++];
                if (scnt < 2u || scnt > IR_MAX_GRAD_STOPS || pos + (size_t)scnt * 8u > ir_len) return false;
                pg->x0 = qg[0]; pg->y0 = qg[1];
                pg->x1 = qg[2]; pg->y1 = qg[3];
                if (is_rad) {
                    pg->ax = qg[4]; pg->ay = qg[5];
                    pg->bx = qg[6]; pg->by = qg[7];
                }
                pg->stop_count = scnt;
                for (uint8_t si = 0; si < scnt; ++si) {
                    q16_16_t qoff;
                    uint32_t srgba;
                    memcpy(&qoff, ir_buf + pos, 4u); pos += 4u;
                    memcpy(&srgba, ir_buf + pos, 4u); pos += 4u;
                    pg->stop_off[si] = Q16_16_TO_FLOAT(qoff);
                    pg->stop_rgba[si] = (sub && sub->recolor) ? (sub->color & 0xFFFFFF00u) | (srgba & 0xFFu) : srgba;
                }
                pg->active = true;
                if (!for_stroke) fill_rgba = 0xFFFFFFFFu;
                break;
            }
            case IR_OP_SET_STROKE: {
                if (pos + sizeof(uint32_t) + sizeof(q16_16_t) > ir_len) return false;
                q16_16_t qw;
                memcpy(&stroke_rgba, ir_buf + pos, sizeof(uint32_t));
                pos += sizeof(uint32_t);
                memcpy(&qw, ir_buf + pos, sizeof(q16_16_t));
                pos += sizeof(q16_16_t);
                stroke_width = Q16_16_TO_FLOAT(qw);
                stroke_grad.active = false;
                break;
            }
            case IR_OP_SET_STROKE_STYLE: {
                if (pos + 6u > ir_len) return false;
                stroke_cap = ir_buf[pos++];
                stroke_join = ir_buf[pos++];
                q16_16_t qml;
                memcpy(&qml, ir_buf + pos, 4); pos += 4;
                stroke_miter_limit = Q16_16_TO_FLOAT(qml);
                if (stroke_miter_limit < 1.0f) stroke_miter_limit = 1.0f;
                break;
            }
            case IR_OP_MOVE_TO:
            case IR_OP_LINE_TO:
            case IR_OP_QUAD_TO:
            case IR_OP_CUBIC_TO:
            case IR_OP_REL_MOVE_TO:
            case IR_OP_REL_LINE_TO:
            case IR_OP_REL_QUAD_TO:
            case IR_OP_REL_CUBIC_TO:
            case IR_OP_CLOSE_PATH: {
                gs.active_xform = active_xform;
                if (pb.stroke_pad < 0.0f || pb.edge_count == 0u) {
                    uint32_t eff_st = stroke_rgba;
                    float    eff_sw_cur = stroke_width;
                    if (active_node > 0 && active_node < IR_MAX_NODES && nt->style_override[active_node]) {
                        const ir_node_style_payload_t *ov = &nt->styles[active_node];
                        if (ov->mask & IR_STYLE_MASK_STROKE)       eff_st = ov->stroke_rgba;
                        if (ov->mask & IR_STYLE_MASK_STROKE_WIDTH) eff_sw_cur = Q16_16_TO_FLOAT(ov->stroke_width);
                    }
                    /* 角の先や四角い端は、線の幅の半分より遠くまで出る */
                    const float reach = (stroke_join == IR_LINEJOIN_MITER && stroke_miter_limit > 1.5f) ? stroke_miter_limit : 1.5f;
                    pb.stroke_pad = ((eff_st & 0xFFu) != 0u && eff_sw_cur > 0.0f)
                                    ? (eff_sw_cur * matrix_avg_scale(active_xform) * vp.scale * 0.5f * reach + 2.0f) : 0.0f;
                }
                if (morph.n > 0u) {
                    uint8_t mbuf[24];
                    size_t mlen = morph_geom_op(&morph, op, ir_buf, ir_len, pos, mbuf);
                    if (mlen > 0u) {
                        size_t mpos = 0u;
                        if (!exec_render_geom_op(op, mbuf, mlen, &mpos, 0, 0, &gs)) return false;
                        pos += mlen;
                        break;
                    }
                }
                if (!exec_render_geom_op(op, ir_buf, ir_len, &pos, 0, 0, &gs)) return false;
                break;
            }
            case IR_OP_PATH_MORPH:
            case IR_OP_PATH_DASH: {
                const ir_node_path_payload_t *pov = node_table_find_path(nt, active_node);
                if (op == IR_OP_PATH_MORPH) {
                    if (!read_path_morph(ir_buf, ir_len, &pos, pov, &morph)) return false;
                } else if (!read_path_dash(ir_buf, ir_len, &pos, pov,
                                           matrix_avg_scale(active_xform) * vp.scale, &pb.dash)) {
                    return false;
                }
                break;
            }
            case IR_OP_REPLAY_PATH: {
                if (pos + 12u > ir_len) return false;
                uint16_t start_off, byte_len;
                q16_16_t dx, dy;
                memcpy(&start_off, ir_buf + pos, 2); pos += 2;
                memcpy(&byte_len,  ir_buf + pos, 2); pos += 2;
                memcpy(&dx,        ir_buf + pos, 4); pos += 4;
                memcpy(&dy,        ir_buf + pos, 4); pos += 4;
                /* 厳密な前方参照禁止 + 境界検査により非再帰・無限ループ不可能を保証 */
                if (byte_len == 0u || (size_t)start_off + (size_t)byte_len > op_off) return false;

                gs.active_xform = active_xform;
                if (pb.stroke_pad < 0.0f || pb.edge_count == 0u) {
                    uint32_t eff_st = stroke_rgba;
                    float    eff_sw_cur = stroke_width;
                    if (active_node > 0 && active_node < IR_MAX_NODES && nt->style_override[active_node]) {
                        const ir_node_style_payload_t *ov = &nt->styles[active_node];
                        if (ov->mask & IR_STYLE_MASK_STROKE)       eff_st = ov->stroke_rgba;
                        if (ov->mask & IR_STYLE_MASK_STROKE_WIDTH) eff_sw_cur = Q16_16_TO_FLOAT(ov->stroke_width);
                    }
                    /* 角の先や四角い端は、線の幅の半分より遠くまで出る */
                    const float reach = (stroke_join == IR_LINEJOIN_MITER && stroke_miter_limit > 1.5f) ? stroke_miter_limit : 1.5f;
                    pb.stroke_pad = ((eff_st & 0xFFu) != 0u && eff_sw_cur > 0.0f)
                                    ? (eff_sw_cur * matrix_avg_scale(active_xform) * vp.scale * 0.5f * reach + 2.0f) : 0.0f;
                }

                size_t rpos = (size_t)start_off;
                size_t rend = (size_t)start_off + (size_t)byte_len;
                while (rpos < rend) {
                    uint8_t rop = ir_buf[rpos++];
                    if (!exec_render_geom_op(rop, ir_buf, rend, &rpos, dx, dy, &gs)) return false;
                }
                break;
            }
            case IR_OP_DRAW_PATH: {
                if (gs.has_subpath && !gs.subpath_closed) {
                    pb_add_line(&pb, gs.cur_x, gs.cur_y, gs.start_x, gs.start_y, false);
                }

                uint32_t eff_fill = fill_rgba;
                uint32_t eff_stroke = stroke_rgba;
                float    eff_sw = stroke_width;
                bool     use_grad = fill_grad.active;
                bool     use_stroke_grad = stroke_grad.active;

                uint32_t eff_op = each;
                bool     eff_vis = true;
                for (size_t sk = 1u; sk <= nsp; ++sk) {
                    uint16_t snid = node_stack[sk].node_id;
                    if (snid == 0u || snid >= IR_MAX_NODES || !nt->style_override[snid]) continue;
                    const ir_node_style_payload_t *ov = &nt->styles[snid];
                    if (ov->mask & IR_STYLE_MASK_VISIBILITY) {
                        if (!ov->visible) eff_vis = false;
                    }
                    if ((ov->mask & IR_STYLE_MASK_OPACITY) && !node_stack[sk].opacity_taken) {
                        eff_op = div255_exact(eff_op * (uint32_t)ov->opacity_u8 + 127u);
                    }
                    if (ov->mask & IR_STYLE_MASK_FILL) {
                        if (!(ov->mask & IR_STYLE_MASK_FILL_INHERIT) || (!fill_explicit && !use_grad)) {
                            eff_fill = ov->fill_rgba;
                            use_grad = false;
                        }
                    }
                    if (ov->mask & IR_STYLE_MASK_STROKE) {
                        if (!(ov->mask & IR_STYLE_MASK_STROKE_INHERIT) || !stroke_explicit) {
                            eff_stroke = ov->stroke_rgba;
                            use_stroke_grad = false;
                        }
                    }
                    if (ov->mask & IR_STYLE_MASK_STROKE_WIDTH) {
                        if (!(ov->mask & IR_STYLE_MASK_STROKE_INHERIT) || !stroke_explicit) {
                            eff_sw = Q16_16_TO_FLOAT(ov->stroke_width);
                        }
                    }
                }
                if (op_off < draw_from || op_off >= draw_to) eff_vis = false; /* 範囲を記録できなかったパス */
                if (sub && sub->recolor) {
                    eff_fill = (sub->color & 0xFFFFFF00u) | (eff_fill & 0xFFu);
                    eff_stroke = (sub->color & 0xFFFFFF00u) | (eff_stroke & 0xFFu);
                }
                if (!eff_vis || eff_op == 0u) {
                    eff_fill = 0u;
                    eff_stroke = 0u;
                    use_grad = false;
                } else if (eff_op < 255u) {
                    uint32_t fa = div255_exact((eff_fill & 0xFFu) * eff_op + 127u);
                    uint32_t sa = div255_exact((eff_stroke & 0xFFu) * eff_op + 127u);
                    eff_fill   = (eff_fill   & 0xFFFFFF00u) | fa;
                    eff_stroke = (eff_stroke & 0xFFFFFF00u) | sa;
                }

                screen_grad_t sg;
                const float stroke_px = eff_sw * matrix_avg_scale(active_xform) * vp.scale;
                const shape_t *shape = NULL;
                if (shape_box) {
                    const bool fills = use_grad || (eff_fill & 0xFFu) != 0u, strokes = (eff_stroke & 0xFFu) != 0u && stroke_px > 0.0f;
                    if (fills || strokes) {
                        if (!strokes || !stroke_by_distance(&rt, stroke_cap, stroke_join, use_stroke_grad ? &sg : NULL)) {
                            shape = shape_get(ctx->shapes, (uint32_t)shape_from, (uint32_t)pos, active_xform, &vp, pb.warp,
                                              node_table_find_path(nt, active_node), fills, fill_rule, strokes ? stroke_px : 0.0f,
                                              stroke_cap, stroke_join, stroke_miter_limit, shape_y0, shape_y1);
                        }
                        if (!shape) { /* 形の命令から描く */
                            shape_none = pos = shape_from;
                            box = shape_box;
                            shape_box = NULL;
                            break;
                        }
                    }
                    shape_box = NULL;
                }
                if (shape) {
                    if (use_grad) build_screen_grad(ctx, &fill_grad, active_xform, &vp, (uint8_t)eff_op, rt.swap, &sg);
                    if (shape->key.parts & SHAPE_FILL) shape_fill(ctx, &rt, shape, SHAPE_FILL, eff_fill, use_grad ? &sg : NULL);
                    if (use_stroke_grad) build_screen_grad(ctx, &stroke_grad, active_xform, &vp, (uint8_t)eff_op, rt.swap, &sg);
                    if (shape->key.parts & SHAPE_STROKE) shape_fill(ctx, &rt, shape, SHAPE_STROKE, eff_stroke, use_stroke_grad ? &sg : NULL);
                } else if (use_grad) {
                    build_screen_grad(ctx, &fill_grad, active_xform, &vp, (uint8_t)eff_op, rt.swap, &sg);
                    rasterize_fill(&pb, &rt, eff_fill, fill_rule, &sg);
                } else {
                    rasterize_fill(&pb, &rt, eff_fill, fill_rule, NULL);
                }
                if (!shape && (eff_stroke & 0xFFu) != 0u && eff_sw > 0.0f) {
                    if (use_stroke_grad) {
                        build_screen_grad(ctx, &stroke_grad, active_xform, &vp, (uint8_t)eff_op, rt.swap, &sg);
                        pb.stroke_sg = &sg;
                        eff_stroke |= 0xFFu; /* 濃さはグラデーションの側にある */
                    }
                    rasterize_stroke(&pb, &rt, eff_stroke, stroke_px, stroke_cap, stroke_join, stroke_miter_limit);
                }

                pb_reset(&pb, ctx);
                morph.n = 0u;
                gs.ir_cur_x = gs.ir_cur_y = 0;
                gs.ir_start_x = gs.ir_start_y = 0;
                gs.has_subpath = false;
                gs.subpath_closed = false;
                break;
            }
            default:
                return false;
        }
    }

    while (ctx->group_used > group_base) {
        while (group_close(ctx, &rt, &each, &ctx->groups[ctx->group_used - 1u])) {}
        ctx->group_used--;
    }
    if (mask_n > 0u) ctx->pool_used = masks[0].pool_mark;
    if (sub) {
        ctx->clip_depth = saved_clip_depth;
        ctx->clip_edge_used = saved_clip_edges;
        ctx->clip_row_y = -1;
    }
    return true;
}

/* 取っておいた絵の、この範囲が全部そろっているか */
static bool still_ready(const svg_render_scratch_t *s, uint32_t x0, uint32_t x1, uint32_t y0, uint32_t y1) {
    const uint32_t cols = (s->width + SVG_RENDER_STILL_STEP - 1u) / SVG_RENDER_STILL_STEP;
    const uint32_t c0 = x0 / SVG_RENDER_STILL_STEP, c1 = (x1 + SVG_RENDER_STILL_STEP - 1u) / SVG_RENDER_STILL_STEP;
    for (uint32_t y = y0; y < y1; ++y) {
        if (memchr(s->still_ok + y * cols + c0, 0, c1 - c0)) return false;
    }
    return true;
}

/* 描いた絵を取っておく。半端な升目は捨てる。描く範囲は重ならないので、2 つのコアが同じ升目に書くことはない */
static void still_keep(const svg_render_scratch_t *s, const uint16_t *fb, uint32_t stride, uint32_t x0, uint32_t x1, uint32_t y0, uint32_t y1) {
    const uint32_t cols = (s->width + SVG_RENDER_STILL_STEP - 1u) / SVG_RENDER_STILL_STEP;
    const uint32_t c0 = (x0 + SVG_RENDER_STILL_STEP - 1u) / SVG_RENDER_STILL_STEP;
    const uint32_t c1 = (x1 == s->width) ? cols : x1 / SVG_RENDER_STILL_STEP;
    if (c0 >= c1) return;
    const uint32_t left = c0 * SVG_RENDER_STILL_STEP, right = (c1 == cols) ? s->width : c1 * SVG_RENDER_STILL_STEP;
    for (uint32_t y = y0; y < y1; ++y) {
        memcpy(s->still + (size_t)y * s->width + left, fb + (size_t)(y - y0) * stride + left, (right - left) * sizeof(uint16_t));
        memset(s->still_ok + y * cols + c0, 1, c1 - c0);
    }
}

/* この範囲で、動かない部分を写すほうが描くより得か。
 * PSRAM の絵を写すのは、1 枚を塗るより遅い (ESP32-P4 で測った) */
static bool still_pays(const svg_render_scratch_t *s, int32_t x0, int32_t x1, int32_t y0, int32_t y1) {
    int32_t left = (x1 - x0) * (y1 - y0) * SVG_RENDER_STILL_LAYERS;
    for (size_t i = 0u; i < s->path_box_count && left > 0; ++i) {
        const svg_path_box_t *b = &s->path_boxes[i];
        if (b->start_off >= s->still_end) break;
        if ((uint32_t)b->end_off <= s->still_plain) continue;
        const int32_t ax = (b->x0 > x0) ? b->x0 : x0, bx = (b->x1 < x1) ? b->x1 : x1;
        const int32_t ay = (b->y0 > y0) ? b->y0 : y0, by = (b->y1 < y1) ? b->y1 : y1;
        if (ax < bx && ay < by) left -= (bx - ax) * (by - ay);
    }
    return left <= 0;
}

static bool render_rows(svg_render_scratch_t *ctx, const svg_render_node_table_t *nt, const uint8_t *ir_buf, size_t ir_len,
                        uint16_t *fb, uint16_t x0, uint16_t x1, uint16_t y, uint16_t n, uint16_t stride_px, uint16_t clear_color) {
    ctx->pool_used = 0u;
    ctx->group_used = 0u;
    ctx->draw_from = 0u;
    ctx->draw_to = UINT32_MAX;
    ctx->draw_over = false;
    if (ctx->still && still_pays(ctx, x0, x1, y, y + n)) {
        if (still_ready(ctx, x0, x1, y, (uint32_t)y + n)) {
            for (uint32_t i = 0u; i < n; ++i) {
                memcpy(fb + (size_t)i * stride_px + x0, ctx->still + ((size_t)y + i) * ctx->width + x0, (size_t)(x1 - x0) * sizeof(uint16_t));
            }
        } else {
            ctx->draw_to = ctx->still_end;
            if (!render_part(ctx, nt, ir_buf, ir_len, fb, x0, x1, y, n, stride_px, clear_color, NULL, NULL, NULL)) return false;
            still_keep(ctx, fb, stride_px, x0, x1, y, (uint32_t)y + n);
            ctx->pool_used = 0u;
            ctx->group_used = 0u;
        }
        ctx->draw_from = ctx->still_end;
        ctx->draw_to = UINT32_MAX;
        ctx->draw_over = true;
    }
    return render_part(ctx, nt, ir_buf, ir_len, fb, x0, x1, y, n, stride_px, clear_color, NULL, NULL, NULL);
}

/* 範囲を 1 回で描く。控えの場所が足りなければ、行を分けて描き直す */
static bool render_ir_rect_core(
    svg_render_scratch_t *ctx,
    const svg_render_node_table_t *nt,
    const uint8_t *ir_buf,
    size_t ir_len,
    uint16_t *band_fb,
    uint16_t clip_x0,
    uint16_t clip_x1,
    uint16_t band_y,
    uint16_t band_h,
    uint16_t stride_px,
    uint16_t clear_color
) {
    uint32_t rows = band_h;
    for (uint32_t y = 0u; y < band_h && band_y + y < ctx->height;) {
        uint32_t n = (band_h - y < rows) ? band_h - y : rows;
        if (band_y + y + n > ctx->height) n = ctx->height - (band_y + y);
        ctx->want_split = false;
        ctx->may_split = n > 1u;
        if (!render_rows(ctx, nt, ir_buf, ir_len, band_fb + (size_t)y * stride_px, clip_x0, clip_x1, (uint16_t)(band_y + y),
                         (uint16_t)n, stride_px, clear_color)) {
            if (!ctx->want_split) return false;
            rows = (n > SVG_RENDER_MASK_STRIP_H) ? SVG_RENDER_MASK_STRIP_H : n / 2u;
            continue;
        }
        y += n;
    }
    return true;
}

static void bbox_expand(svg_node_bbox_t *b, int32_t x0, int32_t y0, int32_t x1, int32_t y1) {
    if (x0 >= x1 || y0 >= y1) return;
    int16_t cx0 = clamp_y_i16((float)x0);
    int16_t cy0 = clamp_y_i16((float)y0);
    int16_t cx1 = clamp_y_i16((float)x1);
    int16_t cy1 = clamp_y_i16((float)y1);
    if (!b->valid) {
        b->x0 = cx0; b->y0 = cy0; b->x1 = cx1; b->y1 = cy1;
        b->valid = true;
    } else {
        if (cx0 < b->x0) b->x0 = cx0;
        if (cy0 < b->y0) b->y0 = cy0;
        if (cx1 > b->x1) b->x1 = cx1;
        if (cy1 > b->y1) b->y1 = cy1;
    }
}

/* Issue #10: ノードごとのスクリーン空間バウンディングボックス（線幅・AA余白込み）を高速算出。
 * 3次ベジェは制御点凸包で安全側に包含するため平坦化ゼロ・ヒープゼロ。 */
typedef struct {
    const ir_matrix2d_t    *active_xform;
    const viewport_xform_t *vp;
    q16_16_t ir_cur_x, ir_cur_y;
    q16_16_t ir_start_x, ir_start_y;
    float    pmin_x, pmax_x, pmin_y, pmax_y;
    bool     has_subpath;
} bbox_geom_state_t;

static inline void bbox_geom_expand_pt(bbox_geom_state_t *bs, q16_16_t qx, q16_16_t qy,
                                       q16_16_t off_x, q16_16_t off_y) {
    float x, y;
    transform_to_screen(bs->active_xform, bs->vp,
                        q16_add_sat(qx, off_x), q16_add_sat(qy, off_y), &x, &y);
    if (x < bs->pmin_x) bs->pmin_x = x;
    if (x > bs->pmax_x) bs->pmax_x = x;
    if (y < bs->pmin_y) bs->pmin_y = y;
    if (y > bs->pmax_y) bs->pmax_y = y;
}

static bool exec_bbox_geom_op(
    uint8_t op,
    const uint8_t *ir_buf,
    size_t limit_len,
    size_t *pos_io,
    q16_16_t off_x,
    q16_16_t off_y,
    bbox_geom_state_t *bs
) {
    size_t pos = *pos_io;
    switch (op) {
        case IR_OP_MOVE_TO:
        case IR_OP_REL_MOVE_TO: {
            q16_16_t qx, qy;
            if (op == IR_OP_MOVE_TO) {
                if (pos + 8u > limit_len) return false;
                memcpy(&qx, ir_buf + pos, 4); pos += 4;
                memcpy(&qy, ir_buf + pos, 4); pos += 4;
            } else {
                if (pos + 4u > limit_len) return false;
                int16_t dx, dy;
                memcpy(&dx, ir_buf + pos, 2); pos += 2;
                memcpy(&dy, ir_buf + pos, 2); pos += 2;
                qx = q16_add_sat(bs->ir_cur_x, q10_6_to_q16(dx));
                qy = q16_add_sat(bs->ir_cur_y, q10_6_to_q16(dy));
            }
            bs->ir_cur_x = bs->ir_start_x = qx;
            bs->ir_cur_y = bs->ir_start_y = qy;
            bs->has_subpath = true;
            bbox_geom_expand_pt(bs, qx, qy, off_x, off_y);
            *pos_io = pos;
            return true;
        }
        case IR_OP_LINE_TO:
        case IR_OP_REL_LINE_TO: {
            q16_16_t qx, qy;
            if (op == IR_OP_LINE_TO) {
                if (pos + 8u > limit_len) return false;
                memcpy(&qx, ir_buf + pos, 4); pos += 4;
                memcpy(&qy, ir_buf + pos, 4); pos += 4;
            } else {
                if (pos + 4u > limit_len) return false;
                int16_t dx, dy;
                memcpy(&dx, ir_buf + pos, 2); pos += 2;
                memcpy(&dy, ir_buf + pos, 2); pos += 2;
                qx = q16_add_sat(bs->ir_cur_x, q10_6_to_q16(dx));
                qy = q16_add_sat(bs->ir_cur_y, q10_6_to_q16(dy));
            }
            if (!bs->has_subpath) {
                bs->ir_start_x = qx; bs->ir_start_y = qy;
                bs->has_subpath = true;
            }
            bs->ir_cur_x = qx; bs->ir_cur_y = qy;
            bbox_geom_expand_pt(bs, qx, qy, off_x, off_y);
            *pos_io = pos;
            return true;
        }
        case IR_OP_QUAD_TO:
        case IR_OP_REL_QUAD_TO: {
            q16_16_t qx1, qy1, qx2, qy2;
            if (op == IR_OP_QUAD_TO) {
                if (pos + 16u > limit_len) return false;
                memcpy(&qx1, ir_buf + pos, 4); pos += 4;
                memcpy(&qy1, ir_buf + pos, 4); pos += 4;
                memcpy(&qx2, ir_buf + pos, 4); pos += 4;
                memcpy(&qy2, ir_buf + pos, 4); pos += 4;
            } else {
                if (pos + 8u > limit_len) return false;
                int16_t d1x, d1y, d2x, d2y;
                memcpy(&d1x, ir_buf + pos, 2); pos += 2;
                memcpy(&d1y, ir_buf + pos, 2); pos += 2;
                memcpy(&d2x, ir_buf + pos, 2); pos += 2;
                memcpy(&d2y, ir_buf + pos, 2); pos += 2;
                qx1 = q16_add_sat(bs->ir_cur_x, q10_6_to_q16(d1x));
                qy1 = q16_add_sat(bs->ir_cur_y, q10_6_to_q16(d1y));
                qx2 = q16_add_sat(bs->ir_cur_x, q10_6_to_q16(d2x));
                qy2 = q16_add_sat(bs->ir_cur_y, q10_6_to_q16(d2y));
            }
            if (!bs->has_subpath) {
                bs->ir_start_x = qx2; bs->ir_start_y = qy2;
                bs->has_subpath = true;
            }
            bs->ir_cur_x = qx2; bs->ir_cur_y = qy2;
            bbox_geom_expand_pt(bs, qx1, qy1, off_x, off_y);
            bbox_geom_expand_pt(bs, qx2, qy2, off_x, off_y);
            *pos_io = pos;
            return true;
        }
        case IR_OP_CUBIC_TO:
        case IR_OP_REL_CUBIC_TO: {
            q16_16_t qx1, qy1, qx2, qy2, qx3, qy3;
            if (op == IR_OP_CUBIC_TO) {
                if (pos + 24u > limit_len) return false;
                memcpy(&qx1, ir_buf + pos, 4); pos += 4;
                memcpy(&qy1, ir_buf + pos, 4); pos += 4;
                memcpy(&qx2, ir_buf + pos, 4); pos += 4;
                memcpy(&qy2, ir_buf + pos, 4); pos += 4;
                memcpy(&qx3, ir_buf + pos, 4); pos += 4;
                memcpy(&qy3, ir_buf + pos, 4); pos += 4;
            } else {
                if (pos + 12u > limit_len) return false;
                int16_t d1x, d1y, d2x, d2y, d3x, d3y;
                memcpy(&d1x, ir_buf + pos, 2); pos += 2;
                memcpy(&d1y, ir_buf + pos, 2); pos += 2;
                memcpy(&d2x, ir_buf + pos, 2); pos += 2;
                memcpy(&d2y, ir_buf + pos, 2); pos += 2;
                memcpy(&d3x, ir_buf + pos, 2); pos += 2;
                memcpy(&d3y, ir_buf + pos, 2); pos += 2;
                qx1 = q16_add_sat(bs->ir_cur_x, q10_6_to_q16(d1x));
                qy1 = q16_add_sat(bs->ir_cur_y, q10_6_to_q16(d1y));
                qx2 = q16_add_sat(bs->ir_cur_x, q10_6_to_q16(d2x));
                qy2 = q16_add_sat(bs->ir_cur_y, q10_6_to_q16(d2y));
                qx3 = q16_add_sat(bs->ir_cur_x, q10_6_to_q16(d3x));
                qy3 = q16_add_sat(bs->ir_cur_y, q10_6_to_q16(d3y));
            }
            if (!bs->has_subpath) {
                bs->ir_start_x = qx3; bs->ir_start_y = qy3;
                bs->has_subpath = true;
            }
            bs->ir_cur_x = qx3; bs->ir_cur_y = qy3;
            bbox_geom_expand_pt(bs, qx1, qy1, off_x, off_y);
            bbox_geom_expand_pt(bs, qx2, qy2, off_x, off_y);
            bbox_geom_expand_pt(bs, qx3, qy3, off_x, off_y);
            *pos_io = pos;
            return true;
        }
        case IR_OP_CLOSE_PATH: {
            if (bs->has_subpath) {
                bs->ir_cur_x = bs->ir_start_x;
                bs->ir_cur_y = bs->ir_start_y;
            }
            *pos_io = pos;
            return true;
        }
        default:
            return false;
    }
}

/* IR ストリーム内に出現する IR_OP_BEGIN_NODE の node_id を収集（マスク内アニメの dirty-rect 用） */
static uint8_t collect_ir_node_ids(const uint8_t *ir, size_t len, uint16_t *out_nids, uint8_t max_nids, bool *has_filter) {
    uint8_t cnt = 0u;
    size_t pos = 0u;
    while (pos < len) {
        uint8_t op = ir[pos++];
        switch (op) {
            case IR_OP_SET_VIEWBOX: pos += 16u; break;
            case IR_OP_BEGIN_NODE: {
                if (pos + sizeof(uint16_t) + sizeof(ir_matrix2d_t) > len) return cnt;
                uint16_t nid = 0u;
                memcpy(&nid, ir + pos, sizeof(uint16_t));
                pos += sizeof(uint16_t) + sizeof(ir_matrix2d_t);
                if (nid > 0u && nid < IR_MAX_NODES && cnt < max_nids) {
                    bool dup = false;
                    for (uint8_t i = 0u; i < cnt; ++i) {
                        if (out_nids[i] == nid) { dup = true; break; }
                    }
                    if (!dup) out_nids[cnt++] = nid;
                }
                break;
            }
            case IR_OP_END_NODE:
            case IR_OP_POP_CLIP:
            case IR_OP_POP_MASK:
            case IR_OP_CLOSE_PATH:
            case IR_OP_DRAW_PATH:
                break;
            case IR_OP_POP_GROUP:
            case IR_OP_END_FILTER:
                break;
            case IR_OP_PUSH_GROUP: pos += 4u; break;
            case IR_OP_FILTER: {
                filter_def_t f;
                if (!read_filter(ir, len, pos, NULL, &f)) return cnt;
                pos = f.body;
                *has_filter = true;
                break;
            }
            case IR_OP_PUSH_CLIP: pos += 1u; break;
            case IR_OP_PUSH_MASK: {
                if (pos + 2u > len) return cnt;
                uint16_t mlen = 0u;
                memcpy(&mlen, ir + pos, 2u);
                pos += 2u;
                if (pos + (size_t)mlen > len) return cnt;
                cnt = (uint8_t)(cnt + collect_ir_node_ids(ir + pos, (size_t)mlen,
                                                          out_nids + cnt, (uint8_t)(max_nids - cnt), has_filter));
                pos += (size_t)mlen;
                break;
            }
            case IR_OP_SET_FILL: pos += 5u; break;
            case IR_OP_SET_FILL_GRAD:
            case IR_OP_SET_FILL_RADIAL_GRAD:
            case IR_OP_SET_STROKE_GRAD:
            case IR_OP_SET_STROKE_RADIAL_GRAD: {
                size_t hdr = (op == IR_OP_SET_FILL_RADIAL_GRAD || op == IR_OP_SET_STROKE_RADIAL_GRAD) ? 34u : 18u;
                if (pos + hdr > len) return cnt;
                uint8_t scnt = ir[pos + hdr - 1u];
                pos += hdr + (size_t)scnt * 8u;
                break;
            }
            case IR_OP_SET_STROKE: pos += 8u; break;
            case IR_OP_SET_STROKE_STYLE: pos += 6u; break;
            case IR_OP_MOVE_TO:
            case IR_OP_LINE_TO: pos += 8u; break;
            case IR_OP_QUAD_TO: pos += 16u; break;
            case IR_OP_CUBIC_TO: pos += 24u; break;
            case IR_OP_REL_MOVE_TO:
            case IR_OP_REL_LINE_TO: pos += 4u; break;
            case IR_OP_REL_QUAD_TO: pos += 8u; break;
            case IR_OP_REL_CUBIC_TO: pos += 12u; break;
            case IR_OP_REPLAY_PATH: pos += 12u; break;
            case IR_OP_PATH_MORPH:
                if (!read_path_morph(ir, len, &pos, NULL, &(path_morph_t){0})) return cnt;
                break;
            case IR_OP_PATH_DASH:
                if (!read_path_dash(ir, len, &pos, NULL, 1.0f, NULL)) return cnt;
                break;
            default: return cnt;
        }
        if (pos > len) break;
    }
    return cnt;
}

static bool is_geom_op(uint8_t op) {
    switch (op) {
        case IR_OP_MOVE_TO:
        case IR_OP_LINE_TO:
        case IR_OP_QUAD_TO:
        case IR_OP_CUBIC_TO:
        case IR_OP_REL_MOVE_TO:
        case IR_OP_REL_LINE_TO:
        case IR_OP_REL_QUAD_TO:
        case IR_OP_REL_CUBIC_TO:
        case IR_OP_CLOSE_PATH:
        case IR_OP_PATH_MORPH:
        case IR_OP_PATH_DASH:
        case IR_OP_REPLAY_PATH:
            return true;
        default:
            return false;
    }
}

static uint32_t fold(uint32_t h, const void *data, size_t n) {
    const uint8_t *p = (const uint8_t *)data;
    for (size_t i = 0u; i < n; ++i) h = (h ^ p[i]) * 16777619u;
    return h;
}

/* ノードの上書きを、フィルターの中身の印に混ぜる */
static uint32_t fold_node(uint32_t h, const svg_render_node_table_t *nt, uint16_t node) {
    if (node == 0u || node >= IR_MAX_NODES) return h;
    if (nt->xform_override[node]) h = fold(h, &nt->xforms[node], sizeof(nt->xforms[node]));
    if (nt->style_override[node]) h = fold(h, &nt->styles[node], sizeof(nt->styles[node]));
    const ir_node_path_payload_t *p = node_table_find_path(nt, node);
    return p ? fold(h, p, sizeof(*p)) : h;
}

static svg_node_bbox_t box_grow(const svg_node_bbox_t *b, const float m[4]) {
    svg_node_bbox_t o = *b;
    if (b->valid) {
        o.x0 = clamp_y_i16(floorf((float)b->x0 - m[0]));
        o.y0 = clamp_y_i16(floorf((float)b->y0 - m[1]));
        o.x1 = clamp_y_i16(ceilf((float)b->x1 + m[2]));
        o.y1 = clamp_y_i16(ceilf((float)b->y1 + m[3]));
    }
    return o;
}

static void box_join(svg_node_bbox_t *b, const svg_node_bbox_t *o) {
    if (o->valid) bbox_expand(b, o->x0, o->y0, o->x1, o->y1);
}

static void store_path_box(svg_path_box_t *p, const svg_node_bbox_t *b, size_t end_off, uint32_t flags) {
    p->end_off = (uint32_t)end_off & 0xFFFFFFu;
    p->flags = flags & 0xFFu;
    p->x0 = b->x0; p->y0 = b->y0;
    p->x1 = b->x1; p->y1 = b->y1;
}

/* 描くもの 1 つの範囲を、開いているグループとフィルターに加え、画面に出る範囲を返す */
static svg_node_bbox_t scopes_add(svg_renderer_ctx_t *ctx, size_t count, svg_node_bbox_t box, const uint16_t *nodes, size_t n_nodes) {
    for (size_t i = count; i-- > 0u && !ctx->scopes[i].is_mask;) {
        svg_box_scope_t *sc = &ctx->scopes[i];
        box_join(&sc->box, &box);
        if (!sc->is_filter) continue;
        for (size_t k = 0u; k < n_nodes; ++k) sc->nodes[nodes[k] >> 3] |= (uint8_t)(1u << (nodes[k] & 7u));
        box = box_grow(&box, sc->margin);
    }
    return box;
}

/* グループの中身が互いに重ならないか。数が多ければ調べない */
static bool boxes_apart(const svg_path_box_t *b, size_t n) {
    if (n > 24u) return false;
    for (size_t i = 1u; i < n; ++i) {
        for (size_t j = 0u; j < i; ++j) {
            if (b[i].x0 < b[j].x1 && b[j].x0 < b[i].x1 && b[i].y0 < b[j].y1 && b[j].y0 < b[i].y1) return false;
        }
    }
    return true;
}

static SVG_FX_NOINLINE bool scope_open_filter(svg_renderer_ctx_t *ctx, svg_box_scope_t *sc, const svg_box_scope_t *outer,
                                              const filter_def_t *f, size_t op_off, const node_stack_entry_t *nodes, size_t nsp,
                                              const viewport_xform_t *vp, const svg_render_node_table_t *nt) {
    if (ctx->filter_count >= SVG_RENDER_MAX_FILTERS) return false;
    float m[6];
    filter_to_screen(f, &nodes[nsp].xform, vp, m);
    for (uint32_t i = 0u; i < f->layer_count; ++i) {
        filter_plan_t p;
        plan_layer(f, &f->layer[i], m, &p);
        const float warp = (p.warp > 0.0f) ? p.warp + 1.0f : 0.0f;
        if (p.warp > 0.0f) keep_noise(ctx, f->val[f->layer[i].seed], f->layer[i].noise);
        const float x = p.reach_x + warp, y = p.reach_y + warp;
        if (x - p.dx > sc->margin[0]) sc->margin[0] = x - p.dx;
        if (y - p.dy > sc->margin[1]) sc->margin[1] = y - p.dy;
        if (x + p.dx > sc->margin[2]) sc->margin[2] = x + p.dx;
        if (y + p.dy > sc->margin[3]) sc->margin[3] = y + p.dy;
    }
    sc->index = (uint16_t)ctx->filter_count++;
    svg_filter_t *o = &ctx->filters[sc->index];
    o->start_off = (uint32_t)op_off;
    o->xform = nodes[nsp].xform;
    o->node_count = (uint8_t)nsp;
    o->opacity_taken = 0u;
    o->outside = 0u;
    if (outer) {
        float most = 0.0f;
        for (uint32_t i = 0u; i < 4u; ++i) if (outer->margin[i] > most) most = outer->margin[i];
        const float far = (float)ctx->filters[outer->index].outside + ceilf(most);
        o->outside = (uint16_t)((far > 4096.0f) ? 4096.0f : far);
        ctx->filters[outer->index].one_color = false; /* 内側のフィルターの色までは調べない */
    }
    o->one_color = true;
    o->color = 0u;
    o->cut = false;
    memset(&o->body, 0, sizeof(o->body));
    memset(&o->region, 0, sizeof(o->region));
    o->key = fold(2166136261u, &o->xform, sizeof(o->xform));
    for (size_t i = 1u; i <= nsp; ++i) {
        o->nodes[i] = nodes[i].node_id;
        if (nodes[i].opacity_taken) o->opacity_taken |= 1u << i;
        o->key = fold_node(o->key, nt, nodes[i].node_id);
    }
    ctx->filter_vp[0] = vp->scale;
    ctx->filter_vp[1] = vp->off_x;
    ctx->filter_vp[2] = vp->off_y;
    return true;
}

/* 中身の範囲が決まったので、描く範囲を決める。whole: 中身のどこかが変わると、範囲の端や塗りも変わる */
static SVG_FX_NOINLINE svg_node_bbox_t scope_close_filter(svg_renderer_ctx_t *ctx, const svg_box_scope_t *sc, const filter_def_t *f,
                                                          const viewport_xform_t *vp, bool *whole) {
    svg_filter_t *o = &ctx->filters[sc->index];
    o->body = sc->box;
    *whole = false;
    svg_node_bbox_t out = box_grow(&sc->box, sc->margin);
    const float gw = sc->geom[2] - sc->geom[0], gh = sc->geom[3] - sc->geom[1];
    if (!sc->box.valid || !(f->flags & IR_FILTER_REGION)) return out;
    float q[4];
    for (uint32_t i = 0u; i < 4u; ++i) q[i] = Q16_16_TO_FLOAT(f->region[i]);
    float x0, y0, x1, y1;
    if (f->flags & IR_FILTER_REGION_USER) {
        float m[6];
        filter_to_screen(f, &o->xform, vp, m);
        x0 = y0 = 1e9f;
        x1 = y1 = -1e9f;
        for (uint32_t i = 0u; i < 4u; ++i) {
            const float ux = q[0] + ((i & 1u) ? q[2] : 0.0f), uy = q[1] + ((i & 2u) ? q[3] : 0.0f);
            const float x = m[0] * ux + m[2] * uy + m[4], y = m[1] * ux + m[3] * uy + m[5];
            if (x < x0) x0 = x;
            if (x > x1) x1 = x;
            if (y < y0) y0 = y;
            if (y > y1) y1 = y;
        }
    } else {
        if (!(gw > 0.0f) || !(gh > 0.0f)) return out; /* 幅のない線では割合が決まらないので、切らない */
        x0 = sc->geom[0] + q[0] * gw;
        y0 = sc->geom[1] + q[1] * gh;
        x1 = x0 + q[2] * gw;
        y1 = y0 + q[3] * gh;
    }
    o->region.x0 = clamp_y_i16(floorf(x0 + 0.5f));
    o->region.y0 = clamp_y_i16(floorf(y0 + 0.5f));
    o->region.x1 = clamp_y_i16(floorf(x1 + 0.5f));
    o->region.y1 = clamp_y_i16(floorf(y1 + 0.5f));
    o->region.valid = true;
    bool flood = false;
    for (uint32_t i = 0u; i < f->layer_count; ++i) flood |= (f->layer[i].flags & IR_FILTER_FLOOD) != 0u;
    if (flood) {
        *whole = true;
        out = o->region;
    } else {
        *whole = !(f->flags & IR_FILTER_REGION_USER) &&
                 (out.x0 < o->region.x0 || out.y0 < o->region.y0 || out.x1 > o->region.x1 || out.y1 > o->region.y1);
        o->cut = *whole;
        if (o->region.x0 > out.x0) out.x0 = o->region.x0;
        if (o->region.y0 > out.y0) out.y0 = o->region.y0;
        if (o->region.x1 < out.x1) out.x1 = o->region.x1;
        if (o->region.y1 < out.y1) out.y1 = o->region.y1;
    }
    if (out.x0 >= out.x1 || out.y0 >= out.y1) memset(&out, 0, sizeof(out));
    return out;
}

/* 設定を作業場所へ写す */
static void scratch_begin(const svg_renderer_ctx_t *ctx, svg_render_scratch_t *s, bool use_boxes) {
    s->width = ctx->width;
    s->height = ctx->height;
    s->swap_rgb565_bytes = ctx->swap_rgb565_bytes;
    s->antialias = ctx->antialias;
    s->dither = ctx->dither;
    s->path_boxes = use_boxes ? ctx->path_boxes : NULL;
    s->path_box_count = use_boxes ? ctx->path_box_count : 0u;
    s->filters = ctx->filters;
    s->filter_count = use_boxes ? ctx->filter_count : 0u;
    s->filter_memory = ctx->filter_memory;
    s->noises = use_boxes ? ctx->noises : NULL;
    s->still = NULL;
    s->shapes = NULL;
    memcpy(s->filter_vp, ctx->filter_vp, sizeof(s->filter_vp));
}

/* 形 k の一部 (SHAPE_FILL か SHAPE_STROKE) を書き出す。false: 辺が多すぎて、1 行ずつでも作れない */
static bool shape_trace(svg_renderer_ctx_t *ctx, const uint8_t *buf, size_t len, const shape_key_t *k, int32_t y0, int32_t rows,
                        uint8_t part, shape_sink_t *sink) {
    svg_render_scratch_t *s = ctx->filter_scratch ? ctx->filter_scratch : &ctx->scratch;
    fx_warp_t warp;
    memset(&warp, 0, sizeof(warp));
    if (k->warped) {
        warp.noise = find_noise(ctx->noises, k->seed, k->channels);
        warp.own = warp.noise ? NULL : &s->noise;
        if (warp.own) warp.noise = warp.own;
        warp.seed = k->seed;
        memcpy(warp.inv, k->inv, sizeof(warp.inv));
        memcpy(warp.mx, k->mx, sizeof(warp.mx));
        warp.step = k->step;
        warp.pad = k->pad;
        warp.channels = k->channels;
        warp.octaves = k->octaves;
        warp.turbulence = k->turbulence != 0u;
    }
    render_target_t rt;
    memset(&rt, 0, sizeof(rt));
    rt.clip_x1 = ctx->width;
    const ir_node_path_payload_t *const pov = (k->path.node_id != 0u) ? &k->path : NULL;
    int32_t step = rows;
    for (int32_t y = 0; y < rows;) {
        const int32_t n = (rows - y < step) ? rows - y : step;
        const uint32_t mark = sink->n;
        const int32_t row = sink->row;
        path_builder_t pb;
        pb.warp = k->warped ? &warp : NULL;
        pb.warp_pad = k->warped ? warp.pad : 0.0f;
        pb.warp_at[0] = pb.warp_at[1] = NAN;
        pb_reset(&pb, s);
        pb.sink = sink;
        pb.cull_y0 = (float)(y0 + y);
        pb.cull_y1 = (float)(y0 + y + n);
        const float reach = (k->join == IR_LINEJOIN_MITER && k->miter > 1.5f) ? k->miter : 1.5f;
        pb.stroke_pad = (part == SHAPE_STROKE) ? k->width * 0.5f * reach + 2.0f : 0.0f;
        rt.clip_y0 = (uint16_t)(y0 + y);
        rt.clip_y1 = (uint16_t)(y0 + y + n);
        path_morph_t morph;
        memset(&morph, 0, sizeof(morph));
        render_geom_state_t gs;
        memset(&gs, 0, sizeof(gs));
        gs.pb = &pb;
        gs.vp = &k->vp;
        gs.active_xform = &k->xform;
        for (size_t pos = k->start; pos + 1u < k->end;) {
            const uint8_t op = buf[pos++];
            if (op == IR_OP_PATH_MORPH) {
                if (!read_path_morph(buf, len, &pos, pov, &morph)) return false;
            } else if (op == IR_OP_PATH_DASH) {
                if (!read_path_dash(buf, len, &pos, pov, matrix_avg_scale(&k->xform) * k->vp.scale, &pb.dash)) return false;
            } else if (op == IR_OP_REPLAY_PATH) {
                if (pos + 12u > len) return false;
                uint16_t from, bytes;
                q16_16_t dx, dy;
                memcpy(&from, buf + pos, 2);
                memcpy(&bytes, buf + pos + 2u, 2);
                memcpy(&dx, buf + pos + 4u, 4);
                memcpy(&dy, buf + pos + 8u, 4);
                if (bytes == 0u || (size_t)from + bytes > pos - 1u) return false;
                pos += 12u;
                for (size_t rpos = from, rend = (size_t)from + bytes; rpos < rend;) {
                    const uint8_t rop = buf[rpos++];
                    if (!exec_render_geom_op(rop, buf, rend, &rpos, dx, dy, &gs)) return false;
                }
            } else {
                uint8_t mbuf[24];
                const size_t mlen = (morph.n > 0u) ? morph_geom_op(&morph, op, buf, len, pos, mbuf) : 0u;
                size_t mpos = 0u;
                if (mlen > 0u) {
                    if (!exec_render_geom_op(op, mbuf, mlen, &mpos, 0, 0, &gs)) return false;
                    pos += mlen;
                } else if (!exec_render_geom_op(op, buf, len, &pos, 0, 0, &gs)) {
                    return false;
                }
            }
        }
        if (gs.has_subpath && !gs.subpath_closed) pb_add_line(&pb, gs.cur_x, gs.cur_y, gs.start_x, gs.start_y, false);
        bool many = pb.edge_count >= SVG_RENDER_MAX_EDGES || pb.seg_count >= SVG_RENDER_MAX_SEGMENTS;
        if (!many) {
            if (part == SHAPE_FILL) rasterize_fill(&pb, &rt, 0xFFu, k->fill_rule, NULL);
            else if (pb.seg_count > 0u) rasterize_stroke_poly(&pb, &rt, 0xFFu, k->width, k->cap, k->join, k->miter);
            many = sink->too_many;
        }
        if (sink->no_room) return true;
        if (many) {
            if (n == 1) return false;
            sink->too_many = false;
            sink->n = mark;
            sink->row = row;
            step = n / 2;
            continue;
        }
        y += n;
    }
    while (sink->row <= rows) sink->row_at[sink->row++] = sink->n;
    return true;
}

/* 形を作って、表の最後に加える。false: 場所が足りない */
static bool shape_make(svg_renderer_ctx_t *ctx, const uint8_t *buf, size_t len, const shape_wish_t *w) {
    struct svg_render_shapes *t = ctx->shapes;
    if (t->count >= SVG_RENDER_SHAPES) return false;
    shape_t *s = &t->items[t->count];
    s->key = w->key;
    s->hash = w->hash;
    s->y0 = w->y0;
    s->rows = w->rows;
    s->used = t->clock;
    s->at = t->top;
    s->size = 0u;
    uint32_t size = 0u;
    for (uint8_t part = SHAPE_FILL; part <= SHAPE_STROKE; ++part) {
        if (!(w->key.parts & part)) continue;
        const uint32_t head = (uint32_t)w->rows + 1u, left = t->cap - t->top - size;
        if (left < head + 2u) return false;
        shape_sink_t sink;
        memset(&sink, 0, sizeof(sink));
        sink.row_at = t->data + t->top + size;
        sink.cover = (uint16_t *)(void *)(sink.row_at + head);
        sink.cap = (left - head) * 2u;
        sink.y0 = w->y0;
        if (!shape_trace(ctx, buf, len, &w->key, w->y0, w->rows, part, &sink)) {
            size = 0u;
            break;
        }
        if (sink.no_room) return false;
        size += head + (sink.n + 1u) / 2u;
    }
    s->size = size;
    t->top += size;
    shape_index_add(t, t->count++);
    return true;
}

/* しばらく使っていない形を捨てて、詰める。空きが増えなければ、しばらく試さない */
static void shapes_pack(struct svg_render_shapes *t) {
    if (t->full_at != 0u && t->clock - t->full_at < SVG_RENDER_SHAPE_IDLE) return;
    uint32_t kept = 0u, top = 0u;
    for (uint32_t i = 0u; i < t->count; ++i) {
        shape_t *s = &t->items[i];
        if (t->clock - s->used > SVG_RENDER_SHAPE_IDLE) continue;
        if (top != s->at) memmove(t->data + top, t->data + s->at, (size_t)s->size * sizeof(uint32_t));
        s->at = top;
        top += s->size;
        if (kept != i) t->items[kept] = *s;
        kept++;
    }
    t->full_at = (t->top - top >= t->cap / 8u || t->count - kept >= SVG_RENDER_SHAPES / 8u) ? 0u : t->clock;
    t->count = kept;
    t->top = top;
    memset(t->index, 0, sizeof(t->index));
    for (uint32_t i = 0u; i < kept; ++i) shape_index_add(t, i);
}

bool svg_renderer_set_shape_memory(svg_renderer_ctx_t *ctx, void *memory, size_t bytes) {
    if (!ctx) return false;
    ctx->shapes = NULL;
    if (!memory || ((uintptr_t)memory & 3u) != 0u || bytes < SVG_RENDER_SHAPE_MIN_BYTES) return false;
    ctx->shapes = (struct svg_render_shapes *)memory;
    memset(ctx->shapes, 0, sizeof(*ctx->shapes));
    ctx->shapes->cap = (uint32_t)((bytes - sizeof(*ctx->shapes)) / sizeof(uint32_t));
    return true;
}

/* 前のコマで見つからなかった形のうち、2 度目のものを作る。毎回ちがう形 (動いているもの) は作らない */
static void shapes_plan(svg_renderer_ctx_t *ctx, const uint8_t *buf, size_t len, uint8_t slot, uint32_t scene_id) {
    struct svg_render_shapes *t = ctx->shapes;
    if (!t) return;
    if (t->slot != slot || t->scene_id != scene_id) {
        const uint32_t cap = t->cap;
        memset(t, 0, sizeof(*t));
        t->cap = cap;
        t->slot = slot;
        t->scene_id = scene_id;
    }
    t->clock++;
    scratch_begin(ctx, ctx->filter_scratch ? ctx->filter_scratch : &ctx->scratch, true);
    uint32_t made = 0u;
    for (uint32_t i = 0u; i < SHAPE_WISHES; ++i) {
        shape_wish_t *w = &t->wishes[i];
        if (w->hash == 0u) continue;
        if (w->check == wish_check(w) && w->hash == shape_hash(&w->key) && w->key.end <= len &&
            !shape_find(t, &w->key, w->hash)) {
            uint32_t *seen = &t->seen[w->hash % SHAPE_SEEN];
            if (*seen != w->hash) *seen = w->hash;
            else if (made < SVG_RENDER_SHAPES_PER_FRAME && t->full_at == 0u) {
                made++;
                if (!shape_make(ctx, buf, len, w)) shapes_pack(t);
            } else if (t->full_at != 0u && t->clock - t->full_at >= SVG_RENDER_SHAPE_IDLE) {
                shapes_pack(t);
            }
        }
        w->hash = 0u;
    }
}

static bool compute_node_bboxes(
    svg_renderer_ctx_t *ctx,
    const svg_render_node_table_t *nt,
    const uint8_t *ir_buf,
    size_t ir_len,
    svg_node_bbox_t *out_bboxes,
    svg_path_box_t *boxes,
    size_t *box_count
) {
    size_t n_box = 0u, geom_start_off = 0u;
    bool   geom_active = false, geom_clean = false;
    *box_count = 0u;
    memset(out_bboxes, 0, sizeof(svg_node_bbox_t) * IR_MAX_NODES);
    viewport_xform_t vp = { 1.0f, 0.0f, 0.0f };
    node_stack_entry_t node_stack[IR_MAX_PATH_DEPTH];
    size_t nsp = 0;
    node_stack[0].node_id = 0;
    node_stack[0].opacity_taken = false;
    node_stack[0].xform = matrix_identity();
    svg_box_scope_t *const scopes = ctx->scopes;
    size_t n_scope = 0u, n_group = 0u, n_mask = 0u;
    filter_def_t fdef;
    bool bb_sgrad = false;
    ctx->filter_count = 0u;
    ctx->noise_clock++;
    memset(ctx->node_from, 0xFF, sizeof(ctx->node_from));
    ctx->groups_apart = 0u;

    uint32_t fill_rgba = 0xFFFFFFFFu;
    uint32_t stroke_rgba = 0u;
    bool     bb_fill_explicit = false;
    bool     bb_grad = false;
    bool     bb_stroke_explicit = false;
    float    stroke_width = 0.0f;
    uint8_t  stroke_join = IR_LINEJOIN_MITER;
    float    stroke_miter_limit = 4.0f;

    bbox_geom_state_t bs;
    memset(&bs, 0, sizeof(bs));
    bs.vp = &vp;
    bs.pmin_x = 1e9f; bs.pmax_x = -1e9f; bs.pmin_y = 1e9f; bs.pmax_y = -1e9f;
    path_morph_t morph;
    memset(&morph, 0, sizeof(morph));

    uint16_t pending_clip_nids[8];
    uint8_t  pending_clip_cnt = 0u;
    uint16_t clip_scope_nids[SVG_RENDER_MAX_CLIP_DEPTH][8];
    uint8_t  clip_scope_cnt[SVG_RENDER_MAX_CLIP_DEPTH];
    uint8_t  clip_scope_sp = 0u;
    uint16_t mask_scope_nids[SVG_RENDER_MAX_MASK_DEPTH][8];
    uint8_t  mask_scope_cnt[SVG_RENDER_MAX_MASK_DEPTH];
    uint8_t  mask_scope_sp = 0u;
    size_t pos = 0;
    while (pos < ir_len) {
        if (n_scope > 0u && scopes[n_scope - 1u].is_mask && pos >= (size_t)scopes[n_scope - 1u].end) {
            const svg_box_scope_t *sc = &scopes[--n_scope];
            fill_rgba = sc->fill_rgba;
            stroke_rgba = sc->stroke_rgba;
            stroke_width = sc->stroke_width;
            stroke_miter_limit = sc->miter_limit;
            stroke_join = sc->stroke_join;
            bb_fill_explicit = sc->fill_explicit;
            bb_stroke_explicit = sc->stroke_explicit;
            bb_grad = sc->fill_grad;
            bb_sgrad = sc->stroke_grad;
            --n_mask;
            geom_active = false;
            continue; /* 続けて別のマスクの終わりかもしれない */
        }
        size_t op_off = pos;
        uint8_t op = ir_buf[pos++];
        const ir_matrix2d_t *active_xform = &node_stack[nsp].xform;

        /* 形の命令 (修飾も含む) から DRAW_PATH までを 1 つのパスとして記録する。間に状態の命令があれば飛ばせない */
        if (is_geom_op(op)) {
            if (!geom_active) {
                geom_start_off = op_off;
                geom_active = geom_clean = true;
            }
        } else if (op != IR_OP_DRAW_PATH) {
            geom_clean = false;
        }

        switch (op) {
            case IR_OP_SET_VIEWBOX: {
                if (pos + 16u > ir_len) return false;
                q16_16_t qvx, qvy, qvw, qvh;
                memcpy(&qvx, ir_buf + pos, 4); pos += 4;
                memcpy(&qvy, ir_buf + pos, 4); pos += 4;
                memcpy(&qvw, ir_buf + pos, 4); pos += 4;
                memcpy(&qvh, ir_buf + pos, 4); pos += 4;
                float vx = Q16_16_TO_FLOAT(qvx), vy = Q16_16_TO_FLOAT(qvy);
                float vw = Q16_16_TO_FLOAT(qvw), vh = Q16_16_TO_FLOAT(qvh);
                if (vw > 1e-4f && vh > 1e-4f) {
                    float sx = (float)ctx->width / vw;
                    float sy = (float)ctx->height / vh;
                    float s = (sx < sy) ? sx : sy;
                    vp.scale = s;
                    vp.off_x = ((float)ctx->width  - vw * s) * 0.5f - vx * s;
                    vp.off_y = ((float)ctx->height - vh * s) * 0.5f - vy * s;
                }
                break;
            }
            case IR_OP_BEGIN_NODE: {
                if (pos + sizeof(uint16_t) + sizeof(ir_matrix2d_t) > ir_len) return false;
                uint16_t node_id;
                ir_matrix2d_t base_xform;
                memcpy(&node_id, ir_buf + pos, sizeof(uint16_t)); pos += sizeof(uint16_t);
                memcpy(&base_xform, ir_buf + pos, sizeof(ir_matrix2d_t)); pos += sizeof(ir_matrix2d_t);
                if (nsp + 1 >= IR_MAX_PATH_DEPTH) return false;
                if (node_id < IR_MAX_NODES && op_off < ctx->node_from[node_id]) ctx->node_from[node_id] = (uint32_t)op_off;
                ir_matrix2d_t local_m = (node_id < IR_MAX_NODES && nt->xform_override[node_id])
                                        ? nt->xforms[node_id] : base_xform;
                node_stack[nsp + 1].node_id = node_id;
                node_stack[nsp + 1].opacity_taken = false;
                for (size_t i = 0u; i < n_scope; ++i) {
                    if (scopes[i].is_filter) {
                        uint32_t *key = &ctx->filters[scopes[i].index].key;
                        *key = fold_node(*key, nt, node_id);
                    }
                }
                node_stack[nsp + 1].xform = matrix_mul_q16(&node_stack[nsp].xform, &local_m);
                nsp++;
                if (node_id > 0u && node_id < IR_MAX_NODES && pending_clip_cnt < 8u) {
                    pending_clip_nids[pending_clip_cnt++] = node_id;
                }
                break;
            }
            case IR_OP_END_NODE: {
                if (nsp > 0) nsp--;
                break;
            }
            case IR_OP_PUSH_GROUP:
            case IR_OP_FILTER: {
                if (n_scope >= SVG_RENDER_MAX_SCOPES) return false;
                svg_box_scope_t *sc = &scopes[n_scope];
                memset(sc, 0, sizeof(*sc));
                geom_active = false;
                if (op == IR_OP_PUSH_GROUP) {
                    uint32_t opacity;
                    size_t   end;
                    bool     taken;
                    if (!read_group(ir_buf, ir_len, pos, nt, node_stack[nsp].node_id, &opacity, &end, &taken)) return false;
                    if (taken) node_stack[nsp].opacity_taken = true;
                    sc->index = (uint16_t)n_group++;
                    sc->apart = true;
                    pos += 4u;
                } else {
                    if (!read_filter(ir_buf, ir_len, pos, node_table_find_path(nt, node_stack[nsp].node_id), &fdef)) return false;
                    const svg_box_scope_t *outer = NULL;
                    for (size_t i = 0u; i < n_scope; ++i) if (scopes[i].is_filter) outer = &scopes[i];
                    sc->is_filter = true;
                    sc->geom[0] = sc->geom[1] = 1e9f;
                    sc->geom[2] = sc->geom[3] = -1e9f;
                    if (!scope_open_filter(ctx, sc, outer, &fdef, op_off, node_stack, nsp, &vp, nt)) return false;
                    sc->fill_rgba = fill_rgba;
                    sc->stroke_rgba = stroke_rgba;
                    sc->stroke_width = stroke_width;
                    sc->miter_limit = stroke_miter_limit;
                    sc->stroke_join = stroke_join;
                    sc->fill_explicit = bb_fill_explicit;
                    sc->stroke_explicit = bb_stroke_explicit;
                    sc->fill_grad = bb_grad;
                    sc->stroke_grad = bb_sgrad;
                    fill_rgba = 0xFFFFFFFFu;
                    stroke_rgba = 0u;
                    stroke_width = 0.0f;
                    stroke_miter_limit = 4.0f;
                    stroke_join = IR_LINEJOIN_MITER;
                    bb_fill_explicit = bb_stroke_explicit = bb_grad = bb_sgrad = false;
                    pos = fdef.body;
                }
                for (size_t i = 0u; i < n_scope; ++i) scopes[i].apart = false;
                sc->box_index = 0xFFFFu;
                if (n_box < SVG_RENDER_MAX_BAND_PATHS) {
                    sc->box_index = (uint16_t)n_box;
                    boxes[n_box++].start_off = (uint32_t)op_off;
                }
                n_scope++;
                break;
            }
            case IR_OP_POP_GROUP: {
                if (n_scope == 0u || scopes[n_scope - 1u].is_filter) return false;
                const svg_box_scope_t *sc = &scopes[--n_scope];
                if (sc->box_index != 0xFFFFu) {
                    const bool apart = sc->apart && sc->index < 64u &&
                                       boxes_apart(&boxes[sc->box_index + 1u], n_box - sc->box_index - 1u);
                    if (apart) ctx->groups_apart |= (uint64_t)1u << sc->index;
                    store_path_box(&boxes[sc->box_index], &sc->box, pos, apart ? SVG_PATH_BOX_APART : 0u);
                }
                break;
            }
            case IR_OP_END_FILTER: {
                if (n_scope == 0u || !scopes[n_scope - 1u].is_filter) return false;
                const svg_box_scope_t *sc = &scopes[--n_scope];
                if (!read_filter(ir_buf, ir_len, ctx->filters[sc->index].start_off + 1u,
                                 node_table_find_path(nt, node_stack[nsp].node_id), &fdef)) return false;
                bool whole;
                const svg_node_bbox_t out = scope_close_filter(ctx, sc, &fdef, &vp, &whole);
                if (whole && n_mask == 0u) {
                    const svg_node_bbox_t shown = scopes_add(ctx, n_scope, out, NULL, 0u);
                    for (uint32_t nid = 1u; nid < IR_MAX_NODES; ++nid) {
                        if (sc->nodes[nid >> 3] & (1u << (nid & 7u))) box_join(&out_bboxes[nid], &shown);
                    }
                }
                if (sc->box_index != 0xFFFFu) store_path_box(&boxes[sc->box_index], &out, pos, 0u);
                fill_rgba = sc->fill_rgba;
                stroke_rgba = sc->stroke_rgba;
                stroke_width = sc->stroke_width;
                stroke_miter_limit = sc->miter_limit;
                stroke_join = sc->stroke_join;
                bb_fill_explicit = sc->fill_explicit;
                bb_stroke_explicit = sc->stroke_explicit;
                bb_grad = sc->fill_grad;
                bb_sgrad = sc->stroke_grad;
                break;
            }
            case IR_OP_PUSH_CLIP: {
                if (pos + 1u > ir_len) return false;
                pos++;
                if (clip_scope_sp < SVG_RENDER_MAX_CLIP_DEPTH) {
                    clip_scope_cnt[clip_scope_sp] = pending_clip_cnt;
                    if (pending_clip_cnt > 0u) {
                        memcpy(clip_scope_nids[clip_scope_sp], pending_clip_nids,
                               (size_t)pending_clip_cnt * sizeof(uint16_t));
                    }
                    clip_scope_sp++;
                }
                geom_active = false;
                pending_clip_cnt = 0u;
                morph.n = 0u;
                bs.ir_cur_x = bs.ir_cur_y = 0;
                bs.ir_start_x = bs.ir_start_y = 0;
                bs.has_subpath = false;
                bs.pmin_x = 1e9f; bs.pmax_x = -1e9f; bs.pmin_y = 1e9f; bs.pmax_y = -1e9f;
                break;
            }
            case IR_OP_POP_CLIP:
                if (clip_scope_sp > 0u) clip_scope_sp--;
                break;
            case IR_OP_PUSH_MASK: {
                if (pos + 2u > ir_len) return false;
                uint16_t mlen = 0u;
                memcpy(&mlen, ir_buf + pos, 2u);
                pos += 2u;
                if (pos + (size_t)mlen > ir_len) return false;
                bool has_filter = false;
                if (mask_scope_sp < SVG_RENDER_MAX_MASK_DEPTH) {
                    mask_scope_cnt[mask_scope_sp] = collect_ir_node_ids(
                        ir_buf + pos, (size_t)mlen, mask_scope_nids[mask_scope_sp], 8u, &has_filter);
                    for (uint8_t k = 0u; k < mask_scope_cnt[mask_scope_sp]; ++k) {
                        const uint16_t nid = mask_scope_nids[mask_scope_sp][k];
                        if (nid < IR_MAX_NODES && op_off < ctx->node_from[nid]) ctx->node_from[nid] = (uint32_t)op_off;
                    }
                    for (size_t i = 0u; i < n_scope; ++i) {
                        if (!scopes[i].is_filter) continue;
                        uint32_t *key = &ctx->filters[scopes[i].index].key;
                        for (uint8_t k = 0u; k < mask_scope_cnt[mask_scope_sp]; ++k) {
                            *key = fold_node(*key, nt, mask_scope_nids[mask_scope_sp][k]);
                        }
                    }
                    mask_scope_sp++;
                }
                if (!has_filter) {
                    pos += (size_t)mlen;
                    break;
                }
                /* 中にフィルターがある: その範囲も調べる */
                if (n_scope >= SVG_RENDER_MAX_SCOPES) return false;
                svg_box_scope_t *sc = &scopes[n_scope++];
                memset(sc, 0, sizeof(*sc));
                sc->is_mask = true;
                sc->end = (uint32_t)(pos + mlen);
                geom_active = false;
                n_mask++;
                sc->fill_rgba = fill_rgba;
                sc->stroke_rgba = stroke_rgba;
                sc->stroke_width = stroke_width;
                sc->miter_limit = stroke_miter_limit;
                sc->stroke_join = stroke_join;
                sc->fill_explicit = bb_fill_explicit;
                sc->stroke_explicit = bb_stroke_explicit;
                sc->fill_grad = bb_grad;
                sc->stroke_grad = bb_sgrad;
                fill_rgba = 0xFFFFFFFFu;
                stroke_rgba = 0u;
                stroke_width = 0.0f;
                stroke_miter_limit = 4.0f;
                stroke_join = IR_LINEJOIN_MITER;
                bb_fill_explicit = bb_stroke_explicit = bb_grad = bb_sgrad = false;
                break;
            }
            case IR_OP_POP_MASK:
                if (mask_scope_sp > 0u) mask_scope_sp--;
                break;
            case IR_OP_SET_FILL: {
                bb_grad = false;
                if (pos + 5u > ir_len) return false;
                memcpy(&fill_rgba, ir_buf + pos, 4); pos += 4u;
                uint8_t rr = ir_buf[pos++];
                bb_fill_explicit = (rr & IR_FILL_FLAG_EXPLICIT) != 0u;
                bb_stroke_explicit = (rr & IR_FILL_FLAG_STROKE_EXPLICIT) != 0u;
                break;
            }
            case IR_OP_SET_FILL_GRAD:
            case IR_OP_SET_FILL_RADIAL_GRAD:
            case IR_OP_SET_STROKE_GRAD:
            case IR_OP_SET_STROKE_RADIAL_GRAD: {
                size_t hdr = (op == IR_OP_SET_FILL_RADIAL_GRAD || op == IR_OP_SET_STROKE_RADIAL_GRAD) ? 34u : 18u;
                if (pos + hdr > ir_len) return false;
                uint8_t scnt = ir_buf[pos + hdr - 1u];
                if (scnt < 2u || scnt > IR_MAX_GRAD_STOPS || pos + hdr + (size_t)scnt * 8u > ir_len) return false;
                pos += hdr + (size_t)scnt * 8u;
                if (op == IR_OP_SET_FILL_GRAD || op == IR_OP_SET_FILL_RADIAL_GRAD) {
                    fill_rgba = 0xFFFFFFFFu;
                    bb_grad = true;
                } else {
                    bb_sgrad = true;
                }
                break;
            }
            case IR_OP_SET_STROKE: {
                if (pos + 8u > ir_len) return false;
                q16_16_t qw;
                memcpy(&stroke_rgba, ir_buf + pos, 4); pos += 4;
                memcpy(&qw, ir_buf + pos, 4); pos += 4;
                stroke_width = Q16_16_TO_FLOAT(qw);
                bb_sgrad = false;
                break;
            }
            case IR_OP_SET_STROKE_STYLE: {
                if (pos + 6u > ir_len) return false;
                pos++; /* stroke_cap */
                stroke_join = ir_buf[pos++];
                q16_16_t qml;
                memcpy(&qml, ir_buf + pos, 4); pos += 4;
                stroke_miter_limit = Q16_16_TO_FLOAT(qml);
                if (stroke_miter_limit < 1.0f) stroke_miter_limit = 1.0f;
                break;
            }
            case IR_OP_MOVE_TO:
            case IR_OP_LINE_TO:
            case IR_OP_QUAD_TO:
            case IR_OP_CUBIC_TO:
            case IR_OP_REL_MOVE_TO:
            case IR_OP_REL_LINE_TO:
            case IR_OP_REL_QUAD_TO:
            case IR_OP_REL_CUBIC_TO:
            case IR_OP_CLOSE_PATH: {
                bs.active_xform = active_xform;
                if (morph.n > 0u) {
                    uint8_t mbuf[24];
                    size_t mlen = morph_geom_op(&morph, op, ir_buf, ir_len, pos, mbuf);
                    if (mlen > 0u) {
                        size_t mpos = 0u;
                        if (!exec_bbox_geom_op(op, mbuf, mlen, &mpos, 0, 0, &bs)) return false;
                        pos += mlen;
                        break;
                    }
                }
                if (!exec_bbox_geom_op(op, ir_buf, ir_len, &pos, 0, 0, &bs)) return false;
                break;
            }
            case IR_OP_PATH_MORPH: {
                const ir_node_path_payload_t *pov = node_table_find_path(nt, node_stack[nsp].node_id);
                if (!read_path_morph(ir_buf, ir_len, &pos, pov, &morph)) return false;
                break;
            }
            case IR_OP_PATH_DASH: {
                if (!read_path_dash(ir_buf, ir_len, &pos, NULL, 1.0f, NULL)) return false;
                break;
            }
            case IR_OP_REPLAY_PATH: {
                if (pos + 12u > ir_len) return false;
                uint16_t start_off, byte_len;
                q16_16_t dx, dy;
                memcpy(&start_off, ir_buf + pos, 2); pos += 2;
                memcpy(&byte_len,  ir_buf + pos, 2); pos += 2;
                memcpy(&dx,        ir_buf + pos, 4); pos += 4;
                memcpy(&dy,        ir_buf + pos, 4); pos += 4;
                if (byte_len == 0u || (size_t)start_off + (size_t)byte_len > op_off) return false;
                bs.active_xform = active_xform;
                size_t rpos = (size_t)start_off;
                size_t rend = (size_t)start_off + (size_t)byte_len;
                while (rpos < rend) {
                    uint8_t rop = ir_buf[rpos++];
                    if (!exec_bbox_geom_op(rop, ir_buf, rend, &rpos, dx, dy, &bs)) return false;
                }
                break;
            }
            case IR_OP_DRAW_PATH: {
                svg_node_bbox_t path_box = { 0, 0, 0, 0, false };
                if (bs.pmin_x <= bs.pmax_x && bs.pmin_y <= bs.pmax_y) {
                    uint32_t eff_fill = fill_rgba;
                    uint32_t eff_stroke = stroke_rgba;
                    float    eff_sw = stroke_width;
                    bool     eff_vis = true;
                    for (size_t sk = 1u; sk <= nsp; ++sk) {
                        uint16_t snid = node_stack[sk].node_id;
                        if (snid == 0u || snid >= IR_MAX_NODES || !nt->style_override[snid]) continue;
                        const ir_node_style_payload_t *ov = &nt->styles[snid];
                        if (ov->mask & IR_STYLE_MASK_VISIBILITY) { if (!ov->visible) eff_vis = false; }
                        /* 薄いだけなら範囲に入れる。グループの中では、掛ける順で端数が変わり、0 にならないことがある */
                        if ((ov->mask & IR_STYLE_MASK_OPACITY) && ov->opacity_u8 == 0u) eff_vis = false;
                        if ((ov->mask & IR_STYLE_MASK_FILL) && (!(ov->mask & IR_STYLE_MASK_FILL_INHERIT) || (!bb_fill_explicit && !bb_grad))) {
                            eff_fill = ov->fill_rgba;
                        }
                        if ((ov->mask & IR_STYLE_MASK_STROKE) && (!(ov->mask & IR_STYLE_MASK_STROKE_INHERIT) || !bb_stroke_explicit)) {
                            eff_stroke = ov->stroke_rgba;
                        }
                        if ((ov->mask & IR_STYLE_MASK_STROKE_WIDTH) && (!(ov->mask & IR_STYLE_MASK_STROKE_INHERIT) || !bb_stroke_explicit)) {
                            eff_sw = Q16_16_TO_FLOAT(ov->stroke_width);
                        }
                    }
                    if (!eff_vis) { eff_fill = 0u; eff_stroke = 0u; }
                    bool has_fill = ((eff_fill & 0xFFu) != 0u);
                    bool has_stroke = ((eff_stroke & 0xFFu) != 0u && eff_sw > 0.0f);
                    if (has_fill || has_stroke) {
                        float m_mul = (stroke_join == IR_LINEJOIN_MITER) ? stroke_miter_limit : 1.5f;
                        float pad = has_stroke ? (eff_sw * matrix_avg_scale(active_xform) * vp.scale * 0.5f * m_mul + 2.0f) : 2.0f;
                        int32_t bx0 = floor_i32(bs.pmin_x - pad);
                        int32_t by0 = floor_i32(bs.pmin_y - pad);
                        int32_t bx1 = ceil_i32(bs.pmax_x + pad) + 1;
                        int32_t by1 = ceil_i32(bs.pmax_y + pad) + 1;
                        bbox_expand(&path_box, bx0, by0, bx1, by1);
                        /* 祖先 (親グループの移動)、クリップ、マスクのどれが変わっても、ここを描き直す */
                        uint16_t touch[IR_MAX_PATH_DEPTH + 8u * (SVG_RENDER_MAX_CLIP_DEPTH + SVG_RENDER_MAX_MASK_DEPTH)];
                        size_t n_touch = 0u, kept = 0u;
                        for (size_t si = 1; si <= nsp; ++si) touch[n_touch++] = node_stack[si].node_id;
                        for (uint8_t ci = 0u; ci < clip_scope_sp; ++ci) {
                            for (uint8_t cj = 0u; cj < clip_scope_cnt[ci]; ++cj) touch[n_touch++] = clip_scope_nids[ci][cj];
                        }
                        for (uint8_t mi = 0u; mi < mask_scope_sp; ++mi) {
                            for (uint8_t mj = 0u; mj < mask_scope_cnt[mi]; ++mj) touch[n_touch++] = mask_scope_nids[mi][mj];
                        }
                        for (size_t k = 0u; k < n_touch; ++k) {
                            if (touch[k] > 0u && touch[k] < IR_MAX_NODES) touch[kept++] = touch[k];
                        }
                        const svg_node_bbox_t shown = scopes_add(ctx, n_scope, path_box, touch, kept);
                        for (size_t k = 0u; k < kept && n_mask == 0u; ++k) box_join(&out_bboxes[touch[k]], &shown);

                        if (n_scope > 0u && has_fill && has_stroke) scopes[n_scope - 1u].apart = false;
                        const bool grad = (has_fill && bb_grad) || (has_stroke && bb_sgrad);
                        const uint32_t c = (has_fill ? eff_fill : eff_stroke) | 0xFFu;
                        for (size_t i = n_scope; i-- > 0u && !scopes[i].is_mask;) {
                            if (!scopes[i].is_filter) continue;
                            float *g = scopes[i].geom;
                            if (bs.pmin_x < g[0]) g[0] = bs.pmin_x;
                            if (bs.pmin_y < g[1]) g[1] = bs.pmin_y;
                            if (bs.pmax_x > g[2]) g[2] = bs.pmax_x;
                            if (bs.pmax_y > g[3]) g[3] = bs.pmax_y;
                            svg_filter_t *o = &ctx->filters[scopes[i].index];
                            if (grad || (has_fill && has_stroke && (eff_stroke | 0xFFu) != c) || (o->color != 0u && o->color != c)) {
                                o->one_color = false;
                            }
                            o->color = c;
                        }
                    }
                }
                if (geom_active && geom_clean && n_box < SVG_RENDER_MAX_BAND_PATHS) {
                    boxes[n_box].start_off = (uint32_t)geom_start_off;
                    store_path_box(&boxes[n_box++], &path_box, pos, 0u);
                } else if (n_scope > 0u) {
                    scopes[n_scope - 1u].apart = false;
                }
                geom_active = false;
                pending_clip_cnt = 0u;
                morph.n = 0u;
                bs.ir_cur_x = bs.ir_cur_y = 0;
                bs.ir_start_x = bs.ir_start_y = 0;
                bs.has_subpath = false;
                bs.pmin_x = 1e9f; bs.pmax_x = -1e9f; bs.pmin_y = 1e9f; bs.pmax_y = -1e9f;
                break;
            }
            default:
                return false;
        }
    }
    *box_count = n_box;
    return n_scope == 0u;
}

/* =========================================================================
 * ぼかした絵を作る
 * ========================================================================= */
static uint32_t image_bytes(const svg_filter_image_t *im) {
    return (uint32_t)im->stride * im->h;
}

/* 絵の大きさと位置を決める。描くものがなければ false */
static bool image_place(const svg_renderer_ctx_t *ctx, const svg_filter_t *o, const filter_plan_t *p, bool tint, svg_filter_image_t *im) {
    if (!o->body.valid) return false;
    const float out = (float)o->outside;
    /* 画面に届く範囲 (画面 - ずれ + ぼかし) と、中身がにじむ範囲 (中身 + ぼかし) の重なり */
    float x0 = (float)o->body.x0 - p->warp, y0 = (float)o->body.y0 - p->warp;
    float x1 = (float)o->body.x1 + p->warp, y1 = (float)o->body.y1 + p->warp;
    if (-out - p->dx > x0) x0 = -out - p->dx;
    if (-out - p->dy > y0) y0 = -out - p->dy;
    if ((float)ctx->width + out - p->dx < x1) x1 = (float)ctx->width + out - p->dx;
    if ((float)ctx->height + out - p->dy < y1) y1 = (float)ctx->height + out - p->dy;
    x0 -= p->reach_x; x1 += p->reach_x;
    y0 -= p->reach_y; y1 += p->reach_y;
    if (x0 >= x1 || y0 >= y1) return false;
    const float s = (float)(1u << p->shift);
    /* 升目は画面に固定し、左上はディザの模様 (8 × 8) の境目に置く。中身が動いても、動かない部分の絵は変わらない */
    const int32_t ix0 = floor_i32(x0 / s) & ~7, iy0 = floor_i32(y0 / s) & ~7;
    const int32_t w = ceil_i32(x1 / s) - ix0, h = ceil_i32(y1 / s) - iy0;
    if (w <= 0 || h <= 0) return false;
    im->x0 = ix0 * (int32_t)(1u << p->shift);
    im->y0 = iy0 * (int32_t)(1u << p->shift);
    im->shift = (uint8_t)p->shift;
    im->tint = tint;
    im->w = (uint16_t)((w > 4000) ? 4000 : w);
    im->h = (uint16_t)((h > 4000) ? 4000 : h);
    im->stride = (uint16_t)(((uint32_t)im->w * (tint ? 1u : 8u) + 15u) & ~15u);
    return true;
}

IR_STATIC_ASSERT(sizeof(((svg_render_scratch_t *)0)->edges) >=
                 (SVG_RENDER_MAX_IMAGE + 2u * SVG_FX_MAX_RADIUS) * 16u + 32u, filter_blur_fits);

/* 横は 1 行ずつ、縦は 16 バイト幅の柱ごとに、内部メモリーへ写してからぼかす */
static void image_blur(svg_render_scratch_t *s, uint8_t *pix, const svg_filter_image_t *im, const filter_plan_t *p) {
    const size_t unit = im->tint ? 1u : 8u;
    uint8_t *tmp = (uint8_t *)(((uintptr_t)s->edges + 15u) & ~(uintptr_t)15u);
    svg_fx_kernel_t k;
    svg_fx_kernel(&k, p->sx);
    if (k.radius > 0u) {
        const size_t pad = k.radius * unit;
        memset(tmp, 0, pad);
        for (uint32_t y = 0u; y < im->h; ++y) {
            uint8_t *row = pix + (size_t)y * im->stride;
            memcpy(tmp + pad, row, im->stride);
            memset(tmp + pad + im->stride, 0, pad + 16u);
            if (im->tint) svg_fx_fir_u8(row, 16u, tmp, 1u, im->stride / 16u, &k);
            else svg_fx_fir_u16((uint16_t *)(void *)row, 8u, (const uint16_t *)(const void *)tmp, 4u, im->stride / 16u, &k);
        }
    }
    svg_fx_kernel(&k, p->sy);
    if (k.radius > 0u) {
        const size_t pad = (size_t)k.radius * 16u;
        memset(tmp, 0, pad);
        memset(tmp + pad + (size_t)im->h * 16u, 0, pad);
        for (uint32_t x = 0u; x < im->stride; x += 16u) {
            uint8_t *col = pix + x;
            for (uint32_t y = 0u; y < im->h; ++y) memcpy(tmp + pad + (size_t)y * 16u, col + (size_t)y * im->stride, 16u);
            if (im->tint) svg_fx_fir_u8(col, im->stride, tmp, 16u, im->h, &k);
            else svg_fx_fir_u16((uint16_t *)(void *)col, im->stride / 2u, (const uint16_t *)(const void *)tmp, 8u, im->h, &k);
        }
    }
}

/* 1 行を絵へ移す。色つきは、黒の上に描いた色 (pass 0) と、白で描いた濃さ (pass 1) の 2 回で決まる */
static void image_store(const svg_renderer_ctx_t *ctx, const svg_filter_image_t *im, const uint16_t *src, uint8_t *row,
                        uint32_t pass, bool linear) {
    if (im->tint) {
        for (uint32_t x = 0u; x < im->w; ++x) {
            const uint32_t g = (src[x] >> 5) & 63u;
            row[x] = (uint8_t)((g << 2) | (g >> 4));
        }
        return;
    }
    uint16_t *q = (uint16_t *)(void *)row;
    if (pass == 0u) {
        for (uint32_t x = 0u; x < im->w; ++x) q[4u * x + 1u] = src[x];
        return;
    }
    for (uint32_t x = 0u; x < im->w; ++x, q += 4) {
        const uint32_t a = (src[x] >> 5) & 63u, c = q[1];
        if (a == 0u) {
            q[1] = 0u;
            continue;
        }
        /* 濃さを掛けた色を、元の色に戻してから光の強さにする */
        const uint32_t v[3] = { (c >> 11) * 255u * 63u / (31u * a), ((c >> 5) & 63u) * 255u / a, (c & 31u) * 255u * 63u / (31u * a) };
        q[0] = (uint16_t)(a * 32767u / 63u);
        for (uint32_t i = 0u; i < 3u; ++i) {
            const uint32_t n = (v[i] > 255u) ? 255u : v[i];
            q[i + 1u] = (uint16_t)((linear ? (uint32_t)ctx->filter_linear[n] : n * 32767u / 255u) * a / 63u);
        }
    }
}

/* 光の強さから、濃さを掛けた sRGB に戻す */
static void image_finish(const svg_renderer_ctx_t *ctx, const svg_filter_image_t *im, uint8_t *pix, bool linear) {
    static const float k_scale[3] = { 63488.0f, 2016.0f, 3968.0f };
    for (uint32_t y = 0u; y < im->h; ++y) {
        uint16_t *q = (uint16_t *)(void *)(pix + (size_t)y * im->stride);
        for (uint32_t x = 0u; x < im->w; ++x, q += 4) {
            const uint32_t a = q[0];
            if (a < 8u) {
                q[0] = q[1] = q[2] = q[3] = 0u;
                continue;
            }
            const float af = (float)a * (1.0f / 32767.0f), inv = 1.0f / (float)a;
            for (uint32_t i = 0u; i < 3u; ++i) {
                float c = (float)q[i + 1u] * inv;
                if (c > 1.0f) c = 1.0f;
                if (linear) {
                    const float t = sqrtf(c) * 256.0f;
                    uint32_t n = (uint32_t)t;
                    if (n > 255u) n = 255u;
                    c = ((float)ctx->filter_srgb[n] +
                         (t - (float)n) * (float)(ctx->filter_srgb[n + 1u] - ctx->filter_srgb[n])) * (1.0f / 65535.0f);
                }
                q[i + 1u] = (uint16_t)(c * af * k_scale[i] + 0.5f);
            }
            q[0] = (uint16_t)(a + (a >> 14)); /* 0..32768 */
        }
    }
}

static SVG_FX_NOINLINE bool image_make(svg_renderer_ctx_t *ctx, svg_render_scratch_t *s, const svg_render_node_table_t *nt,
                                       const uint8_t *ir_buf, const filter_def_t *f, uint32_t layer, const svg_filter_t *o,
                                       const svg_filter_image_t *im, const filter_plan_t *p) {
    uint8_t *pix = ctx->filter_memory + im->off;
    const bool linear = (f->layer[layer].flags & IR_FILTER_LINEAR_RGB) != 0u;
    const float k = 1.0f / (float)(1u << im->shift);
    node_stack_entry_t nodes[IR_MAX_PATH_DEPTH];
    memset(nodes, 0, sizeof(nodes));
    for (uint32_t i = 1u; i <= o->node_count; ++i) {
        nodes[i].node_id = o->nodes[i];
        nodes[i].opacity_taken = ((o->opacity_taken >> i) & 1u) != 0u;
    }
    nodes[o->node_count].xform = o->xform;

    scratch_begin(ctx, s, true);
    s->path_boxes = NULL;
    s->path_box_count = 0u;
    s->width = im->w;
    s->height = im->h;
    s->swap_rgb565_bytes = false;
    s->antialias = true;
    s->dither = true; /* 後でぼかすので、模様は消えて平均だけが残る */
    viewport_xform_t vp;
    vp.scale = ctx->filter_vp[0] * k;
    vp.off_x = (ctx->filter_vp[1] - (float)im->x0) * k;
    vp.off_y = (ctx->filter_vp[2] - (float)im->y0) * k;
    render_sub_t sub;
    memset(&sub, 0, sizeof(sub));
    sub.start = f->body;
    sub.nodes = nodes;
    sub.top = o->node_count;
    sub.each = 255u;
    fx_warp_t warp;
    float m[6];
    filter_to_screen(f, &o->xform, &vp, m);
    filter_plan_t small = *p;
    small.warp *= k;
    if (warp_set(&warp, s, f, &f->layer[layer], m, &small)) sub.warp = &warp;

    s->pool_used = 0u;
    s->group_used = 0u;
    const uint32_t row_px = ((uint32_t)im->w + 7u) & ~7u;
    uint32_t rows = (SVG_RENDER_POOL_BYTES / 2u) / (row_px * 2u);
    uint16_t *const pic = (uint16_t *)pool_take(s, (size_t)rows * row_px * 2u);
    const uint32_t mark = s->pool_used;
    memset(pix, 0, image_bytes(im));
    for (uint32_t pass = im->tint ? 1u : 0u; pass < 2u; ++pass) {
        sub.recolor = pass == 1u;
        sub.color = 0xFFFFFFFFu;
        for (uint32_t y = 0u; y < im->h;) {
            const uint32_t n = (im->h - y > rows) ? rows : im->h - y;
            s->pool_used = mark;
            s->group_used = 0u;
            s->clip_depth = 0u; /* 途中でやめた回の残りを捨てる */
            s->clip_edge_used = 0u;
            s->want_split = false;
            s->may_split = n > 1u;
            if (!render_part(s, nt, ir_buf, f->end, pic, 0u, im->w, (uint16_t)y, (uint16_t)n, (uint16_t)row_px, 0u, &vp, NULL, &sub)) {
                if (!s->want_split) return false;
                rows = (n + 1u) / 2u;
                continue;
            }
            for (uint32_t j = 0u; j < n; ++j) {
                image_store(ctx, im, pic + (size_t)j * row_px, pix + (size_t)(y + j) * im->stride, pass, linear);
            }
            y += n;
        }
    }
    s->pool_used = 0u;
    s->group_used = 0u;
    image_blur(s, pix, im, p);
    if (!im->tint) image_finish(ctx, im, pix, linear);
    return true;
}

/* 絵の大きさを決め、入りきるまで、いちばん大きい絵を縮める。置き場所を決め直すなら true */
static SVG_FX_NOINLINE bool images_place(svg_renderer_ctx_t *ctx, const svg_render_node_table_t *nt, const uint8_t *ir_buf,
                                         size_t ir_len, const viewport_xform_t *vp) {
    uint8_t coarser[SVG_RENDER_MAX_FILTERS][IR_MAX_FILTER_LAYERS];
    memset(coarser, 0, sizeof(coarser));
    ctx->filter_rough = false;
    for (;;) {
        uint32_t total = 0u, most = 0u, big_l = 0u;
        size_t big_f = 0u;
        bool layout = false;
        for (size_t i = 0u; i < ctx->filter_count; ++i) {
            svg_filter_t *o = &ctx->filters[i];
            filter_def_t f;
            float m[6];
            if (!read_filter(ir_buf, ir_len, o->start_off + 1u, node_table_find_path(nt, o->node_count ? o->nodes[o->node_count] : 0u), &f)) f.layer_count = 0u;
            else filter_to_screen(&f, &o->xform, vp, m);
            for (uint32_t l = 0u; l < IR_MAX_FILTER_LAYERS; ++l) {
                svg_filter_image_t *im = &o->image[l];
                im->w = im->h = im->stride = 0u;
                filter_plan_t p;
                if (l < f.layer_count) plan_layer(&f, &f.layer[l], m, &p);
                if (l >= f.layer_count || !p.blurred || coarser[i][l] == 0xFFu || (f.layer[l].flags & IR_FILTER_FLOOD)) {
                    im->key = 0u;
                    continue;
                }
                if (coarser[i][l]) plan_again(&f, &f.layer[l], m, p.shift + coarser[i][l], &p);
                if (!image_place(ctx, o, &p, o->one_color || (f.layer[l].flags & IR_FILTER_SOLID), im)) {
                    im->key = 0u;
                    continue;
                }
                const bool huge = im->w > SVG_RENDER_MAX_IMAGE || im->h > SVG_RENDER_MAX_IMAGE;
                const uint32_t bytes = huge ? UINT32_MAX / 256u : image_bytes(im);
                total += bytes;
                if (bytes > im->cap) layout = true;
                if (bytes > most) {
                    most = bytes;
                    big_f = i;
                    big_l = l;
                }
            }
        }
        if (total <= ctx->filter_bytes) return layout;
        if (ctx->filters[big_f].image[big_l].shift >= 7u) coarser[big_f][big_l] = 0xFFu;
        else coarser[big_f][big_l]++;
        ctx->filter_rough = true;
    }
}

/* 各フィルターの絵を用意する。scene: 同じ中身なら同じ番号。0 なら毎回作り直す */
static SVG_FX_NOINLINE void prepare_filters(svg_renderer_ctx_t *ctx, const svg_render_node_table_t *nt, const uint8_t *ir_buf,
                                            size_t ir_len, uint32_t scene) {
    ctx->filter_rough = false;
    if (ctx->filter_count == 0u) return;
    if (!ctx->filter_tables) {
        for (uint32_t i = 0u; i < 256u; ++i) ctx->filter_linear[i] = svg_fx_to_linear((uint8_t)i);
        for (uint32_t i = 0u; i <= 256u; ++i) {
            const float v = (float)i * (1.0f / 256.0f), e = svg_fx_to_srgb(v * v);
            ctx->filter_srgb[i] = (uint16_t)(((e > 1.0f) ? 1.0f : e) * 65535.0f + 0.5f);
        }
        ctx->filter_tables = true;
    }
    if (scene == 0u) scene = 0x80000000u | ++ctx->filter_frames;
    const viewport_xform_t vp = { ctx->filter_vp[0], ctx->filter_vp[1], ctx->filter_vp[2] };

    const bool layout = images_place(ctx, nt, ir_buf, ir_len, &vp);
    if (ctx->filter_rough) ctx->path_box_count = 0u; /* 範囲は予定の細かさで求めてある */
    if (layout) {
        uint32_t total = 0u, at = 0u;
        for (size_t i = 0u; i < ctx->filter_count; ++i) {
            for (uint32_t l = 0u; l < IR_MAX_FILTER_LAYERS; ++l) total += image_bytes(&ctx->filters[i].image[l]);
        }
        const uint32_t spare = ((uint32_t)ctx->filter_bytes - total) / (uint32_t)(SVG_RENDER_MAX_FILTERS * IR_MAX_FILTER_LAYERS);
        for (size_t i = 0u; i < SVG_RENDER_MAX_FILTERS; ++i) {
            for (uint32_t l = 0u; l < IR_MAX_FILTER_LAYERS; ++l) {
                svg_filter_image_t *im = &ctx->filters[i].image[l];
                im->key = 0u;
                im->off = at;
                im->cap = 0u;
                if (i >= ctx->filter_count || im->w == 0u) continue;
                uint32_t more = image_bytes(im) / 4u; /* 動いて少し広がっても、場所を決め直さずに済むように */
                if (more > spare) more = spare;
                im->cap = (image_bytes(im) + more) & ~15u;
                at += im->cap;
            }
        }
    }

    svg_render_scratch_t *s = ctx->filter_scratch ? ctx->filter_scratch : &ctx->scratch;
    for (size_t i = ctx->filter_count; i-- > 0u;) { /* 内側のフィルターほど後ろにある */
        svg_filter_t *o = &ctx->filters[i];
        filter_def_t f;
        float m[6];
        if (!read_filter(ir_buf, ir_len, o->start_off + 1u, node_table_find_path(nt, o->node_count ? o->nodes[o->node_count] : 0u), &f)) continue;
        filter_to_screen(&f, &o->xform, &vp, m);
        o->look = o->one_color ? 1u : 2u;
        for (uint32_t l = 0u; l < f.layer_count; ++l) {
            svg_filter_image_t *im = &o->image[l];
            o->look = o->look * 31u + (im->w ? im->shift + 1u : 0u);
            im->from = (uint8_t)l;
            if (im->w == 0u) continue;
            filter_plan_t p;
            plan_again(&f, &f.layer[l], m, im->shift, &p);
            uint32_t key = fold(o->key, &scene, sizeof(scene));
            const int32_t shape[6] = { im->x0, im->y0, im->w, im->h, im->shift, im->tint };
            key = fold(key, shape, sizeof(shape));
            key = fold(key, &f.val[1], f.param_count * sizeof(f.val[0]));
            key = fold(key, ctx->filter_vp, sizeof(ctx->filter_vp)) | 1u;
            /* 同じぼかしを重ねているだけなら、絵は 1 枚でよい */
            const ir_filter_layer_t *a = &f.layer[l];
            for (uint32_t j = 0u; j < l; ++j) {
                const svg_filter_image_t *e = &o->image[j];
                const ir_filter_layer_t *b = &f.layer[j];
                if (e->from == j && e->key != 0u && e->x0 == im->x0 && e->y0 == im->y0 && e->w == im->w && e->h == im->h &&
                    e->tint == im->tint && e->shift == im->shift && a->sx == b->sx && a->sy == b->sy &&
                    a->octaves == 0u && b->octaves == 0u && ((a->flags ^ b->flags) & IR_FILTER_LINEAR_RGB) == 0u) {
                    im->from = (uint8_t)j;
                    break;
                }
            }
            if (im->from != l) {
                im->key = 0u; /* 自分の場所には何も置いていない */
                continue;
            }
            if (im->key != key) im->key = image_make(ctx, s, nt, ir_buf, &f, l, o, im, &p) ? key : 0u;
        }
    }
}

/* 受信したシーンなら、その通し番号。外から渡された IR は、中身が同じかが分からないので 0 */
static uint32_t scene_of(const svg_renderer_ctx_t *ctx, const uint8_t *ir_buf, const svg_render_node_table_t *nt) {
    const uint32_t slot = ctx->active_slot;
    return (ir_buf == ctx->ir_slots[slot] && nt == &ctx->node_tables[slot]) ? ctx->slot_scene_id[slot] : 0u;
}


static bool render_ir_band_with(
    svg_renderer_ctx_t *ctx,
    const svg_render_node_table_t *nt,
    const uint8_t *ir_buf,
    size_t ir_len,
    uint16_t *band_fb,
    uint16_t band_y,
    uint16_t band_h,
    uint16_t stride_px,
    uint16_t clear_color
) {
    if (!ir_buf || ir_len > IR_MAX_BUFFER_BYTES) return false;
    if (band_y == 0u) {
        ctx->path_box_valid = compute_node_bboxes(ctx, nt, ir_buf, ir_len, ctx->cur_node_bbox,
                                                  ctx->path_boxes, &ctx->path_box_count);
        if (ctx->path_box_valid) prepare_filters(ctx, nt, ir_buf, ir_len, scene_of(ctx, ir_buf, nt));
        ctx->path_box_ir = ir_buf;
        ctx->path_box_len = ir_len;
        ctx->path_box_nt = nt;
        ctx->path_box_gen = ctx->scene_gen;
    }
    const bool use_boxes = ctx->path_box_valid && ctx->path_box_ir == ir_buf && ctx->path_box_len == ir_len &&
                           ctx->path_box_nt == nt && ctx->path_box_gen == ctx->scene_gen;
    scratch_begin(ctx, &ctx->scratch, use_boxes);
    return render_ir_rect_core(&ctx->scratch, nt, ir_buf, ir_len, band_fb, 0, ctx->width,
                               band_y, band_h, stride_px, clear_color);
}

bool svg_renderer_render_ir(svg_renderer_ctx_t *ctx, const uint8_t *ir_buf, size_t ir_len, uint16_t clear_color) {
    if (!ctx) return false;
    return render_ir_band_with(ctx, &ctx->node_tables[ctx->active_slot], ir_buf, ir_len,
                               ctx->framebuffer, 0, ctx->height, ctx->width, clear_color);
}

bool svg_renderer_render_ir_band(
    svg_renderer_ctx_t *ctx,
    const uint8_t *ir_buf,
    size_t ir_len,
    uint16_t *band_fb,
    uint16_t band_y,
    uint16_t band_h,
    uint16_t stride_px,
    uint16_t clear_color
) {
    if (!ctx) return false;
    return render_ir_band_with(ctx, &ctx->node_tables[ctx->active_slot], ir_buf, ir_len,
                               band_fb, band_y, band_h, stride_px, clear_color);
}

bool svg_renderer_render_active_band(
    svg_renderer_ctx_t *ctx,
    uint16_t *band_fb,
    uint16_t band_y,
    uint16_t band_h,
    uint16_t stride_px,
    uint16_t clear_color
) {
    if (!ctx) return false;

    /* フレーム境界 (band_y == 0) でのみ A/B スワップを実行し、バンド途中のティアリングを防止 */
    ctx_lock(ctx);
    if (band_y == 0 && ctx->commit_requested) {
        ctx->active_slot = (uint8_t)(1u - ctx->active_slot);
        ctx->pending_swap = false;
        ctx->commit_requested = false;
    }
    uint8_t slot = ctx->active_slot;
    const uint8_t *buf = ctx->ir_slots[slot];
    size_t len = ctx->ir_slot_len[slot];
    ctx_unlock(ctx);

    if (!buf || len == 0) return false;
    return render_ir_band_with(ctx, &ctx->node_tables[slot], buf, len,
                               band_fb, band_y, band_h, stride_px, clear_color);
}

bool svg_renderer_render_active(svg_renderer_ctx_t *ctx, uint16_t clear_color) {
    if (!ctx) return false;
    return svg_renderer_render_active_band(ctx, ctx->framebuffer, 0, ctx->height, ctx->width, clear_color);
}

/* -------------------------------------------------------------------------
 * 描き直す範囲の一覧 (Issue #36)。互いに重ならない四角を、少しだけ無駄を許してまとめる
 * ------------------------------------------------------------------------- */
#define DIRTY_WORK_MAX 32u
#define DIRTY_RECT_COST 1500 /* 四角を 1 つ増やす手間を、塗る画素の数に直したもの */

typedef struct {
    int32_t x0, y0, x1, y1;
} dirty_rect_t;

static int32_t dirty_area(const dirty_rect_t *r) { return (r->x1 - r->x0) * (r->y1 - r->y0); }

static dirty_rect_t dirty_union(const dirty_rect_t *a, const dirty_rect_t *b) {
    dirty_rect_t u = *a;
    if (b->x0 < u.x0) u.x0 = b->x0;
    if (b->y0 < u.y0) u.y0 = b->y0;
    if (b->x1 > u.x1) u.x1 = b->x1;
    if (b->y1 > u.y1) u.y1 = b->y1;
    return u;
}

static bool dirty_overlap(const dirty_rect_t *a, const dirty_rect_t *b) {
    return a->x0 < b->x1 && b->x0 < a->x1 && a->y0 < b->y1 && b->y0 < a->y1;
}

/* r を加える。重なる四角とは、まとめるか、r の重ならない部分だけを残すかの、塗る量が少ないほうにする */
static void dirty_add(dirty_rect_t *list, size_t *count, size_t cap, dirty_rect_t r) {
    dirty_rect_t work[DIRTY_WORK_MAX];
    size_t n_work = 1u, rounds = 0u;
    bool merge_only = false; /* 一覧があふれたか、長引いたら、四角は減る一方にする */
    work[0] = r;
    while (n_work > 0u) {
        r = work[--n_work];
        if (++rounds > 8u * DIRTY_WORK_MAX) merge_only = true;
        bool placed = false;
        for (size_t i = 0u; i < *count && !placed; ++i) {
            const dirty_rect_t e = list[i];
            const dirty_rect_t u = dirty_union(&e, &r);
            const bool over = dirty_overlap(&e, &r);
            if (!over && dirty_area(&u) > dirty_area(&e) + dirty_area(&r) + DIRTY_RECT_COST) continue;
            placed = true;
            if (over && !merge_only && n_work + 4u <= DIRTY_WORK_MAX) {
                /* r から e を除いた残り (4 つまで) */
                dirty_rect_t p[4];
                size_t n = 0u;
                int32_t rest = 0;
                const int32_t my0 = (r.y0 > e.y0) ? r.y0 : e.y0, my1 = (r.y1 < e.y1) ? r.y1 : e.y1;
                if (r.y0 < e.y0) p[n++] = (dirty_rect_t){ r.x0, r.y0, r.x1, e.y0 };
                if (r.y1 > e.y1) p[n++] = (dirty_rect_t){ r.x0, e.y1, r.x1, r.y1 };
                if (r.x0 < e.x0) p[n++] = (dirty_rect_t){ r.x0, my0, e.x0, my1 };
                if (r.x1 > e.x1) p[n++] = (dirty_rect_t){ e.x1, my0, r.x1, my1 };
                for (size_t k = 0u; k < n; ++k) rest += dirty_area(&p[k]) + DIRTY_RECT_COST;
                if (dirty_area(&u) > dirty_area(&e) + rest) {
                    for (size_t k = 0u; k < n; ++k) work[n_work++] = p[k];
                    break;
                }
            }
            list[i] = list[--*count];
            work[n_work++] = u;
        }
        if (placed) continue;
        if (*count < cap) {
            list[(*count)++] = r;
            continue;
        }
        size_t best = 0u;
        int32_t best_cost = INT32_MAX;
        for (size_t i = 0u; i < *count; ++i) {
            const dirty_rect_t u = dirty_union(&list[i], &r);
            const int32_t cost = dirty_area(&u) - dirty_area(&list[i]);
            if (cost < best_cost) {
                best_cost = cost;
                best = i;
            }
        }
        work[n_work++] = dirty_union(&list[best], &r);
        list[best] = list[--*count];
        merge_only = true;
    }
}

static void dirty_add_box(const svg_renderer_ctx_t *ctx, dirty_rect_t *list, size_t *count, size_t cap,
                          const svg_node_bbox_t *b) {
    if (!b->valid) return;
    dirty_rect_t r = { b->x0, b->y0, b->x1, b->y1 };
    if (r.x0 < 0) r.x0 = 0;
    if (r.y0 < 0) r.y0 = 0;
    if (ctx->still_end > 0u && r.x0 < r.x1) { /* 取っておく絵の升目に合わせる */
        r.x0 &= ~(int32_t)(SVG_RENDER_STILL_STEP - 1u);
        r.x1 = (r.x1 + (int32_t)SVG_RENDER_STILL_STEP - 1) & ~(int32_t)(SVG_RENDER_STILL_STEP - 1u);
    }
    if (r.x1 > (int32_t)ctx->width)  r.x1 = (int32_t)ctx->width;
    if (r.y1 > (int32_t)ctx->height) r.y1 = (int32_t)ctx->height;
    if (r.x0 < r.x1 && r.y0 < r.y1) dirty_add(list, count, cap, r);
}

/* IR の位置 start_off から始まるグループ・フィルターが画面に出る範囲を加える */
static void dirty_add_start(const svg_renderer_ctx_t *ctx, dirty_rect_t *list, size_t *count, size_t cap, uint32_t start_off) {
    svg_node_bbox_t b = { 0, 0, (int16_t)ctx->width, (int16_t)ctx->height, true };
    bool nested = false;
    for (size_t i = 0u; i < ctx->path_box_count; ++i) {
        const svg_path_box_t *p = &ctx->path_boxes[i];
        if (p->start_off != start_off) continue;
        for (size_t k = 0u; k < ctx->filter_count; ++k) { /* フィルターの中なら、外へにじむ分が要る: 全面にする */
            const uint32_t from = ctx->filters[k].start_off;
            for (size_t j = 0u; j < i && from < start_off; ++j) {
                if (ctx->path_boxes[j].start_off == from && ctx->path_boxes[j].end_off > start_off) nested = true;
            }
        }
        if (!nested) b = (svg_node_bbox_t){ p->x0, p->y0, p->x1, p->y1, true };
        break;
    }
    dirty_add_box(ctx, list, count, cap, &b);
}

void svg_renderer_invalidate(svg_renderer_ctx_t *ctx) {
    if (ctx) ctx->has_last_frame = false;
}

#define DIRTY_RECTS_MAX 16u
#define STILL_FRAMES 8u /* これだけのあいだ変わらなければ、動かない部分とみなす */

static size_t still_cells(const svg_renderer_ctx_t *ctx) {
    return (size_t)((ctx->width + SVG_RENDER_STILL_STEP - 1u) / SVG_RENDER_STILL_STEP) * ctx->height;
}

size_t svg_renderer_still_bytes(const svg_renderer_ctx_t *ctx) {
    return ctx ? (size_t)ctx->width * ctx->height * sizeof(uint16_t) + still_cells(ctx) : 0u;
}

bool svg_renderer_set_still_memory(svg_renderer_ctx_t *ctx, void *memory, size_t bytes) {
    if (!ctx) return false;
    const bool ok = memory && ((uintptr_t)memory & 1u) == 0u && bytes >= svg_renderer_still_bytes(ctx);
    ctx->still = ok ? (uint16_t *)memory : NULL;
    ctx->still_end = 0u;
    ctx->has_last_frame = false;
    return ok;
}

/* 先頭から、しばらく変わっていない所までの終わりを決める。restart: 取ってある絵はもう使えない */
static void still_plan(svg_renderer_ctx_t *ctx, const uint8_t *buf, size_t len, const bool *dirty, bool restart) {
    if (!ctx->still) return;
    if (restart) {
        ctx->still_clock = 0u;
        ctx->still_end = 0u;
        for (size_t n = 0u; n < IR_MAX_NODES; ++n) ctx->node_moved[n] = UINT32_MAX;
        return;
    }
    const uint32_t now = ++ctx->still_clock;
    uint32_t end = (uint32_t)len;
    for (size_t n = 1u; n < IR_MAX_NODES; ++n) {
        if (dirty[n]) ctx->node_moved[n] = now;
        if (ctx->node_moved[n] == UINT32_MAX || now - ctx->node_moved[n] >= STILL_FRAMES) continue;
        const uint32_t from = (ctx->node_from[n] == UINT32_MAX) ? 0u : ctx->node_from[n];
        if (from < end) end = from;
    }
    for (size_t i = 0u; i < ctx->filter_count; ++i) {
        if (ctx->filters[i].look != ctx->filters[i].last_look && ctx->filters[i].start_off < end) end = ctx->filters[i].start_off;
    }
    if (ctx->groups_apart != ctx->last_groups_apart) {
        for (size_t i = 0u; i < ctx->path_box_count; ++i) {
            const uint32_t at = ctx->path_boxes[i].start_off;
            if (at >= end) break;
            if (buf[at] == IR_OP_PUSH_GROUP) end = at;
        }
    }
    /* グループとフィルターは、まとめて 1 つの絵にしてから重ねるので、途中では切れない */
    for (size_t i = 0u; i < ctx->path_box_count; ++i) {
        const svg_path_box_t *b = &ctx->path_boxes[i];
        if (b->start_off >= end) break;
        if ((uint32_t)b->end_off > end && (buf[b->start_off] == IR_OP_PUSH_GROUP || buf[b->start_off] == IR_OP_FILTER)) end = b->start_off;
    }
    /* 始まったばかりの絵では、何が動くのかがまだ分からない */
    if (now < 2u || ctx->path_box_count == 0u || ctx->path_box_count >= SVG_RENDER_MAX_BAND_PATHS) end = 0u;
    viewport_xform_t vp;
    uint32_t c0, c1;
    uint8_t rule;
    float w;
    size_t plain = 0u;
    ctx->scratch.width = ctx->width;
    ctx->scratch.height = ctx->height;
    if (end > 0u && !detect_fullscreen_opaque_bg(&ctx->scratch, buf, len, &vp, &c0, &rule, &c1, &w, &plain)) plain = 0u;
    ctx->still_plain = (uint32_t)plain;
    if (end <= plain) end = 0u;
    if (end != ctx->still_end) memset(ctx->still + (size_t)ctx->width * ctx->height, 0, still_cells(ctx));
    ctx->still_end = end;
}

bool svg_renderer_begin_changes(
    svg_renderer_ctx_t *ctx,
    uint16_t clear_color,
    svg_rect_t *rects,
    size_t cap,
    size_t *count
) {
    if (count) *count = 0u;
    if (!ctx || !rects || !count || cap == 0u || ctx->width == 0 || ctx->height == 0) return false;
    if (cap > DIRTY_RECTS_MAX) cap = DIRTY_RECTS_MAX;

    /* 上書き表はロックの中で写す。描いている間に届いた分が混ざると、範囲の計算と絵が食い違う */
    bool dirty_snap[IR_MAX_NODES];
    ctx_lock(ctx);
    if (ctx->commit_requested) {
        ctx->active_slot = (uint8_t)(1u - ctx->active_slot);
        ctx->pending_swap = false;
        ctx->commit_requested = false;
    }
    const uint8_t slot = ctx->active_slot;
    const uint8_t *buf = ctx->ir_slots[slot];
    const size_t len = ctx->ir_slot_len[slot];
    const uint32_t scene_id = ctx->slot_scene_id[slot];
    memcpy(dirty_snap, ctx->node_dirty[slot], sizeof(dirty_snap));
    memset(ctx->node_dirty[slot], 0, sizeof(ctx->node_dirty[slot]));
    bool need_full = !ctx->has_last_frame ||
                     ctx->last_frame_slot != slot ||
                     ctx->last_frame_scene_id != scene_id ||
                     ctx->last_clear_color != clear_color ||
                     ctx->last_antialias != ctx->antialias ||
                     ctx->last_byte_swap != ctx->swap_rgb565_bytes;
    bool any_dirty = need_full;
    for (size_t n = 1; n < IR_MAX_NODES && !any_dirty; ++n) any_dirty = dirty_snap[n];
    if (any_dirty) ctx->frame_nodes = ctx->node_tables[slot];
    ctx_unlock(ctx);

    if (!buf || len == 0) return false;
    ctx->frame_slot = slot;
    ctx->frame_clear_color = clear_color;
    if (!any_dirty) return true;

    ctx->path_box_valid = false; /* 帯描画の分は使えなくなる */
    if (!compute_node_bboxes(ctx, &ctx->frame_nodes, buf, len, ctx->cur_node_bbox,
                             ctx->path_boxes, &ctx->path_box_count)) {
        ctx->has_last_frame = false;
        return false;
    }

    prepare_filters(ctx, &ctx->frame_nodes, buf, len, scene_id);
    if (ctx->filter_rough || ctx->last_filter_rough) need_full = true;
    for (size_t i = 0u; i < ctx->filter_count; ++i) {
        if (ctx->filters[i].cut != ctx->filters[i].last_cut) need_full = true;
        ctx->filters[i].last_cut = ctx->filters[i].cut;
    }
    ctx->last_filter_rough = ctx->filter_rough;
    still_plan(ctx, buf, len, dirty_snap, need_full);
    shapes_plan(ctx, buf, len, slot, scene_id);

    if (need_full) {
        ctx->has_last_frame = true;
        ctx->last_frame_slot = slot;
        ctx->last_frame_scene_id = scene_id;
        ctx->last_clear_color = clear_color;
        ctx->last_antialias = ctx->antialias;
        ctx->last_byte_swap = ctx->swap_rgb565_bytes;
        rects[0] = (svg_rect_t){ 0, 0, ctx->width, ctx->height };
        *count = 1u;
    } else {
        dirty_rect_t list[DIRTY_RECTS_MAX];
        size_t n_list = 0u;
        for (size_t n = 1; n < IR_MAX_NODES; ++n) {
            if (!dirty_snap[n]) continue;
            dirty_add_box(ctx, list, &n_list, cap, &ctx->last_node_bbox[n]);
            dirty_add_box(ctx, list, &n_list, cap, &ctx->cur_node_bbox[n]);
        }
        /* 描き方が切り替わったグループとフィルターは、動いていない部分の端数も変わる */
        for (size_t i = 0u; i < ctx->filter_count; ++i) {
            if (ctx->filters[i].look != ctx->filters[i].last_look) dirty_add_start(ctx, list, &n_list, cap, ctx->filters[i].start_off);
        }
        uint64_t turned = ctx->groups_apart ^ ctx->last_groups_apart;
        for (size_t i = 0u; i < ctx->path_box_count && turned != 0u; ++i) {
            const uint32_t at = ctx->path_boxes[i].start_off;
            if (buf[at] != IR_OP_PUSH_GROUP) continue;
            if (turned & 1u) dirty_add_start(ctx, list, &n_list, cap, at);
            turned >>= 1;
        }
        for (size_t i = 0u; i < n_list; ++i) {
            rects[i] = (svg_rect_t){ (uint16_t)list[i].x0, (uint16_t)list[i].y0,
                                     (uint16_t)(list[i].x1 - list[i].x0), (uint16_t)(list[i].y1 - list[i].y0) };
        }
        *count = n_list;
    }
    for (size_t i = 0u; i < ctx->filter_count; ++i) ctx->filters[i].last_look = ctx->filters[i].look;
    ctx->last_groups_apart = ctx->groups_apart;
    memcpy(ctx->last_node_bbox, ctx->cur_node_bbox, sizeof(ctx->last_node_bbox));
    return true;
}

bool svg_renderer_render_rect(svg_renderer_ctx_t *ctx, svg_render_scratch_t *scratch, svg_rect_t rect) {
    if (!ctx || !ctx->framebuffer) return false;
    if (rect.w == 0u || rect.h == 0u) return true;
    if ((uint32_t)rect.x + rect.w > ctx->width || (uint32_t)rect.y + rect.h > ctx->height) return false;
    if (!scratch) scratch = &ctx->scratch;
    scratch_begin(ctx, scratch, true);
    if (ctx->still_end > 0u) {
        scratch->still = ctx->still;
        scratch->still_ok = (uint8_t *)(ctx->still + (size_t)ctx->width * ctx->height);
        scratch->still_end = ctx->still_end;
        scratch->still_plain = ctx->still_plain;
    }
    if (ctx->antialias && ctx->width <= SVG_RENDER_MAX_WIDTH) scratch->shapes = ctx->shapes;
    return render_ir_rect_core(scratch, &ctx->frame_nodes, ctx->ir_slots[ctx->frame_slot],
                               ctx->ir_slot_len[ctx->frame_slot],
                               ctx->framebuffer + (size_t)rect.y * (size_t)ctx->width,
                               rect.x, (uint16_t)(rect.x + rect.w), rect.y, rect.h, ctx->width,
                               ctx->frame_clear_color);
}

bool svg_renderer_render_changes(
    svg_renderer_ctx_t *ctx,
    uint16_t clear_color,
    svg_rect_t *changed
) {
    if (changed) *changed = (svg_rect_t){ 0, 0, 0, 0 };
    if (!ctx || !ctx->framebuffer) return false;
    svg_rect_t rects[DIRTY_RECTS_MAX];
    size_t count;
    if (!svg_renderer_begin_changes(ctx, clear_color, rects, DIRTY_RECTS_MAX, &count)) return false;
    uint16_t x0 = UINT16_MAX, y0 = UINT16_MAX, x1 = 0u, y1 = 0u;
    for (size_t i = 0u; i < count; ++i) {
        const svg_rect_t r = rects[i];
        if (!svg_renderer_render_rect(ctx, NULL, r)) {
            svg_renderer_invalidate(ctx);
            return false;
        }
        if (r.x < x0) x0 = r.x;
        if (r.y < y0) y0 = r.y;
        if (r.x + r.w > x1) x1 = (uint16_t)(r.x + r.w);
        if (r.y + r.h > y1) y1 = (uint16_t)(r.y + r.h);
    }
    if (changed && count > 0u) *changed = (svg_rect_t){ x0, y0, (uint16_t)(x1 - x0), (uint16_t)(y1 - y0) };
    return true;
}

size_t svg_renderer_pick(const svg_renderer_ctx_t *ctx, int32_t x, int32_t y, int32_t margin, uint16_t *ids, size_t cap) {
    size_t n = 0u;
    if (!ctx) return 0u;
    for (uint16_t id = 1u; id < IR_MAX_NODES; ++id) {
        const svg_node_bbox_t *b = &ctx->cur_node_bbox[id];
        if (!b->valid || x < b->x0 - margin || x >= b->x1 + margin || y < b->y0 - margin || y >= b->y1 + margin) continue;
        if (ids && n < cap) ids[n] = id;
        n++;
    }
    return n;
}
