#include "renderer.h"
#include "renderer_pie.h"
#include <string.h>
#include <math.h>

/* =========================================================================
 * 色変換・RGB565 アルファブレンディング・バイトスワップ
 * ========================================================================= */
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
    float sx = (float)nx * (1.0f / 65536.0f);
    float sy = (float)ny * (1.0f / 65536.0f);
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

typedef struct {
    svg_renderer_ctx_t *ctx;
    const struct screen_grad *stroke_sg; /* 線のグラデーション (NULL = 単色) */
    path_dash_t dash;
    size_t edge_count;
    size_t seg_count;
    float  min_x;
    float  max_x;
    float  min_y;
    float  max_y;
    float  seg_min_y;
    float  seg_max_y;
    bool   next_seg_subpath_start;
} path_builder_t;

static void pb_reset(path_builder_t *pb, svg_renderer_ctx_t *ctx) {
    pb->ctx = ctx;
    pb->stroke_sg = NULL;
    pb->edge_count = 0;
    pb->seg_count = 0;
    pb->min_x = 1e9f;
    pb->max_x = -1e9f;
    pb->min_y = 1e9f;
    pb->max_y = -1e9f;
    pb->seg_min_y = 1e9f;
    pb->seg_max_y = -1e9f;
    pb->next_seg_subpath_start = true;
    pb->dash.count = 0u;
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

static void pb_add_segment(path_builder_t *pb, float x0, float y0, float x1, float y1, bool for_stroke) {
    if (for_stroke && pb->dash.count > 0u) {
        pb_add_dashed_segment(pb, x0, y0, x1, y1);
    } else if (for_stroke && pb->seg_count < SVG_RENDER_MAX_SEGMENTS) {
        pb_push_stroke_seg(pb, x0, y0, x1, y1, pb->next_seg_subpath_start);
        pb->next_seg_subpath_start = false;
    }

    /* 水平エッジはスキャンライン交差に寄与しないためスキップ */
    if (fabsf(y1 - y0) < 1e-5f) return;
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
            pb_add_segment(pb, c.x0, c.y0, c.x3, c.y3, for_stroke);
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
/* ゼロヒープ・非再帰インプレース Shell sort (Knuth ギャップ列) で y0 昇順ソート */
static void sort_edges_by_y0(svg_render_edge_t *edges, size_t n) {
    size_t gap = 1u;
    while (gap < n / 3u) gap = gap * 3u + 1u;
    while (gap >= 1u) {
        for (size_t i = gap; i < n; ++i) {
            svg_render_edge_t key = edges[i];
            size_t j = i;
            while (j >= gap && edges[j - gap].y0 > key.y0) {
                edges[j] = edges[j - gap];
                j -= gap;
            }
            edges[j] = key;
        }
        gap /= 3u;
    }
}

/* Issue #19: パスクリップ時のみ 1 スキャンライン分のクリップマスク (0 / 255) を生成・キャッシュ */
static const uint8_t *ensure_clip_row(svg_renderer_ctx_t *ctx, int32_t y, const render_target_t *rt) {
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
            int32_t s0 = (int32_t)ceilf(cr[i].x - 0.5f);
            int32_t s1 = (int32_t)floorf(cr[i + 1].x - 0.5f) + 1;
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
    const uint32_t *lut_frac; /* NULL = ディザなし */
} screen_grad_t;

static void build_screen_grad(
    svg_renderer_ctx_t *ctx,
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
        transform_to_screen(m, vp, fg->x0 + fg->ax, fg->y0 + fg->ay, &spx, &spy);
        transform_to_screen(m, vp, fg->x0 + fg->bx, fg->y0 + fg->by, &sqx, &sqy);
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
            out->is_concentric = (fabsf(fu) < 1e-6f && fabsf(fv) < 1e-6f);
        }
    }
    if (!fg->is_radial && !out->degenerate && fabsf(out->dx_norm) < 1e-6f) {
        out->is_vertical = true;
    }

    bool all_opaque = (opacity_u8 == 255u);
    uint8_t n = fg->stop_count;
    for (uint32_t i = 0; i < 256u; ++i) {
        float t = (float)i * (1.0f / 255.0f);
        uint32_t rgba;
        if (t <= fg->stop_off[0]) {
            rgba = fg->stop_rgba[0];
        } else if (t >= fg->stop_off[n - 1u]) {
            rgba = fg->stop_rgba[n - 1u];
        } else {
            uint8_t si = 0u;
            while (si + 1u < n && t > fg->stop_off[si + 1u]) si++;
            float o0 = fg->stop_off[si];
            float o1 = fg->stop_off[si + 1u];
            float u = (o1 > o0 + 1e-7f) ? ((t - o0) / (o1 - o0)) : 1.0f;
            if (u < 0.0f) u = 0.0f;
            if (u > 1.0f) u = 1.0f;
            uint32_t c0 = fg->stop_rgba[si];
            uint32_t c1 = fg->stop_rgba[si + 1u];
            uint32_t r = (uint32_t)((float)((c0 >> 24) & 0xFFu) + ((float)((c1 >> 24) & 0xFFu) - (float)((c0 >> 24) & 0xFFu)) * u + 0.5f);
            uint32_t g = (uint32_t)((float)((c0 >> 16) & 0xFFu) + ((float)((c1 >> 16) & 0xFFu) - (float)((c0 >> 16) & 0xFFu)) * u + 0.5f);
            uint32_t b = (uint32_t)((float)((c0 >> 8)  & 0xFFu) + ((float)((c1 >> 8)  & 0xFFu) - (float)((c0 >> 8)  & 0xFFu)) * u + 0.5f);
            uint32_t a = (uint32_t)((float)( c0        & 0xFFu) + ((float)( c1        & 0xFFu) - (float)( c0        & 0xFFu)) * u + 0.5f);
            rgba = ((r & 0xFFu) << 24) | ((g & 0xFFu) << 16) | ((b & 0xFFu) << 8) | (a & 0xFFu);
        }
        if (opacity_u8 < 255u) {
            uint32_t ga = div255_exact((rgba & 0xFFu) * (uint32_t)opacity_u8 + 127u);
            rgba = (rgba & 0xFFFFFF00u) | ga;
        }
        ctx->grad_lut[i] = rgba;
        uint16_t c565 = (uint16_t)((((rgba >> 24) & 0xF8u) << 8) |
                                   (((rgba >> 16) & 0xFCu) << 3) |
                                   (((rgba >> 8)  & 0xFFu) >> 3));
        ctx->grad_lut565[i] = swap ? (uint16_t)((c565 >> 8) | (c565 << 8)) : c565;
        if ((rgba & 0xFFu) != 255u) all_opaque = false;
        if (ctx->dither) {
            uint32_t r = ((rgba >> 24) * 31u * 32u + 127u) / 255u;
            uint32_t g = (((rgba >> 16) & 0xFFu) * 63u * 32u + 127u) / 255u;
            uint32_t b = (((rgba >> 8) & 0xFFu) * 31u * 32u + 127u) / 255u;
            ctx->grad_lut_frac[i] = (r << 22) | (g << 11) | b;
        }
    }
    out->lut_frac = ctx->dither ? ctx->grad_lut_frac : NULL;
    out->all_opaque = all_opaque;
    out->lut = ctx->grad_lut;
    out->lut565 = ctx->grad_lut565;
}

static inline uint16_t pack_rgba_to_rgb565(uint32_t rgba, bool swap) {
    uint16_t c = (uint16_t)((((rgba >> 24) & 0xF8u) << 8) |
                            (((rgba >> 16) & 0xFCu) << 3) |
                            (((rgba >> 8)  & 0xFFu) >> 3));
    return swap ? (uint16_t)((c >> 8) | (c << 8)) : c;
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

static inline uint32_t grad_lut_idx_q24(int64_t t_q, uint8_t spread) {
    const int64_t one_q = (int64_t)1 << 24;
    int32_t tc;
    if (spread == IR_GRAD_SPREAD_REPEAT) {
        tc = (int32_t)(t_q & (one_q - 1));
    } else if (spread == IR_GRAD_SPREAD_REFLECT) {
        int32_t m = (int32_t)(t_q & ((one_q << 1) - 1));
        tc = (m > (int32_t)one_q) ? ((int32_t)(one_q << 1) - m) : m;
    } else {
        tc = (t_q <= 0) ? 0 : ((t_q >= one_q) ? (int32_t)one_q : (int32_t)t_q);
    }
    return (uint32_t)(((int64_t)tc * 255 + (one_q >> 1)) >> 24);
}

static inline float eval_radial_t(const screen_grad_t *sg, float u, float v) {
    if (sg->is_concentric) {
        float a = u * u + v * v;
        if (sg->spread == IR_GRAD_SPREAD_PAD && a >= 1.0f) return 1.0f;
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

static const uint8_t k_bayer8[8][8] = {
    {  0, 32,  8, 40,  2, 34, 10, 42 }, { 48, 16, 56, 24, 50, 18, 58, 26 },
    { 12, 44,  4, 36, 14, 46,  6, 38 }, { 60, 28, 52, 20, 62, 30, 54, 22 },
    {  3, 35, 11, 43,  1, 33,  9, 41 }, { 51, 19, 59, 27, 49, 17, 57, 25 },
    { 15, 47,  7, 39, 13, 45,  5, 37 }, { 63, 31, 55, 23, 61, 29, 53, 21 }
};

/* x から n 画素 (n <= 8) の LUT 番号。8 画素の両端だけ厳密に解き、間は直線でつなぐ */
static void grad_span_indices(const screen_grad_t *sg, int32_t x, int32_t n, int32_t y, uint8_t *out) {
    float px = (float)x + 0.5f - sg->x0;
    float py = (float)y + 0.5f - sg->y0;
    if (sg->degenerate) {
        memset(out, 255, (size_t)n);
        return;
    }
    float t0, t1;
    if (!sg->is_radial) {
        t0 = px * sg->dx_norm + py * sg->dy_norm;
        t1 = t0 + (float)(n - 1) * sg->dx_norm;
    } else {
        float u = sg->im00 * px + sg->im01 * py;
        float v = sg->im10 * px + sg->im11 * py;
        float ue = u + sg->im00 * (float)(n - 1);
        float ve = v + sg->im10 * (float)(n - 1);
        t0 = eval_radial_t(sg, u, v);
        t1 = eval_radial_t(sg, ue, ve);
        bool flat = (sg->spread == IR_GRAD_SPREAD_PAD && t0 >= 1.0f && t1 >= 1.0f) ||
                    (t0 > 0.15f && t1 > 0.15f && fabsf(t1 - t0) < 0.25f &&
                     (sg->spread == IR_GRAD_SPREAD_PAD || floorf(t0) == floorf(t1)));
        if (!flat) {
            for (int32_t i = 0; i < n; ++i, u += sg->im00, v += sg->im10) {
                out[i] = (uint8_t)(apply_grad_spread(eval_radial_t(sg, u, v), sg->spread) * 255.0f + 0.5f);
            }
            return;
        }
    }
    int64_t t_q = (int64_t)llroundf(t0 * 16777216.0f);
    int64_t dt_q = (n > 1) ? (int64_t)llroundf((t1 - t0) / (float)(n - 1) * 16777216.0f) : 0;
    for (int32_t i = 0; i < n; ++i, t_q += dt_q) out[i] = (uint8_t)grad_lut_idx_q24(t_q, sg->spread);
}

/* ディザつきの 1 行。8 の倍数の x で区切るので、帯・部分描画でも同じ番号になる */
static void fill_grad_span_dither(
    uint16_t *row, int32_t x0, int32_t x1, int32_t y, uint8_t cov8,
    const screen_grad_t *sg, bool swap, const uint8_t *cm, const uint8_t *mm
) {
    const uint8_t *thr = k_bayer8[y & 7];
    for (int32_t bx = x0 & ~7; bx <= x1; bx += 8) {
        uint8_t idx[8];
        grad_span_indices(sg, bx, 8, y, idx);
        int32_t s = (bx < x0) ? x0 - bx : 0;
        int32_t e = (bx + 7 > x1) ? x1 - bx : 7;
        for (int32_t i = s; i <= e; ++i) {
            int32_t x = bx + i;
            if (cm && !cm[x]) continue;
            uint32_t rgba = sg->lut[idx[i]];
            uint32_t sa = rgba & 0xFFu;
            if (cov8 != 255u) sa = div255_exact(sa * (uint32_t)cov8 + 127u);
            if (mm) sa = div255_exact(sa * (uint32_t)mm[x] + 127u);
            if (sa == 0u) continue;
            uint16_t c;
            if (sa == 255u) {
                uint32_t w = sg->lut_frac[idx[i]] + (uint32_t)(thr[i] >> 1) * 0x00400801u;
                c = (uint16_t)(((w >> 16) & 0xF800u) | ((w >> 11) & 0x07E0u) | ((w >> 5) & 0x001Fu));
            } else {
                /* 端数を残したまま混ぜ、最後に 1 度だけしきい値で丸める (sa が 0 に近ければ下地のまま) */
                uint32_t d = swap ? bswap16(row[x]) : row[x];
                uint32_t k = (255u - sa) * 255u;
                uint32_t t = ((uint32_t)thr[i] * 2u + 1u) * 508u;
                uint32_t r = ((rgba >> 24) * sa * 31u + (d >> 11) * k + t) / 65025u;
                uint32_t g = (((rgba >> 16) & 0xFFu) * sa * 63u + ((d >> 5) & 63u) * k + t) / 65025u;
                uint32_t b = (((rgba >> 8) & 0xFFu) * sa * 31u + (d & 31u) * k + t) / 65025u;
                c = (uint16_t)((r << 11) | (g << 5) | b);
            }
            row[x] = swap ? bswap16(c) : c;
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
    if (sg->lut_frac) {
        fill_grad_span_dither(row, x0, x1, y, cov8, sg, swap, cm, mm);
        return;
    }
    if (!sg->is_radial) {
        /* Issue #55: 垂直 linearGradient (dx_norm == 0) は 1行 = 1定数色 */
        if (sg->is_vertical || sg->degenerate) {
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

        /* Issue #55: 不透明 linearGradient は固定小数点ステップ + RGB565 LUT 直接参照 */
        if (sg->all_opaque && cov8 == 255u && !mm) {
            float t_start = ((float)x0 + 0.5f - sg->x0) * sg->dx_norm +
                            ((float)y  + 0.5f - sg->y0) * sg->dy_norm;
            int64_t t_q = (int64_t)llroundf(t_start * 16777216.0f);
            int64_t dt_q = (int64_t)llroundf(sg->dx_norm * 16777216.0f);
            const uint16_t *lut565 = sg->lut565;
            uint8_t spread = sg->spread;
            if (!cm) {
                for (int32_t x = x0; x <= x1; ++x, t_q += dt_q) {
                    row[x] = lut565[grad_lut_idx_q24(t_q, spread)];
                }
            } else {
                for (int32_t x = x0; x <= x1; ++x, t_q += dt_q) {
                    if (cm[x]) row[x] = lut565[grad_lut_idx_q24(t_q, spread)];
                }
            }
            return;
        }

        float t = ((float)x0 + 0.5f - sg->x0) * sg->dx_norm +
                  ((float)y  + 0.5f - sg->y0) * sg->dy_norm;
        float dt = sg->dx_norm;
        for (int32_t x = x0; x <= x1; ++x, t += dt) {
            if (cm && !cm[x]) continue;
            float tc = apply_grad_spread(t, sg->spread);
            uint32_t idx = (uint32_t)(tc * 255.0f + 0.5f);
            write_grad_idx_pixel(row, x, idx, cov8, sg, swap, mm);
        }
    } else {
        if (sg->degenerate) {
            uint32_t idx = 255u;
            for (int32_t x = x0; x <= x1; ++x) {
                if (cm && !cm[x]) continue;
                write_grad_idx_pixel(row, x, idx, cov8, sg, swap, mm);
            }
            return;
        }
        float px = (float)x0 + 0.5f - sg->x0;
        float py = (float)y  + 0.5f - sg->y0;
        float u = sg->im00 * px + sg->im01 * py;
        float v = sg->im10 * px + sg->im11 * py;
        float du_step = sg->im00;
        float dv_step = sg->im10;
        /* Issue #55: radialGradient は 8px 区間線形補間 + 中心近傍のみ厳密 sqrtf */
        for (int32_t x = x0; x <= x1; ) {
            int32_t seg_end = x + 7;
            if (seg_end > x1) seg_end = x1;
            int32_t seg_len = seg_end - x;
            if (seg_len >= 3) {
                float u_end = u + du_step * (float)seg_len;
                float v_end = v + dv_step * (float)seg_len;
                float t0 = eval_radial_t(sg, u, v);
                float t1 = eval_radial_t(sg, u_end, v_end);
                bool can_interp = false;
                if (sg->spread == IR_GRAD_SPREAD_PAD && t0 >= 1.0f && t1 >= 1.0f) {
                    can_interp = true;
                } else if (t0 > 0.15f && t1 > 0.15f && fabsf(t1 - t0) < 0.25f) {
                    if (sg->spread == IR_GRAD_SPREAD_PAD || floorf(t0) == floorf(t1)) {
                        can_interp = true;
                    }
                }
                if (can_interp) {
                    int64_t t_q = (int64_t)llroundf(t0 * 16777216.0f);
                    int64_t dt_q = (int64_t)llroundf(((t1 - t0) / (float)seg_len) * 16777216.0f);
                    if (sg->all_opaque && cov8 == 255u && !mm) {
                        const uint16_t *lut565 = sg->lut565;
                        uint8_t spread = sg->spread;
                        for (int32_t sx = x; sx <= seg_end; ++sx, t_q += dt_q) {
                            if (!cm || cm[sx]) row[sx] = lut565[grad_lut_idx_q24(t_q, spread)];
                        }
                    } else {
                        for (int32_t sx = x; sx <= seg_end; ++sx, t_q += dt_q) {
                            if (cm && !cm[sx]) continue;
                            write_grad_idx_pixel(row, sx, grad_lut_idx_q24(t_q, sg->spread), cov8, sg, swap, mm);
                        }
                    }
                    u = u_end + du_step;
                    v = v_end + dv_step;
                    x = seg_end + 1;
                    continue;
                }
            }
            for (int32_t sx = x; sx <= seg_end; ++sx, u += du_step, v += dv_step) {
                if (cm && !cm[sx]) continue;
                float t = eval_radial_t(sg, u, v);
                float tc = apply_grad_spread(t, sg->spread);
                uint32_t idx = (uint32_t)(tc * 255.0f + 0.5f);
                write_grad_idx_pixel(row, sx, idx, cov8, sg, swap, mm);
            }
            x = seg_end + 1;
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
    svg_renderer_ctx_t *ctx = pb->ctx;
    int32_t y_start = (int32_t)floorf(pb->min_y);
    int32_t y_end   = (int32_t)ceilf(pb->max_y);
    if (y_start < (int32_t)rt->clip_y0) y_start = (int32_t)rt->clip_y0;
    if (y_end >= (int32_t)rt->clip_y1) y_end = (int32_t)rt->clip_y1 - 1;
    if (y_start > y_end) return;

    int32_t w = (int32_t)ctx->width;
    int32_t clip_x0 = (int32_t)rt->clip_x0;
    int32_t clip_x1 = (int32_t)rt->clip_x1;
    if (clip_x0 >= clip_x1) return;
    int32_t x_min = (int32_t)floorf(pb->min_x);
    int32_t x_max = (int32_t)ceilf(pb->max_x) + 1;
    if (x_min < 0) x_min = 0;
    if (x_max > w) x_max = w;
    if (x_max <= clip_x0 || x_min >= clip_x1) return;
    int32_t scan_end = (x_max < clip_x1) ? x_max : clip_x1;

    sort_edges_by_y0(ctx->edges, pb->edge_count);

    uint32_t base_a = sg ? 255u : (fill_rgba & 0xFFu);
    uint32_t rgb_only = fill_rgba & 0xFFFFFF00u;
    uint16_t solid565 = encode_pixel(rgba8888_to_rgb565(fill_rgba), rt->swap);
    float *area = ctx->aa_row.area;
    float wf = (float)w;
    size_t clear_bytes = (size_t)(x_max - x_min + 2) * sizeof(float);

    uint16_t *active = ctx->active_edges;
    size_t n_active = 0u;
    size_t next_edge = 0u;

    for (int32_t y = y_start; y <= y_end; ++y) {
        float yf0 = (float)y;
        float yf1 = (float)(y + 1);

        while (next_edge < pb->edge_count && ctx->edges[next_edge].y0 < yf1) {
            if (ctx->edges[next_edge].y1 > yf0) {
                active[n_active++] = (uint16_t)next_edge;
            }
            next_edge++;
        }
        if (n_active == 0u) continue;

        memset(area + x_min, 0, clear_bytes);

        size_t w_idx = 0u;
        for (size_t k = 0u; k < n_active; ++k) {
            uint16_t idx = active[k];
            const svg_render_edge_t *e = &ctx->edges[idx];
            if (e->y1 <= yf0) continue;

            float cy0 = (e->y0 > yf0) ? e->y0 : yf0;
            float cy1 = (e->y1 < yf1) ? e->y1 : yf1;
            float dy = cy1 - cy0;
            if (dy > 0.0f) {
                float dxdy = e->dxdy;
                float xt = e->x0 + (cy0 - e->y0) * dxdy;
                float xb_raw = e->x0 + (cy1 - e->y0) * dxdy;
                float xa = (xt < xb_raw) ? xt : xb_raw;
                float xb = (xt < xb_raw) ? xb_raw : xt;
                float d = dy * (float)e->dir;

                if (xb <= 0.0f) {
                    area[0] += d;
                } else if (xa < wf) {
                    if (xa < 0.0f) {
                        float d_left = d * ((0.0f - xa) / (xb - xa));
                        area[0] += d_left;
                        d -= d_left;
                        xa = 0.0f;
                    }
                    if (xb > wf) {
                        d *= (wf - xa) / (xb - xa);
                        xb = wf;
                    }

                    /* Raph Levien font-rs / mu_ttf 方式: 台形面積を隣接ピクセルへ解析配分 */
                    int32_t ia = (int32_t)xa;
                    int32_t ib = (int32_t)xb;
                    if ((float)ib < xb) ib++;
                    if (ib <= ia + 1) {
                        float xm = 0.5f * (xa + xb) - (float)ia;
                        area[ia]     += d * (1.0f - xm);
                        area[ia + 1] += d * xm;
                    } else {
                        float s = 1.0f / (xb - xa);
                        float xaf = xa - (float)ia;
                        float a0 = 0.5f * s * (1.0f - xaf) * (1.0f - xaf);
                        float xbf = xb - (float)ib + 1.0f;
                        float am = 0.5f * s * xbf * xbf;
                        area[ia] += d * a0;
                        if (ib == ia + 2) {
                            area[ia + 1] += d * (1.0f - a0 - am);
                        } else {
                            float a1 = s * (1.5f - xaf);
                            area[ia + 1] += d * (a1 - a0);
                            float ds = d * s;
                            for (int32_t m = ia + 2; m < ib - 1; ++m) {
                                area[m] += ds;
                            }
                            float a2 = a1 + (float)(ib - ia - 3) * s;
                            area[ib - 1] += d * (1.0f - a2 - am);
                        }
                        area[ib] += d * am;
                    }
                }
            }

            if (e->y1 > yf1) {
                active[w_idx++] = idx;
            }
        }
        n_active = w_idx;

        uint16_t *row = rt->fb + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->stride_px;
        const uint8_t *cm = rt->has_path_clip ? ensure_clip_row(ctx, y, rt) : NULL;
        const uint8_t *mm = rt->mask_buf ? (rt->mask_buf + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->mask_stride) : NULL;
        float acc = 0.0f;
        uint8_t cur_eff_a = 0u;
        int32_t x = x_min;
        while (x < scan_end) {
            if (area[x] == 0.0f) {
                int32_t run_end = x + 1;
                while (run_end < scan_end && area[run_end] == 0.0f) {
                    run_end++;
                }
                int32_t wx0 = (x < clip_x0) ? clip_x0 : x;
                if (wx0 < run_end && cur_eff_a > 0u) {
                    if (sg) {
                        fill_grad_span(row, wx0, run_end - 1, y, cur_eff_a, sg, rt->swap, cm, mm);
                    } else if (mm) {
                        for (int32_t mx = wx0; mx < run_end; ++mx) {
                            if (cm && !cm[mx]) continue;
                            uint8_t ma = (cur_eff_a == 255u) ? mm[mx] : (uint8_t)div255_exact((uint32_t)cur_eff_a * (uint32_t)mm[mx] + 127u);
                            if (ma == 255u) row[mx] = solid565;
                            else if (ma > 0u) row[mx] = blend_pixel(row[mx], rgb_only | (uint32_t)ma, rt->swap);
                        }
                    } else if (!cm) {
                        if (cur_eff_a == 255u) {
                            svg_pie_fill_u16(row + wx0, (size_t)(run_end - wx0), solid565);
                        } else {
                            svg_pie_blend_const_rgb565(
                                row + wx0, (size_t)(run_end - wx0), rgb_only | (uint32_t)cur_eff_a, rt->swap);
                        }
                    } else {
                        int32_t cx = wx0;
                        while (cx < run_end) {
                            while (cx < run_end && !cm[cx]) cx++;
                            int32_t cs = cx;
                            while (cx < run_end && cm[cx]) cx++;
                            if (cx > cs) {
                                if (cur_eff_a == 255u) {
                                    svg_pie_fill_u16(row + cs, (size_t)(cx - cs), solid565);
                                } else {
                                    svg_pie_blend_const_rgb565(
                                        row + cs, (size_t)(cx - cs), rgb_only | (uint32_t)cur_eff_a, rt->swap);
                                }
                            }
                        }
                    }
                }
                x = run_end;
                continue;
            }

            acc += area[x];
            float cov;
            if (fill_rule == IR_FILL_EVENODD) {
                float aw = fabsf(acc);
                float r = aw - 2.0f * floorf(aw * 0.5f);
                cov = (r > 1.0f) ? (2.0f - r) : r;
            } else {
                float aw = fabsf(acc);
                cov = (aw > 1.0f) ? 1.0f : aw;
            }
            uint8_t eff_a = 0u;
            if (cov > (0.5f / 255.0f)) {
                uint32_t cov8 = (uint32_t)(cov * 255.0f + 0.5f);
                if (cov8 > 255u) cov8 = 255u;
                eff_a = (uint8_t)div255_exact(base_a * cov8 + 127u);
            }
            cur_eff_a = eff_a;
            if (x >= clip_x0 && eff_a > 0u && (!cm || cm[x])) {
                if (sg) {
                    fill_grad_span(row, x, x, y, eff_a, sg, rt->swap, NULL, mm);
                } else {
                    uint8_t fa = mm ? (uint8_t)div255_exact((uint32_t)eff_a * (uint32_t)mm[x] + 127u) : eff_a;
                    if (fa == 255u) {
                        row[x] = solid565;
                    } else if (fa > 0u) {
                        row[x] = blend_pixel(row[x], rgb_only | (uint32_t)fa, rt->swap);
                    }
                }
            }
            x++;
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
    svg_renderer_ctx_t *ctx = pb->ctx;
    if ((!sg && (fill_rgba & 0xFFu) == 0u) || pb->edge_count < 2) return;
    if (ctx->antialias && ctx->width <= SVG_RENDER_MAX_WIDTH) {
        rasterize_fill_aa(pb, rt, fill_rgba, fill_rule, sg);
        return;
    }

    int32_t clip_x0 = (int32_t)rt->clip_x0;
    int32_t clip_x1 = (int32_t)rt->clip_x1;
    if (clip_x0 >= clip_x1) return;
    if (pb->max_x < (float)clip_x0 || pb->min_x > (float)clip_x1) return;

    int32_t y_start = (int32_t)floorf(pb->min_y);
    int32_t y_end   = (int32_t)ceilf(pb->max_y);
    if (y_start < (int32_t)rt->clip_y0) y_start = (int32_t)rt->clip_y0;
    if (y_end >= (int32_t)rt->clip_y1) y_end = (int32_t)rt->clip_y1 - 1;
    if (y_start > y_end) return;

    sort_edges_by_y0(ctx->edges, pb->edge_count);

    bool opaque = ((fill_rgba & 0xFFu) == 255u);
    uint16_t solid565 = encode_pixel(rgba8888_to_rgb565(fill_rgba), rt->swap);

    uint16_t *active = ctx->active_edges;
    size_t n_active = 0u;
    size_t next_edge = 0u;

    for (int32_t y = y_start; y <= y_end; ++y) {
        /* ensure_clip_row は ctx->crossings を再利用するため、交点収集前にクリップ行を確定する */
        const uint8_t *cm = rt->has_path_clip ? ensure_clip_row(ctx, y, rt) : NULL;
        float sy = (float)y + 0.5f;

        /* 半開区間 [y0, y1) に該当する新規エッジを AET へ追加 */
        while (next_edge < pb->edge_count && ctx->edges[next_edge].y0 <= sy) {
            if (ctx->edges[next_edge].y1 > sy) {
                active[n_active++] = (uint16_t)next_edge;
            }
            next_edge++;
        }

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
                n_cross++;
            }
        }
        n_active = w_idx;
        if (n_cross < 2) continue;

        /* 挿入ソート (ゼロヒープ、少数交点で高速) */
        for (size_t i = 1; i < n_cross; ++i) {
            svg_render_crossing_t key = ctx->crossings[i];
            size_t j = i;
            while (j > 0 && ctx->crossings[j - 1].x > key.x) {
                ctx->crossings[j] = ctx->crossings[j - 1];
                j--;
            }
            ctx->crossings[j] = key;
        }

        uint16_t *row = rt->fb + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->stride_px;
        int32_t winding = 0;
        for (size_t i = 0; i + 1 < n_cross; ++i) {
            winding += (int32_t)ctx->crossings[i].dir;
            bool inside = (fill_rule == IR_FILL_EVENODD) ? (((i + 1) & 1u) != 0u) : (winding != 0);
            if (!inside) continue;

            int32_t x0 = (int32_t)ceilf(ctx->crossings[i].x - 0.5f);
            int32_t x1 = (int32_t)floorf(ctx->crossings[i + 1].x - 0.5f);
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
                    svg_pie_blend_const_rgb565(row + x0, span_len, fill_rgba, rt->swap);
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
                            svg_pie_blend_const_rgb565(row + cs, sub_len, fill_rgba, rt->swap);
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
static void rasterize_stroke_aa(
    path_builder_t *pb,
    const render_target_t *rt,
    uint32_t stroke_rgba,
    float stroke_width_px
) {
    svg_renderer_ctx_t *ctx = pb->ctx;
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

    int32_t y_start = (int32_t)floorf(min_yf - r_outer);
    int32_t y_end   = (int32_t)ceilf(max_yf + r_outer);
    if (y_start < (int32_t)rt->clip_y0) y_start = (int32_t)rt->clip_y0;
    if (y_end >= (int32_t)rt->clip_y1) y_end = (int32_t)rt->clip_y1 - 1;
    if (y_start > y_end) return;

    uint32_t rgb_only = stroke_rgba & 0xFFFFFF00u;
    uint8_t *cov_row = ctx->aa_row.cov;
    int32_t w = (int32_t)ctx->width;
    memset(cov_row, 0, (size_t)w);

    for (int32_t y = y_start; y <= y_end; ++y) {
        float py = (float)y + 0.5f;
        int32_t dirty_x0 = w;
        int32_t dirty_x1 = -1;

        for (size_t i = 0; i < pb->seg_count; ++i) {
            const svg_render_seg_t *s = &ctx->stroke_segs[i];
            float sy0 = (s->y0 < s->y1) ? s->y0 : s->y1;
            float sy1 = (s->y0 > s->y1) ? s->y0 : s->y1;
            if (py < sy0 - r_outer || py > sy1 + r_outer) continue;

            float dx = s->x1 - s->x0;
            float dy = s->y1 - s->y0;
            float len_sq = dx * dx + dy * dy;
            float inv_len_sq = (len_sq > 1e-6f) ? (1.0f / len_sq) : 0.0f;

            float sx0 = (s->x0 < s->x1) ? s->x0 : s->x1;
            float sx1 = (s->x0 > s->x1) ? s->x0 : s->x1;
            int32_t x0 = (int32_t)floorf(sx0 - r_outer);
            int32_t x1 = (int32_t)ceilf(sx1 + r_outer);
            if (fabsf(dy) > 1e-5f) {
                float x_mid = s->x0 + (py - s->y0) * (dx / dy);
                float hx = r_outer * sqrtf(len_sq) / fabsf(dy);
                int32_t cx0 = (int32_t)floorf(x_mid - hx);
                int32_t cx1 = (int32_t)ceilf(x_mid + hx);
                if (cx0 > x0) x0 = cx0;
                if (cx1 < x1) x1 = cx1;
            }
            if (x0 < (int32_t)rt->clip_x0) x0 = (int32_t)rt->clip_x0;
            if (x1 >= (int32_t)rt->clip_x1) x1 = (int32_t)rt->clip_x1 - 1;
            if (x0 > x1) continue;

            if (x0 < dirty_x0) dirty_x0 = x0;
            if (x1 > dirty_x1) dirty_x1 = x1;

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

        if (dirty_x1 < dirty_x0) continue;
        uint16_t *row = rt->fb + (size_t)(y - (int32_t)rt->band_y) * (size_t)rt->stride_px;
        size_t span_len = (size_t)(dirty_x1 - dirty_x0 + 1);
        if (base_a == 255u) {
            svg_pie_blend_alpha_rgb565(row + dirty_x0, cov_row + dirty_x0, span_len, rgb_only, rt->swap);
        } else {
            uint8_t *alpha_row = ctx->aa_alpha;
            for (int32_t x = dirty_x0; x <= dirty_x1; ++x) {
                uint32_t c = cov_row[x];
                alpha_row[x] = (c == 0u) ? 0u : (uint8_t)div255_exact(base_a * c + 127u);
            }
            svg_pie_blend_alpha_rgb565(row + dirty_x0, alpha_row + dirty_x0, span_len, rgb_only, rt->swap);
        }
        memset(cov_row + dirty_x0, 0, span_len);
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

static void stroke_emit_round_fan(
    path_builder_t *pb,
    const render_target_t *rt,
    uint32_t stroke_rgba,
    float cx, float cy,
    float r,
    float a0, float da
) {
    int steps = (int)ceilf(fabsf(da) / 0.35f);
    if (steps < 2) steps = 2;
    if (steps > 14) steps = 14;
    float px[16], py[16];
    px[0] = cx; py[0] = cy;
    for (int i = 0; i <= steps; ++i) {
        float ang = a0 + da * ((float)i / (float)steps);
        px[i + 1] = cx + cosf(ang) * r;
        py[i + 1] = cy + sinf(ang) * r;
    }
    stroke_emit_convex_poly(pb, rt, stroke_rgba, px, py, (size_t)(steps + 2));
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
        float a0 = atan2f(ny, nx);
        stroke_emit_round_fan(pb, rt, stroke_rgba, x, y, hw, a0, -3.14159265f);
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
            float a0 = atan2f(-d1x, d1y);
            stroke_emit_round_fan(pb, rt, stroke_rgba, x, y, hw, a0, 3.14159265f);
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
        float a1 = atan2f(n1y, n1x);
        float a2 = atan2f(n2y, n2x);
        float da = a2 - a1;
        while (da >  3.14159265f) da -= 6.28318530f;
        while (da < -3.14159265f) da += 6.28318530f;
        stroke_emit_round_fan(pb, rt, stroke_rgba, x, y, hw, a1, da);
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
    svg_renderer_ctx_t *ctx = pb->ctx;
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

static void rasterize_stroke(
    path_builder_t *pb,
    const render_target_t *rt,
    uint32_t stroke_rgba,
    float stroke_width_px,
    uint8_t linecap,
    uint8_t linejoin,
    float miter_limit
) {
    svg_renderer_ctx_t *ctx = pb->ctx;
    if ((stroke_rgba & 0xFFu) == 0u || stroke_width_px <= 0.0f || pb->seg_count == 0) return;
    if (linecap != IR_LINECAP_ROUND || linejoin != IR_LINEJOIN_ROUND || rt->has_path_clip || rt->mask_buf != NULL ||
        pb->stroke_sg != NULL) {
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

        int32_t x0 = (int32_t)floorf(min_x_f);
        int32_t x1 = (int32_t)ceilf(max_x_f);
        int32_t y0 = (int32_t)floorf(min_y_f);
        int32_t y1 = (int32_t)ceilf(max_y_f);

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
                int32_t cx0 = (int32_t)floorf(x_mid - hx);
                int32_t cx1 = (int32_t)ceilf(x_mid + hx);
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
    ctx->band_cache_valid = false;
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
        ctx->band_cache_valid = false;
    }
}

void svg_renderer_set_dither(svg_renderer_ctx_t *ctx, bool enable) {
    if (!ctx) return;
    if (ctx->dither != enable) {
        ctx->dither = enable;
        ctx->has_last_frame = false; /* 次の差分描画は全面を描き直す */
    }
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

typedef struct {
    uint16_t      node_id;
    ir_matrix2d_t xform;
} node_stack_entry_t;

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
    const svg_renderer_ctx_t *ctx,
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
    float    path_y_min, path_y_max;
    bool     has_subpath;
    bool     subpath_closed;
    bool     is_banded;
    uint16_t band_y;
    uint16_t band_end_y;
    float    stroke_pad;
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
                pb_add_segment(gs->pb, gs->cur_x, gs->cur_y, gs->start_x, gs->start_y, false);
            }
            gs->ir_cur_x = gs->ir_start_x = qx;
            gs->ir_cur_y = gs->ir_start_y = qy;
            transform_to_screen(gs->active_xform, gs->vp,
                                q16_add_sat(qx, off_x), q16_add_sat(qy, off_y),
                                &gs->cur_x, &gs->cur_y);
            if (gs->cur_y < gs->path_y_min) gs->path_y_min = gs->cur_y;
            if (gs->cur_y > gs->path_y_max) gs->path_y_max = gs->cur_y;
            gs->start_x = gs->cur_x;
            gs->start_y = gs->cur_y;
            gs->has_subpath = true;
            gs->subpath_closed = false;
            gs->pb->next_seg_subpath_start = true;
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
            if (ny < gs->path_y_min) gs->path_y_min = ny;
            if (ny > gs->path_y_max) gs->path_y_max = ny;
            if (!gs->has_subpath) {
                gs->ir_start_x = gs->ir_cur_x = qx;
                gs->ir_start_y = gs->ir_cur_y = qy;
                gs->start_x = gs->cur_x = nx;
                gs->start_y = gs->cur_y = ny;
                gs->has_subpath = true;
            } else {
                pb_add_segment(gs->pb, gs->cur_x, gs->cur_y, nx, ny, true);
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
                if (y2 < gs->path_y_min) gs->path_y_min = y2;
                if (y2 > gs->path_y_max) gs->path_y_max = y2;
                gs->ir_start_x = gs->ir_cur_x = qx2;
                gs->ir_start_y = gs->ir_cur_y = qy2;
                gs->start_x = gs->cur_x = x2;
                gs->start_y = gs->cur_y = y2;
                gs->has_subpath = true;
            } else {
                float cy_min = gs->cur_y, cy_max = gs->cur_y;
                if (y1 < cy_min) cy_min = y1;
                if (y1 > cy_max) cy_max = y1;
                if (y2 < cy_min) cy_min = y2;
                if (y2 > cy_max) cy_max = y2;
                if (cy_min < gs->path_y_min) gs->path_y_min = cy_min;
                if (cy_max > gs->path_y_max) gs->path_y_max = cy_max;

                bool skip_flatten = false;
                if (gs->is_banded && gs->pb->dash.count == 0u && /* 破線は帯の外の長さも数える */
                    (cy_max <= (float)gs->band_y - gs->stroke_pad ||
                     cy_min >= (float)gs->band_end_y + gs->stroke_pad)) {
                    skip_flatten = true;
                }
                if (!skip_flatten) {
                    float c1x = gs->cur_x + (2.0f / 3.0f) * (x1 - gs->cur_x);
                    float c1y = gs->cur_y + (2.0f / 3.0f) * (y1 - gs->cur_y);
                    float c2x = x2 + (2.0f / 3.0f) * (x1 - x2);
                    float c2y = y2 + (2.0f / 3.0f) * (y1 - y2);
                    pb_flatten_cubic(gs->pb, gs->cur_x, gs->cur_y, c1x, c1y, c2x, c2y, x2, y2, true);
                }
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
                if (y3 < gs->path_y_min) gs->path_y_min = y3;
                if (y3 > gs->path_y_max) gs->path_y_max = y3;
                gs->ir_start_x = gs->ir_cur_x = qx3;
                gs->ir_start_y = gs->ir_cur_y = qy3;
                gs->start_x = gs->cur_x = x3;
                gs->start_y = gs->cur_y = y3;
                gs->has_subpath = true;
            } else {
                float cy_min = gs->cur_y, cy_max = gs->cur_y;
                if (y1 < cy_min) cy_min = y1;
                if (y1 > cy_max) cy_max = y1;
                if (y2 < cy_min) cy_min = y2;
                if (y2 > cy_max) cy_max = y2;
                if (y3 < cy_min) cy_min = y3;
                if (y3 > cy_max) cy_max = y3;
                if (cy_min < gs->path_y_min) gs->path_y_min = cy_min;
                if (cy_max > gs->path_y_max) gs->path_y_max = cy_max;

                bool skip_flatten = false;
                if (gs->is_banded && gs->pb->dash.count == 0u && /* 破線は帯の外の長さも数える */
                    (cy_max <= (float)gs->band_y - gs->stroke_pad ||
                     cy_min >= (float)gs->band_end_y + gs->stroke_pad)) {
                    skip_flatten = true;
                }
                if (!skip_flatten) {
                    pb_flatten_cubic(gs->pb, gs->cur_x, gs->cur_y, x1, y1, x2, y2, x3, y3, true);
                }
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
                    pb_add_segment(gs->pb, gs->cur_x, gs->cur_y, gs->start_x, gs->start_y, true);
                }
                if (gs->pb->seg_count > 0 && gs->pb->dash.count == 0u) {
                    gs->pb->ctx->stroke_segs[gs->pb->seg_count - 1u].flags |= SVG_SEG_FLAG_SUBPATH_CLOSE;
                }
                gs->ir_cur_x = gs->ir_start_x;
                gs->ir_cur_y = gs->ir_start_y;
                gs->cur_x = gs->start_x;
                gs->cur_y = gs->start_y;
                gs->subpath_closed = true;
                gs->pb->next_seg_subpath_start = true;
            }
            *pos_io = pos;
            return true;
        }
        default:
            return false;
    }
}

static bool render_ir_rect_core(
    svg_renderer_ctx_t *ctx,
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
    bool is_mask_pass,
    const viewport_xform_t *init_vp,
    const ir_matrix2d_t *init_xform
) {
    if (!ctx || !nt || !band_fb || !ir_buf || ctx->width == 0 || ctx->height == 0) {
        return false;
    }
    if (ir_len > IR_MAX_BUFFER_BYTES || band_h == 0 || stride_px < ctx->width || band_y >= ctx->height) {
        return false;
    }

    uint16_t band_end_y = (uint16_t)(((uint32_t)band_y + (uint32_t)band_h > (uint32_t)ctx->height)
                                     ? ctx->height : (band_y + band_h));
    uint16_t eff_band_h = (uint16_t)(band_end_y - band_y);

    if (clip_x1 > ctx->width) clip_x1 = ctx->width;
    if (clip_x0 >= clip_x1) return true;

    uint8_t base_mask_depth = ctx->mask_depth;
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
    rt.swap = is_mask_pass ? false : ctx->swap_rgb565_bytes;
    rt.has_path_clip = false;
    rt.mask_buf = NULL;
    rt.mask_stride = ctx->width;
    if (!is_mask_pass) {
        ctx->clip_depth = 0u;
        ctx->clip_edge_used = 0u;
        ctx->mask_depth = 0u;
        base_mask_depth = 0u;
        saved_clip_depth = 0u;
        saved_clip_edges = 0u;
    }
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
    if (!is_mask_pass &&
        detect_fullscreen_opaque_bg(ctx, ir_buf, ir_len,
                                    &vp, &fill_rgba, &fill_rule,
                                    &stroke_rgba, &stroke_width, &pos)) {
        uint16_t enc_bg = encode_pixel(rgba8888_to_rgb565(fill_rgba), rt.swap);
        fill_band_solid(&rt, ctx->width, eff_band_h, enc_bg);
    } else {
        uint16_t enc_clear = encode_pixel(clear_color, rt.swap);
        fill_band_solid(&rt, ctx->width, eff_band_h, enc_clear);
        pos = 0;
    }

    node_stack_entry_t node_stack[IR_MAX_PATH_DEPTH];
    size_t nsp = 0;
    node_stack[0].node_id = 0;
    node_stack[0].xform = init_xform ? *init_xform : matrix_identity();

    path_builder_t pb;
    pb_reset(&pb, ctx);

    /* Issue #12: バンド描画時のパス Y 範囲キャッシュ制御 */
    bool is_x_clipped = (clip_x0 > 0 || clip_x1 < ctx->width);
    bool is_banded = (!is_mask_pass && !is_x_clipped && eff_band_h < ctx->height);
    bool build_cache = (is_banded && band_y == 0);
    bool use_cache = (is_banded && band_y > 0 &&
                      ctx->band_cache_valid &&
                      ctx->band_cache_ir == ir_buf &&
                      ctx->band_cache_len == ir_len &&
                      ctx->band_cache_nt == nt &&
                      ctx->band_cache_gen == ctx->scene_gen);
    size_t cache_idx = 0u;
    if (build_cache) {
        ctx->band_cache_valid = false;
        ctx->band_cache_count = 0u;
    }

    path_morph_t morph;
    memset(&morph, 0, sizeof(morph));

    size_t geom_start_off = 0u;
    bool   geom_active = false;
    bool   geom_clean = true;

    render_geom_state_t gs;
    memset(&gs, 0, sizeof(gs));
    gs.pb = &pb;
    gs.vp = &vp;
    gs.path_y_min = 1e9f;
    gs.path_y_max = -1e9f;
    gs.is_banded = is_banded;
    gs.band_y = band_y;
    gs.band_end_y = band_end_y;

    while (pos < ir_len) {
        if (use_cache) {
            while (cache_idx < ctx->band_cache_count &&
                   ctx->band_paths[cache_idx].start_off < (uint32_t)pos) {
                cache_idx++;
            }
            if (cache_idx < ctx->band_cache_count &&
                ctx->band_paths[cache_idx].start_off == (uint32_t)pos) {
                const svg_band_path_entry_t *ent = &ctx->band_paths[cache_idx];
                if ((int32_t)ent->y_max < (int32_t)band_y ||
                    (int32_t)ent->y_min >= (int32_t)band_end_y) {
                    pos = (size_t)ent->end_off;
                    cache_idx++;
                    continue;
                }
                cache_idx++;
            }
        }

        size_t op_off = pos;
        uint8_t op = ir_buf[pos++];
        const ir_matrix2d_t *active_xform = &node_stack[nsp].xform;
        uint16_t active_node = node_stack[nsp].node_id;

        switch (op) {
            case IR_OP_SET_VIEWBOX: {
                if (geom_active) geom_clean = false;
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
                if (geom_active) geom_clean = false;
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
                node_stack[nsp + 1].xform = matrix_mul_q16(&node_stack[nsp].xform, &local_m);
                nsp++;
                break;
            }
            case IR_OP_END_NODE: {
                if (geom_active) geom_clean = false;
                if (nsp > 0) nsp--;
                break;
            }
            case IR_OP_PUSH_CLIP: {
                if (pos + 1u > ir_len) return false;
                uint8_t clip_rule = ir_buf[pos++];
                if (gs.has_subpath && !gs.subpath_closed) {
                    pb_add_segment(&pb, gs.cur_x, gs.cur_y, gs.start_x, gs.start_y, false);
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
                    int32_t rx0 = (int32_t)ceilf(pb.min_x - 0.5f);
                    int32_t rx1 = (int32_t)floorf(pb.max_x - 0.5f) + 1;
                    int32_t ry0 = (int32_t)ceilf(pb.min_y - 0.5f);
                    int32_t ry1 = (int32_t)floorf(pb.max_y - 0.5f) + 1;
                    if (!is_aa_rect) {
                        rx0 = (int32_t)floorf(pb.min_x);
                        rx1 = (int32_t)ceilf(pb.max_x);
                        ry0 = (int32_t)floorf(pb.min_y);
                        ry1 = (int32_t)ceilf(pb.max_y);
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
                geom_active = false;
                geom_clean = true;
                gs.path_y_min = 1e9f;
                gs.path_y_max = -1e9f;
                break;
            }
            case IR_OP_POP_CLIP: {
                if (geom_active) geom_clean = false;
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
                if (geom_active) geom_clean = false;
                if (pos + 2u > ir_len) {
                    ctx->mask_depth = base_mask_depth;
                    return false;
                }
                uint16_t mask_len = 0u;
                memcpy(&mask_len, ir_buf + pos, 2u);
                pos += 2u;
                if (pos + (size_t)mask_len > ir_len) {
                    ctx->mask_depth = base_mask_depth;
                    return false;
                }
                if (!is_mask_pass && eff_band_h > SVG_RENDER_MASK_STRIP_H) {
                    ctx->mask_depth = 0u;
                    for (uint16_t sy = band_y; sy < band_end_y; sy = (uint16_t)(sy + SVG_RENDER_MASK_STRIP_H)) {
                        uint16_t sh = (uint16_t)((sy + SVG_RENDER_MASK_STRIP_H <= band_end_y)
                                                 ? (uint16_t)SVG_RENDER_MASK_STRIP_H : (uint16_t)(band_end_y - sy));
                        uint16_t *sub_fb = band_fb + (size_t)(sy - band_y) * (size_t)stride_px;
                        if (!render_ir_rect_core(ctx, nt, ir_buf, ir_len, sub_fb,
                                                 clip_x0, clip_x1, sy, sh, stride_px, clear_color,
                                                 false, NULL, NULL)) {
                            return false;
                        }
                    }
                    return true;
                }
                if (ctx->mask_depth >= SVG_RENDER_MAX_MASK_DEPTH || ctx->width > SVG_RENDER_MAX_WIDTH) {
                    ctx->mask_depth = base_mask_depth;
                    return false;
                }
                const uint8_t *mask_ir = ir_buf + pos;
                pos += (size_t)mask_len;

                uint8_t dst_lvl = ctx->mask_depth;
                ctx->mask_depth = (uint8_t)(dst_lvl + 1u);
                if (!render_ir_rect_core(ctx, nt, mask_ir, (size_t)mask_len,
                                         ctx->mask_scratch_fb,
                                         rt.clip_x0, rt.clip_x1,
                                         band_y, eff_band_h, ctx->width, 0x0000u,
                                         true, &vp, active_xform)) {
                    ctx->mask_depth = base_mask_depth;
                    return false;
                }
                ctx->mask_depth = (uint8_t)(dst_lvl + 1u);

                uint8_t *dst_m = ctx->mask_stack[dst_lvl];
                const uint8_t *prev_m = (dst_lvl > base_mask_depth) ? ctx->mask_stack[dst_lvl - 1u] : NULL;
                for (uint16_t ry = 0; ry < eff_band_h; ++ry) {
                    size_t row_off = (size_t)ry * (size_t)ctx->width;
                    for (uint16_t rx = rt.clip_x0; rx < rt.clip_x1; ++rx) {
                        uint16_t p = ctx->mask_scratch_fb[row_off + rx];
                        uint32_t r = (p >> 11) & 0x1Fu; r = (r << 3) | (r >> 2);
                        uint32_t g = (p >> 5)  & 0x3Fu; g = (g << 2) | (g >> 4);
                        uint32_t b =  p        & 0x1Fu; b = (b << 3) | (b >> 2);
                        uint32_t lum = (54u * r + 183u * g + 19u * b + 128u) >> 8;
                        if (lum > 255u) lum = 255u;
                        if (prev_m) {
                            lum = div255_exact(lum * (uint32_t)prev_m[row_off + rx] + 127u);
                        }
                        dst_m[row_off + rx] = (uint8_t)lum;
                    }
                }
                rt.mask_buf = dst_m;
                break;
            }
            case IR_OP_POP_MASK: {
                if (geom_active) geom_clean = false;
                if (ctx->mask_depth > base_mask_depth) {
                    ctx->mask_depth--;
                    rt.mask_buf = (ctx->mask_depth > base_mask_depth)
                                  ? ctx->mask_stack[ctx->mask_depth - 1u] : NULL;
                }
                break;
            }
            case IR_OP_SET_FILL: {
                if (geom_active) geom_clean = false;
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
                if (geom_active) geom_clean = false;
                bool is_rad = (op == IR_OP_SET_FILL_RADIAL_GRAD || op == IR_OP_SET_STROKE_RADIAL_GRAD);
                size_t hdr_bytes = is_rad ? 34u : 18u;
                if (pos + hdr_bytes > ir_len) return false;
                uint8_t flags = ir_buf[pos++];
                if (!for_stroke) fill_rule = flags & 1u;
                pg->spread = (flags >> 1) & 3u;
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
                    pg->stop_rgba[si] = srgba;
                }
                pg->active = true;
                if (!for_stroke) fill_rgba = 0xFFFFFFFFu;
                break;
            }
            case IR_OP_SET_STROKE: {
                if (geom_active) geom_clean = false;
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
                if (geom_active) geom_clean = false;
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
                if (!geom_active) {
                    geom_start_off = op_off;
                    geom_active = true;
                    geom_clean = true;
                }
                gs.active_xform = active_xform;
                if (is_banded) {
                    uint32_t eff_st = stroke_rgba;
                    float    eff_sw_cur = stroke_width;
                    if (active_node > 0 && active_node < IR_MAX_NODES && nt->style_override[active_node]) {
                        const ir_node_style_payload_t *ov = &nt->styles[active_node];
                        if (ov->mask & IR_STYLE_MASK_STROKE)       eff_st = ov->stroke_rgba;
                        if (ov->mask & IR_STYLE_MASK_STROKE_WIDTH) eff_sw_cur = Q16_16_TO_FLOAT(ov->stroke_width);
                    }
                    gs.stroke_pad = ((eff_st & 0xFFu) != 0u && eff_sw_cur > 0.0f)
                                    ? (eff_sw_cur * matrix_avg_scale(active_xform) * vp.scale * 0.5f + 1.5f) : 0.0f;
                } else {
                    gs.stroke_pad = 0.0f;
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
                /* 修飾もパスの一部として帯キャッシュの範囲に含める（読み飛ばしたとき次のパスへ漏れない） */
                if (!geom_active) {
                    geom_start_off = op_off;
                    geom_active = true;
                    geom_clean = true;
                }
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
                if (!geom_active) {
                    geom_start_off = op_off;
                    geom_active = true;
                    geom_clean = true;
                }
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
                if (is_banded) {
                    uint32_t eff_st = stroke_rgba;
                    float    eff_sw_cur = stroke_width;
                    if (active_node > 0 && active_node < IR_MAX_NODES && nt->style_override[active_node]) {
                        const ir_node_style_payload_t *ov = &nt->styles[active_node];
                        if (ov->mask & IR_STYLE_MASK_STROKE)       eff_st = ov->stroke_rgba;
                        if (ov->mask & IR_STYLE_MASK_STROKE_WIDTH) eff_sw_cur = Q16_16_TO_FLOAT(ov->stroke_width);
                    }
                    gs.stroke_pad = ((eff_st & 0xFFu) != 0u && eff_sw_cur > 0.0f)
                                    ? (eff_sw_cur * matrix_avg_scale(active_xform) * vp.scale * 0.5f + 1.5f) : 0.0f;
                } else {
                    gs.stroke_pad = 0.0f;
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
                    pb_add_segment(&pb, gs.cur_x, gs.cur_y, gs.start_x, gs.start_y, false);
                }

                uint32_t eff_fill = fill_rgba;
                uint32_t eff_stroke = stroke_rgba;
                float    eff_sw = stroke_width;
                bool     use_grad = fill_grad.active;
                bool     use_stroke_grad = stroke_grad.active;

                uint32_t eff_op = 255u;
                bool     eff_vis = true;
                for (size_t sk = 1u; sk <= nsp; ++sk) {
                    uint16_t snid = node_stack[sk].node_id;
                    if (snid == 0u || snid >= IR_MAX_NODES || !nt->style_override[snid]) continue;
                    const ir_node_style_payload_t *ov = &nt->styles[snid];
                    if (ov->mask & IR_STYLE_MASK_VISIBILITY) {
                        if (!ov->visible) eff_vis = false;
                    }
                    if (ov->mask & IR_STYLE_MASK_OPACITY) {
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
                if (use_grad) {
                    build_screen_grad(ctx, &fill_grad, active_xform, &vp, (uint8_t)eff_op, rt.swap, &sg);
                    rasterize_fill(&pb, &rt, eff_fill, fill_rule, &sg);
                } else {
                    rasterize_fill(&pb, &rt, eff_fill, fill_rule, NULL);
                }
                float eff_xform_scale = matrix_avg_scale(active_xform);
                if ((eff_stroke & 0xFFu) != 0u && eff_sw > 0.0f) {
                    if (use_stroke_grad) {
                        build_screen_grad(ctx, &stroke_grad, active_xform, &vp, (uint8_t)eff_op, rt.swap, &sg);
                        pb.stroke_sg = &sg;
                        eff_stroke |= 0xFFu; /* 濃さはグラデーションの側にある */
                    }
                    rasterize_stroke(&pb, &rt, eff_stroke, eff_sw * eff_xform_scale * vp.scale, stroke_cap, stroke_join, stroke_miter_limit);
                }

                if (build_cache && geom_active && geom_clean &&
                    ctx->band_cache_count < SVG_RENDER_MAX_BAND_PATHS) {
                    bool has_fill = ((eff_fill & 0xFFu) != 0u);
                    bool has_stroke = ((eff_stroke & 0xFFu) != 0u && eff_sw > 0.0f);
                    svg_band_path_entry_t *ent = &ctx->band_paths[ctx->band_cache_count++];
                    ent->start_off = (uint32_t)geom_start_off;
                    ent->end_off   = (uint32_t)pos;
                    if ((!has_fill && !has_stroke) || gs.path_y_min > gs.path_y_max) {
                        ent->y_min = 32767;
                        ent->y_max = -32768;
                    } else {
                        float m_mul = (stroke_join == IR_LINEJOIN_MITER) ? stroke_miter_limit : 1.5f;
                        float pad = has_stroke ? (eff_sw * eff_xform_scale * vp.scale * 0.5f * m_mul + 1.5f) : 0.0f;
                        ent->y_min = clamp_y_i16(floorf(gs.path_y_min - pad));
                        ent->y_max = clamp_y_i16(ceilf(gs.path_y_max + pad));
                    }
                }

                pb_reset(&pb, ctx);
                morph.n = 0u;
                gs.ir_cur_x = gs.ir_cur_y = 0;
                gs.ir_start_x = gs.ir_start_y = 0;
                gs.has_subpath = false;
                gs.subpath_closed = false;
                geom_active = false;
                geom_clean = true;
                gs.path_y_min = 1e9f;
                gs.path_y_max = -1e9f;
                break;
            }
            default:
                return false;
        }
    }

    if (build_cache) {
        ctx->band_cache_ir = ir_buf;
        ctx->band_cache_len = ir_len;
        ctx->band_cache_nt = nt;
        ctx->band_cache_gen = ctx->scene_gen;
        ctx->band_cache_valid = true;
    }
    ctx->mask_depth = base_mask_depth;
    if (is_mask_pass) {
        ctx->clip_depth = saved_clip_depth;
        ctx->clip_edge_used = saved_clip_edges;
        ctx->clip_row_y = -1;
    }

    return true;
}

static bool render_ir_rect_with(
    svg_renderer_ctx_t *ctx,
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
    return render_ir_rect_core(ctx, nt, ir_buf, ir_len, band_fb,
                               clip_x0, clip_x1, band_y, band_h, stride_px, clear_color,
                               false, NULL, NULL);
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
    return render_ir_rect_with(ctx, nt, ir_buf, ir_len, band_fb,
                               0, ctx ? ctx->width : 0, band_y, band_h, stride_px, clear_color);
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
static uint8_t collect_ir_node_ids(const uint8_t *ir, size_t len, uint16_t *out_nids, uint8_t max_nids) {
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
            case IR_OP_PUSH_CLIP: pos += 1u; break;
            case IR_OP_PUSH_MASK: {
                if (pos + 2u > len) return cnt;
                uint16_t mlen = 0u;
                memcpy(&mlen, ir + pos, 2u);
                pos += 2u;
                if (pos + (size_t)mlen > len) return cnt;
                cnt = (uint8_t)(cnt + collect_ir_node_ids(ir + pos, (size_t)mlen,
                                                          out_nids + cnt, (uint8_t)(max_nids - cnt)));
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

static bool compute_node_bboxes(
    const svg_renderer_ctx_t *ctx,
    const svg_render_node_table_t *nt,
    const uint8_t *ir_buf,
    size_t ir_len,
    svg_node_bbox_t *out_bboxes
) {
    memset(out_bboxes, 0, sizeof(svg_node_bbox_t) * IR_MAX_NODES);
    viewport_xform_t vp = { 1.0f, 0.0f, 0.0f };
    node_stack_entry_t node_stack[IR_MAX_PATH_DEPTH];
    size_t nsp = 0;
    node_stack[0].node_id = 0;
    node_stack[0].xform = matrix_identity();

    uint32_t fill_rgba = 0xFFFFFFFFu;
    uint32_t stroke_rgba = 0u;
    bool     bb_fill_explicit = false;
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
        size_t op_off = pos;
        uint8_t op = ir_buf[pos++];
        const ir_matrix2d_t *active_xform = &node_stack[nsp].xform;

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
                ir_matrix2d_t local_m = (node_id < IR_MAX_NODES && nt->xform_override[node_id])
                                        ? nt->xforms[node_id] : base_xform;
                node_stack[nsp + 1].node_id = node_id;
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
                if (mask_scope_sp < SVG_RENDER_MAX_MASK_DEPTH) {
                    mask_scope_cnt[mask_scope_sp] = collect_ir_node_ids(
                        ir_buf + pos, (size_t)mlen, mask_scope_nids[mask_scope_sp], 8u);
                    mask_scope_sp++;
                }
                pos += (size_t)mlen;
                break;
            }
            case IR_OP_POP_MASK:
                if (mask_scope_sp > 0u) mask_scope_sp--;
                break;
            case IR_OP_SET_FILL: {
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
                if (op == IR_OP_SET_FILL_GRAD || op == IR_OP_SET_FILL_RADIAL_GRAD) fill_rgba = 0xFFFFFFFFu;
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
                if ((nsp > 0 || clip_scope_sp > 0u || mask_scope_sp > 0u) &&
                    bs.pmin_x <= bs.pmax_x && bs.pmin_y <= bs.pmax_y) {
                    uint32_t eff_fill = fill_rgba;
                    uint32_t eff_stroke = stroke_rgba;
                    float    eff_sw = stroke_width;
                    uint32_t eff_op = 255u;
                    bool     eff_vis = true;
                    for (size_t sk = 1u; sk <= nsp; ++sk) {
                        uint16_t snid = node_stack[sk].node_id;
                        if (snid == 0u || snid >= IR_MAX_NODES || !nt->style_override[snid]) continue;
                        const ir_node_style_payload_t *ov = &nt->styles[snid];
                        if (ov->mask & IR_STYLE_MASK_VISIBILITY) { if (!ov->visible) eff_vis = false; }
                        if (ov->mask & IR_STYLE_MASK_OPACITY)    { eff_op = div255_exact(eff_op * (uint32_t)ov->opacity_u8 + 127u); }
                        if ((ov->mask & IR_STYLE_MASK_FILL) && (!(ov->mask & IR_STYLE_MASK_FILL_INHERIT) || !bb_fill_explicit)) {
                            eff_fill = ov->fill_rgba;
                        }
                        if ((ov->mask & IR_STYLE_MASK_STROKE) && (!(ov->mask & IR_STYLE_MASK_STROKE_INHERIT) || !bb_stroke_explicit)) {
                            eff_stroke = ov->stroke_rgba;
                        }
                        if ((ov->mask & IR_STYLE_MASK_STROKE_WIDTH) && (!(ov->mask & IR_STYLE_MASK_STROKE_INHERIT) || !bb_stroke_explicit)) {
                            eff_sw = Q16_16_TO_FLOAT(ov->stroke_width);
                        }
                    }
                    if (!eff_vis || eff_op == 0u) { eff_fill = 0u; eff_stroke = 0u; }
                    bool has_fill = ((eff_fill & 0xFFu) != 0u);
                    bool has_stroke = ((eff_stroke & 0xFFu) != 0u && eff_sw > 0.0f);
                    if (has_fill || has_stroke) {
                        float m_mul = (stroke_join == IR_LINEJOIN_MITER) ? stroke_miter_limit : 1.5f;
                        float pad = has_stroke ? (eff_sw * matrix_avg_scale(active_xform) * vp.scale * 0.5f * m_mul + 2.0f) : 2.0f;
                        int32_t bx0 = (int32_t)floorf(bs.pmin_x - pad);
                        int32_t by0 = (int32_t)floorf(bs.pmin_y - pad);
                        int32_t bx1 = (int32_t)ceilf(bs.pmax_x + pad) + 1;
                        int32_t by1 = (int32_t)ceilf(bs.pmax_y + pad) + 1;
                        /* スタック上の全祖先ノードへ包含登録（親グループ移動時に子も確実に含む） */
                        for (size_t si = 1; si <= nsp; ++si) {
                            uint16_t nid = node_stack[si].node_id;
                            if (nid > 0 && nid < IR_MAX_NODES) {
                                bbox_expand(&out_bboxes[nid], bx0, by0, bx1, by1);
                            }
                        }
                        for (uint8_t ci = 0u; ci < clip_scope_sp; ++ci) {
                            for (uint8_t cj = 0u; cj < clip_scope_cnt[ci]; ++cj) {
                                uint16_t nid = clip_scope_nids[ci][cj];
                                if (nid > 0 && nid < IR_MAX_NODES) {
                                    bbox_expand(&out_bboxes[nid], bx0, by0, bx1, by1);
                                }
                            }
                        }
                        for (uint8_t mi = 0u; mi < mask_scope_sp; ++mi) {
                            for (uint8_t mj = 0u; mj < mask_scope_cnt[mi]; ++mj) {
                                uint16_t nid = mask_scope_nids[mi][mj];
                                if (nid > 0 && nid < IR_MAX_NODES) {
                                    bbox_expand(&out_bboxes[nid], bx0, by0, bx1, by1);
                                }
                            }
                        }
                    }
                }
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
    return true;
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

bool svg_renderer_render_changes(
    svg_renderer_ctx_t *ctx,
    uint16_t clear_color,
    svg_rect_t *changed
) {
    if (!ctx || !ctx->framebuffer || ctx->width == 0 || ctx->height == 0) return false;
    if (changed) {
        changed->x = 0; changed->y = 0; changed->w = 0; changed->h = 0;
    }

    bool dirty_snap[IR_MAX_NODES];
    ctx_lock(ctx);
    if (ctx->commit_requested) {
        ctx->active_slot = (uint8_t)(1u - ctx->active_slot);
        ctx->pending_swap = false;
        ctx->commit_requested = false;
    }
    uint8_t slot = ctx->active_slot;
    const uint8_t *buf = ctx->ir_slots[slot];
    size_t len = ctx->ir_slot_len[slot];
    uint32_t scene_id = ctx->slot_scene_id[slot];
    memcpy(dirty_snap, ctx->node_dirty[slot], sizeof(dirty_snap));
    memset(ctx->node_dirty[slot], 0, sizeof(ctx->node_dirty[slot]));
    ctx_unlock(ctx);

    if (!buf || len == 0) return false;
    const svg_render_node_table_t *nt = &ctx->node_tables[slot];

    bool need_full = !ctx->has_last_frame ||
                     ctx->last_frame_slot != slot ||
                     ctx->last_frame_scene_id != scene_id ||
                     ctx->last_clear_color != clear_color ||
                     ctx->last_antialias != ctx->antialias ||
                     ctx->last_byte_swap != ctx->swap_rgb565_bytes;

    if (need_full) {
        if (!compute_node_bboxes(ctx, nt, buf, len, ctx->last_node_bbox)) return false;
        if (!render_ir_rect_with(ctx, nt, buf, len, ctx->framebuffer,
                                 0, ctx->width, 0, ctx->height, ctx->width, clear_color)) {
            return false;
        }
        ctx->has_last_frame = true;
        ctx->last_frame_slot = slot;
        ctx->last_frame_scene_id = scene_id;
        ctx->last_clear_color = clear_color;
        ctx->last_antialias = ctx->antialias;
        ctx->last_byte_swap = ctx->swap_rgb565_bytes;
        if (changed) {
            changed->x = 0;
            changed->y = 0;
            changed->w = ctx->width;
            changed->h = ctx->height;
        }
        return true;
    }

    bool any_dirty = false;
    for (size_t n = 1; n < IR_MAX_NODES; ++n) {
        if (dirty_snap[n]) { any_dirty = true; break; }
    }
    if (!any_dirty) {
        return true;
    }

    if (!compute_node_bboxes(ctx, nt, buf, len, ctx->cur_node_bbox)) return false;

    svg_node_bbox_t dirty_box = { 0, 0, 0, 0, false };
    for (size_t n = 1; n < IR_MAX_NODES; ++n) {
        if (!dirty_snap[n]) continue;
        if (ctx->last_node_bbox[n].valid) {
            bbox_expand(&dirty_box,
                        ctx->last_node_bbox[n].x0, ctx->last_node_bbox[n].y0,
                        ctx->last_node_bbox[n].x1, ctx->last_node_bbox[n].y1);
        }
        if (ctx->cur_node_bbox[n].valid) {
            bbox_expand(&dirty_box,
                        ctx->cur_node_bbox[n].x0, ctx->cur_node_bbox[n].y0,
                        ctx->cur_node_bbox[n].x1, ctx->cur_node_bbox[n].y1);
        }
    }
    memcpy(ctx->last_node_bbox, ctx->cur_node_bbox, sizeof(ctx->last_node_bbox));

    if (!dirty_box.valid) return true;

    int32_t rx0 = dirty_box.x0;
    int32_t ry0 = dirty_box.y0;
    int32_t rx1 = dirty_box.x1;
    int32_t ry1 = dirty_box.y1;
    if (rx0 < 0) rx0 = 0;
    if (ry0 < 0) ry0 = 0;
    if (rx1 > (int32_t)ctx->width)  rx1 = (int32_t)ctx->width;
    if (ry1 > (int32_t)ctx->height) ry1 = (int32_t)ctx->height;
    if (rx0 >= rx1 || ry0 >= ry1) return true;

    uint16_t *band_fb = ctx->framebuffer + (size_t)ry0 * (size_t)ctx->width;
    if (!render_ir_rect_with(ctx, nt, buf, len, band_fb,
                             (uint16_t)rx0, (uint16_t)rx1,
                             (uint16_t)ry0, (uint16_t)(ry1 - ry0),
                             ctx->width, clear_color)) {
        return false;
    }

    if (changed) {
        changed->x = (uint16_t)rx0;
        changed->y = (uint16_t)ry0;
        changed->w = (uint16_t)(rx1 - rx0);
        changed->h = (uint16_t)(ry1 - ry0);
    }
    return true;
}
