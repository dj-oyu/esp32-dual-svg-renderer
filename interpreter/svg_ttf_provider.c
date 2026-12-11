#include "svg_ttf_provider.h"
#include <string.h>

static inline uint16_t ttf_rd16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static inline uint32_t ttf_rd32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) |
           ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  |
           (uint32_t)p[3];
}

static uint32_t ttf_find_table(const uint8_t *d, size_t size, const char *tag, uint32_t *out_len) {
    if (size < 12u) return 0u;
    uint16_t n = ttf_rd16(d + 4u);
    if (12u + (size_t)n * 16u > size) return 0u;
    for (uint16_t i = 0; i < n; ++i) {
        const uint8_t *r = d + 12u + (size_t)i * 16u;
        if (memcmp(r, tag, 4u) == 0) {
            uint32_t off = ttf_rd32(r + 8u);
            uint32_t len = ttf_rd32(r + 12u);
            if ((size_t)off > size || (size_t)len > size - (size_t)off) {
                return 0u;
            }
            if (out_len) *out_len = len;
            return off;
        }
    }
    return 0u;
}

bool svg_ttf_open(svg_ttf_font_t *font, const uint8_t *data, size_t size) {
    if (!font || !data || size < 12u) return false;
    memset(font, 0, sizeof(*font));

    uint32_t sfnt = ttf_rd32(data);
    if (sfnt != 0x00010000u && sfnt != 0x74727565u) { /* 1.0 or 'true' */
        return false;
    }

    uint32_t head_len = 0, hhea_len = 0, maxp_len = 0, cmap_len = 0;
    uint32_t head = ttf_find_table(data, size, "head", &head_len);
    uint32_t hhea = ttf_find_table(data, size, "hhea", &hhea_len);
    uint32_t maxp = ttf_find_table(data, size, "maxp", &maxp_len);
    uint32_t cmap = ttf_find_table(data, size, "cmap", &cmap_len);
    uint32_t loca = ttf_find_table(data, size, "loca", NULL);
    uint32_t glyf = ttf_find_table(data, size, "glyf", NULL);
    uint32_t hmtx = ttf_find_table(data, size, "hmtx", NULL);

    if (!head || head_len < 54u ||
        !hhea || hhea_len < 36u ||
        !maxp || maxp_len < 6u  ||
        !cmap || cmap_len < 4u  ||
        !loca || !glyf || !hmtx) {
        return false;
    }

    font->data = data;
    font->size = size;
    font->loca = loca;
    font->glyf = glyf;
    font->hmtx = hmtx;
    font->upem = ttf_rd16(data + head + 18u);
    font->loca_long = (ttf_rd16(data + head + 50u) != 0u);
    font->ascender = (int16_t)ttf_rd16(data + hhea + 4u);
    font->descender = (int16_t)ttf_rd16(data + hhea + 6u);
    font->line_gap = (int16_t)ttf_rd16(data + hhea + 8u);
    font->num_hmetrics = ttf_rd16(data + hhea + 34u);
    font->num_glyphs = ttf_rd16(data + maxp + 4u);

    uint16_t n_sub = ttf_rd16(data + cmap + 2u);
    if (4u + (size_t)n_sub * 8u > (size_t)cmap_len) return false;
    for (uint16_t i = 0; i < n_sub; ++i) {
        const uint8_t *r = data + cmap + 4u + (size_t)i * 8u;
        uint16_t plat = ttf_rd16(r);
        uint16_t enc  = ttf_rd16(r + 2u);
        uint32_t rel  = ttf_rd32(r + 4u);
        if (rel > cmap_len || cmap_len - rel < 16u) continue;
        uint32_t sub = cmap + rel;
        if (((plat == 3u && enc == 1u) || plat == 0u) && ttf_rd16(data + sub) == 4u) {
            font->cmap4 = sub;
            break;
        }
    }

    return (font->cmap4 != 0u && font->upem != 0u && font->num_hmetrics != 0u && font->num_glyphs != 0u);
}

static uint16_t ttf_glyph_index(const svg_ttf_font_t *f, uint32_t cp) {
    if (cp > 0xFFFFu) return 0u;
    const uint8_t *t = f->data + f->cmap4;
    if ((size_t)f->cmap4 + 14u > f->size) return 0u;
    uint16_t segs = (uint16_t)(ttf_rd16(t + 6u) / 2u);
    if (segs == 0u) return 0u;

    size_t table_need = 16u + (size_t)segs * 8u;
    if ((size_t)f->cmap4 + table_need > f->size) return 0u;

    const uint8_t *ends   = t + 14u;
    const uint8_t *starts = ends + (size_t)segs * 2u + 2u;
    const uint8_t *deltas = starts + (size_t)segs * 2u;
    const uint8_t *ranges = deltas + (size_t)segs * 2u;

    int lo = 0, hi = (int)segs;
    while (lo < hi) {
        int mid = (lo + hi) / 2;
        if (ttf_rd16(ends + (size_t)mid * 2u) < cp) lo = mid + 1;
        else hi = mid;
    }
    if (lo >= (int)segs) return 0u;
    uint16_t start = ttf_rd16(starts + (size_t)lo * 2u);
    if (cp < start) return 0u;

    uint16_t delta = ttf_rd16(deltas + (size_t)lo * 2u);
    uint16_t ro    = ttf_rd16(ranges + (size_t)lo * 2u);
    if (ro == 0u) {
        return (uint16_t)(cp + delta);
    }
    const uint8_t *p = ranges + (size_t)lo * 2u + (size_t)ro + (size_t)(cp - start) * 2u;
    if (p + 2u > f->data + f->size) return 0u;
    uint16_t g = ttf_rd16(p);
    return g ? (uint16_t)(g + delta) : 0u;
}

static bool ttf_emit_contour(
    const svg_ttf_font_t *f,
    int a,
    int b,
    const svg_glyph_sink_t *sink,
    void *sink_ctx
) {
    int n = b - a + 1;
    if (n < 2) return true;

    int first = -1;
    for (int i = a; i <= b; ++i) {
        if (f->flags[i] & 1u) {
            first = i;
            break;
        }
    }

    float sx, sy;
    int from;
    if (first >= 0) {
        sx = f->pts_x[first];
        sy = f->pts_y[first];
        from = first - a + 1;
    } else {
        sx = 0.5f * (f->pts_x[b] + f->pts_x[a]);
        sy = 0.5f * (f->pts_y[b] + f->pts_y[a]);
        from = 0;
    }

    if (!sink->move_to(sink_ctx, sx, sy)) return false;

    float kx = 0.0f, ky = 0.0f;
    bool ctrl = false;
    for (int k = 0; k < n; ++k) {
        int i = a + (from + k) % n;
        float x = f->pts_x[i];
        float y = f->pts_y[i];
        if (f->flags[i] & 1u) {
            if (ctrl) {
                if (!sink->quad_to(sink_ctx, kx, ky, x, y)) return false;
            } else {
                if (!sink->line_to(sink_ctx, x, y)) return false;
            }
            ctrl = false;
        } else {
            if (ctrl) {
                float mx = 0.5f * (kx + x);
                float my = 0.5f * (ky + y);
                if (!sink->quad_to(sink_ctx, kx, ky, mx, my)) return false;
            }
            kx = x;
            ky = y;
            ctrl = true;
        }
    }

    if (ctrl) {
        if (!sink->quad_to(sink_ctx, kx, ky, sx, sy)) return false;
    }
    return sink->close_path(sink_ctx);
}

bool svg_ttf_glyph_provider(
    uint32_t codepoint,
    float font_size,
    const svg_glyph_sink_t *sink,
    void *sink_ctx,
    float *out_advance,
    void *user_arg
) {
    svg_ttf_font_t *f = (svg_ttf_font_t *)user_arg;
    if (!f || !f->data || f->upem == 0u || font_size <= 0.0f) return false;

    uint16_t gi = ttf_glyph_index(f, codepoint);
    if (gi >= f->num_glyphs) gi = 0u;

    float scale = font_size / (float)f->upem;
    uint16_t hm = (gi < f->num_hmetrics) ? gi : (uint16_t)(f->num_hmetrics - 1u);
    size_t hm_off = (size_t)f->hmtx + (size_t)hm * 4u;
    if (hm_off + 2u > f->size) return false;
    float adv = (float)ttf_rd16(f->data + hm_off) * scale;
    if (out_advance) *out_advance = adv;

    /* sink == NULL は幅計測パス (text-anchor 用) */
    if (!sink) return true;
    if (!sink->move_to || !sink->line_to || !sink->quad_to || !sink->close_path) return false;

    uint32_t a, b;
    if (f->loca_long) {
        size_t loff = (size_t)f->loca + (size_t)gi * 4u;
        if (loff + 8u > f->size) return false;
        a = ttf_rd32(f->data + loff);
        b = ttf_rd32(f->data + loff + 4u);
    } else {
        size_t loff = (size_t)f->loca + (size_t)gi * 2u;
        if (loff + 4u > f->size) return false;
        a = 2u * (uint32_t)ttf_rd16(f->data + loff);
        b = 2u * (uint32_t)ttf_rd16(f->data + loff + 2u);
    }

    /* 空白文字等で輪郭がない場合 */
    if (b <= a) return true;
    if ((size_t)f->glyf + (size_t)b > f->size || b - a < 10u) return false;

    const uint8_t *p = f->data + f->glyf + a;
    const uint8_t *end = f->data + f->glyf + b;
    int16_t nc = (int16_t)ttf_rd16(p);
    if (nc <= 0) {
        /* 複合グリフ (nc < 0) は空白扱い（Noto Sans JP 等の単純グリフフォント対象） */
        return true;
    }

    const uint8_t *ends = p + 10u;
    if (ends + (size_t)nc * 2u + 2u > end) return false;
    int n_pts = (int)ttf_rd16(ends + (size_t)(nc - 1) * 2u) + 1;
    if (n_pts <= 0 || (uint32_t)n_pts > SVG_TTF_MAX_POINTS) return false;

    const uint8_t *q = ends + (size_t)nc * 2u;
    uint16_t instr_len = ttf_rd16(q);
    q += 2u + (size_t)instr_len;
    if (q > end) return false;

    for (int i = 0; i < n_pts; ) {
        if (q >= end) return false;
        uint8_t fl = *q++;
        f->flags[i++] = fl;
        if (fl & 8u) {
            if (q >= end) return false;
            uint8_t rep = *q++;
            while (rep-- > 0u && i < n_pts) {
                f->flags[i++] = fl;
            }
        }
    }

    /* X 座標 (フォント単位 -> SVG座標: 右向き正) */
    int32_t vx = 0;
    for (int i = 0; i < n_pts; ++i) {
        uint8_t fl = f->flags[i];
        if (fl & 2u) {
            if (q >= end) return false;
            int32_t d = (int32_t)(*q++);
            vx += (fl & 0x10u) ? d : -d;
        } else if (!(fl & 0x10u)) {
            if (q + 2u > end) return false;
            vx += (int32_t)(int16_t)ttf_rd16(q);
            q += 2u;
        }
        f->pts_x[i] = (float)vx * scale;
    }

    /* Y 座標 (フォント単位は上向き正 -> SVG座標は下向き正なので符号反転) */
    int32_t vy = 0;
    for (int i = 0; i < n_pts; ++i) {
        uint8_t fl = f->flags[i];
        if (fl & 4u) {
            if (q >= end) return false;
            int32_t d = (int32_t)(*q++);
            vy += (fl & 0x20u) ? d : -d;
        } else if (!(fl & 0x20u)) {
            if (q + 2u > end) return false;
            vy += (int32_t)(int16_t)ttf_rd16(q);
            q += 2u;
        }
        f->pts_y[i] = -(float)vy * scale;
    }

    int start_idx = 0;
    for (int c = 0; c < (int)nc; ++c) {
        int end_idx = (int)ttf_rd16(ends + (size_t)c * 2u);
        if (end_idx < start_idx || end_idx >= n_pts) break;
        if (!ttf_emit_contour(f, start_idx, end_idx, sink, sink_ctx)) {
            return false;
        }
        start_idx = end_idx + 1;
    }

    return true;
}
