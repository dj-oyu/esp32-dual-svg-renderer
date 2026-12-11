#include "interpreter.h"
#include <string.h>
#include <math.h>
#include <ctype.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * 低レベルバイナリ出力ヘルパ
 * ========================================================================= */
static bool emit_bytes(svg_interpreter_ctx_t *ctx, const void *data, size_t len) {
    if (!ctx || !ctx->out_buf || ctx->out_len + len > ctx->out_cap) {
        return false;
    }
    memcpy(ctx->out_buf + ctx->out_len, data, len);
    ctx->out_len += len;
    return true;
}

static bool emit_u8(svg_interpreter_ctx_t *ctx, uint8_t v)  { return emit_bytes(ctx, &v, sizeof(v)); }
static bool emit_u16(svg_interpreter_ctx_t *ctx, uint16_t v){ return emit_bytes(ctx, &v, sizeof(v)); }
static bool emit_u32(svg_interpreter_ctx_t *ctx, uint32_t v){ return emit_bytes(ctx, &v, sizeof(v)); }
static bool emit_q16(svg_interpreter_ctx_t *ctx, q16_16_t v){ return emit_bytes(ctx, &v, sizeof(v)); }

static q16_16_t clamp_f_to_q16(float f) {
    if (f > 32767.0f) f = 32767.0f;
    if (f < -32767.0f) f = -32767.0f;
    return FLOAT_TO_Q16_16(f);
}

/* =========================================================================
 * 2D 浮動小数点アフィン行列 (Interpreter側での事前乗算用)
 * [a c tx; b d ty; 0 0 1]
 * ========================================================================= */
typedef struct {
    float a, b, c, d, tx, ty;
} fmat2d_t;

static fmat2d_t fmat_identity(void) {
    fmat2d_t m = { 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f };
    return m;
}

static fmat2d_t fmat_mul(fmat2d_t m1, fmat2d_t m2) {
    fmat2d_t r;
    r.a  = m1.a * m2.a  + m1.c * m2.b;
    r.b  = m1.b * m2.a  + m1.d * m2.b;
    r.c  = m1.a * m2.c  + m1.c * m2.d;
    r.d  = m1.b * m2.c  + m1.d * m2.d;
    r.tx = m1.a * m2.tx + m1.c * m2.ty + m1.tx;
    r.ty = m1.b * m2.tx + m1.d * m2.ty + m1.ty;
    return r;
}

static void fmat_apply(const fmat2d_t *m, float x, float y, float *ox, float *oy) {
    *ox = m->a * x + m->c * y + m->tx;
    *oy = m->b * x + m->d * y + m->ty;
}

static ir_matrix2d_t fmat_to_ir(fmat2d_t m) {
    ir_matrix2d_t r;
    r.a  = clamp_f_to_q16(m.a);
    r.b  = clamp_f_to_q16(m.b);
    r.c  = clamp_f_to_q16(m.c);
    r.d  = clamp_f_to_q16(m.d);
    r.tx = clamp_f_to_q16(m.tx);
    r.ty = clamp_f_to_q16(m.ty);
    return r;
}

static float fmat_avg_scale(const fmat2d_t *m) {
    float sx = sqrtf(m->a * m->a + m->b * m->b);
    float sy = sqrtf(m->c * m->c + m->d * m->d);
    return 0.5f * (sx + sy);
}

/* =========================================================================
 * 文字列 / 数値 / 色 / transform パーサ
 * ========================================================================= */
static bool streq_ci(const char *a, size_t a_len, const char *b) {
    size_t b_len = strlen(b);
    if (a_len != b_len) return false;
    for (size_t i = 0; i < a_len; ++i) {
        if (tolower((unsigned char)a[i]) != tolower((unsigned char)b[i])) return false;
    }
    return true;
}

static void skip_ws_comma(const char **p, const char *end) {
    while (*p < end && (isspace((unsigned char)**p) || **p == ',')) {
        (*p)++;
    }
}

static bool parse_float_token(const char **p, const char *end, float *out) {
    skip_ws_comma(p, end);
    if (*p >= end) return false;

    const char *s = *p;
    bool neg = false;
    if (*s == '+' || *s == '-') {
        neg = (*s == '-');
        s++;
    }
    bool has_digits = false;
    double val = 0.0;
    while (s < end && isdigit((unsigned char)*s)) {
        val = val * 10.0 + (double)(*s - '0');
        s++;
        has_digits = true;
    }
    if (s < end && *s == '.') {
        s++;
        double frac = 0.1;
        while (s < end && isdigit((unsigned char)*s)) {
            val += (double)(*s - '0') * frac;
            frac *= 0.1;
            s++;
            has_digits = true;
        }
    }
    if (!has_digits) return false;

    if (s < end && (*s == 'e' || *s == 'E')) {
        const char *es = s + 1;
        bool eneg = false;
        if (es < end && (*es == '+' || *es == '-')) {
            eneg = (*es == '-');
            es++;
        }
        int exp_val = 0;
        bool has_exp = false;
        while (es < end && isdigit((unsigned char)*es)) {
            exp_val = exp_val * 10 + (*es - '0');
            es++;
            has_exp = true;
        }
        if (has_exp) {
            if (eneg) exp_val = -exp_val;
            val *= pow(10.0, (double)exp_val);
            s = es;
        }
    }

    /* 単位サフィックス (px, pt等) を読み飛ばす */
    if (s + 1 < end && s[0] == 'p' && s[1] == 'x') {
        s += 2;
    }

    *p = s;
    *out = (float)(neg ? -val : val);
    return true;
}

/* SVG Arc フラグ (0 または 1、スペースなしで連続しうる) */
static bool parse_arc_flag(const char **p, const char *end, int *out) {
    skip_ws_comma(p, end);
    if (*p >= end) return false;
    if (**p == '0' || **p == '1') {
        *out = (**p == '1') ? 1 : 0;
        (*p)++;
        return true;
    }
    return false;
}

static int hex_digit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

typedef struct {
    const char *name;
    uint32_t    rgba;
} named_color_t;

static const named_color_t k_named_colors[] = {
    { "black",         0x000000FFu },
    { "white",         0xFFFFFFFFu },
    { "red",           0xFF0000FFu },
    { "green",         0x008000FFu },
    { "lime",          0x00FF00FFu },
    { "blue",          0x0000FFFFu },
    { "yellow",        0xFFFF00FFu },
    { "cyan",          0x00FFFFFFu },
    { "aqua",          0x00FFFFFFu },
    { "magenta",       0xFF00FFFFu },
    { "fuchsia",       0xFF00FFFFu },
    { "orange",        0xFFA500FFu },
    { "purple",        0x800080FFu },
    { "pink",          0xFFC0CBFFu },
    { "gray",          0x808080FFu },
    { "grey",          0x808080FFu },
    { "silver",        0xC0C0C0FFu },
    { "lightgray",     0xD3D3D3FFu },
    { "darkgray",      0xA9A9A9FFu },
    { "darkslategray", 0x2F4F4FFFu },
    { "slategray",     0x708090FFu },
    { "navy",          0x000080FFu },
    { "teal",          0x008080FFu },
    { "olive",         0x808000FFu },
    { "maroon",        0x800000FFu },
    { "gold",          0xFFD700FFu },
    { "coral",         0xFF7F50FFu },
    { "crimson",       0xDC143CFFu },
    { "tomato",        0xFF6347FFu },
    { "skyblue",       0x87CEEBFFu },
    { "dodgerblue",    0x1E90FFFFu },
    { "limegreen",     0x32CD32FFu },
    { "indigo",        0x4B0082FFu }
};

static bool parse_color(const char *s, size_t len, uint32_t *out_rgba, bool *out_is_none) {
    while (len > 0 && isspace((unsigned char)*s)) { s++; len--; }
    while (len > 0 && isspace((unsigned char)s[len - 1])) { len--; }
    if (len == 0) return false;

    if (streq_ci(s, len, "none") || streq_ci(s, len, "transparent")) {
        *out_rgba = 0x00000000u;
        *out_is_none = true;
        return true;
    }
    *out_is_none = false;

    if (s[0] == '#') {
        if (len == 4 || len == 5) {
            int r = hex_digit(s[1]), g = hex_digit(s[2]), b = hex_digit(s[3]);
            int a = (len == 5) ? hex_digit(s[4]) : 15;
            if (r < 0 || g < 0 || b < 0 || a < 0) return false;
            *out_rgba = ((uint32_t)(r * 17) << 24) | ((uint32_t)(g * 17) << 16) |
                        ((uint32_t)(b * 17) << 8)  | (uint32_t)(a * 17);
            return true;
        } else if (len == 7 || len == 9) {
            int r1 = hex_digit(s[1]), r2 = hex_digit(s[2]);
            int g1 = hex_digit(s[3]), g2 = hex_digit(s[4]);
            int b1 = hex_digit(s[5]), b2 = hex_digit(s[6]);
            int a1 = (len == 9) ? hex_digit(s[7]) : 15;
            int a2 = (len == 9) ? hex_digit(s[8]) : 15;
            if (r1 < 0 || r2 < 0 || g1 < 0 || g2 < 0 || b1 < 0 || b2 < 0 || a1 < 0 || a2 < 0) return false;
            *out_rgba = ((uint32_t)((r1 << 4) | r2) << 24) |
                        ((uint32_t)((g1 << 4) | g2) << 16) |
                        ((uint32_t)((b1 << 4) | b2) << 8)  |
                        (uint32_t)((a1 << 4) | a2);
            return true;
        }
        return false;
    }

    if ((len > 4 && strncmp(s, "rgb(", 4) == 0) || (len > 5 && strncmp(s, "rgba(", 5) == 0)) {
        const char *p = strchr(s, '(');
        const char *end = s + len;
        if (!p || p >= end) return false;
        p++;
        float r = 0, g = 0, b = 0, a = 1.0f;
        if (!parse_float_token(&p, end, &r)) return false;
        if (!parse_float_token(&p, end, &g)) return false;
        if (!parse_float_token(&p, end, &b)) return false;
        if (!parse_float_token(&p, end, &a)) a = 1.0f;
        if (r < 0) r = 0;
        if (r > 255) r = 255;
        if (g < 0) g = 0;
        if (g > 255) g = 255;
        if (b < 0) b = 0;
        if (b > 255) b = 255;
        if (a < 0) a = 0;
        if (a > 1) a = 1;
        *out_rgba = ((uint32_t)(uint8_t)(r + 0.5f) << 24) |
                    ((uint32_t)(uint8_t)(g + 0.5f) << 16) |
                    ((uint32_t)(uint8_t)(b + 0.5f) << 8)  |
                    (uint32_t)(uint8_t)(a * 255.0f + 0.5f);
        return true;
    }

    for (size_t i = 0; i < sizeof(k_named_colors) / sizeof(k_named_colors[0]); ++i) {
        if (streq_ci(s, len, k_named_colors[i].name)) {
            *out_rgba = k_named_colors[i].rgba;
            return true;
        }
    }
    return false;
}

static fmat2d_t parse_transform(const char *s, size_t len) {
    fmat2d_t res = fmat_identity();
    const char *p = s;
    const char *end = s + len;

    while (p < end) {
        while (p < end && (isspace((unsigned char)*p) || *p == ',')) p++;
        if (p >= end) break;
        const char *fn_start = p;
        while (p < end && isalpha((unsigned char)*p)) p++;
        size_t fn_len = (size_t)(p - fn_start);
        while (p < end && isspace((unsigned char)*p)) p++;
        if (p >= end || *p != '(') break;
        p++;
        const char *arg_end = p;
        while (arg_end < end && *arg_end != ')') arg_end++;

        float v[6] = {0};
        int n = 0;
        const char *ap = p;
        while (n < 6 && parse_float_token(&ap, arg_end, &v[n])) {
            n++;
        }

        fmat2d_t t = fmat_identity();
        if (streq_ci(fn_start, fn_len, "translate") && n >= 1) {
            t.tx = v[0];
            t.ty = (n >= 2) ? v[1] : 0.0f;
        } else if (streq_ci(fn_start, fn_len, "scale") && n >= 1) {
            t.a = v[0];
            t.d = (n >= 2) ? v[1] : v[0];
        } else if (streq_ci(fn_start, fn_len, "rotate") && n >= 1) {
            float rad = v[0] * (float)(M_PI / 180.0);
            float cs = cosf(rad);
            float sn = sinf(rad);
            t.a = cs;  t.c = -sn;
            t.b = sn;  t.d = cs;
            if (n >= 3) {
                fmat2d_t pre  = { 1, 0, 0, 1, v[1], v[2] };
                fmat2d_t post = { 1, 0, 0, 1, -v[1], -v[2] };
                t = fmat_mul(fmat_mul(pre, t), post);
            }
        } else if (streq_ci(fn_start, fn_len, "skewX") && n >= 1) {
            t.c = tanf(v[0] * (float)(M_PI / 180.0));
        } else if (streq_ci(fn_start, fn_len, "skewY") && n >= 1) {
            t.b = tanf(v[0] * (float)(M_PI / 180.0));
        } else if (streq_ci(fn_start, fn_len, "matrix") && n == 6) {
            t.a = v[0]; t.b = v[1]; t.c = v[2]; t.d = v[3]; t.tx = v[4]; t.ty = v[5];
        }
        res = fmat_mul(res, t);
        p = (arg_end < end) ? arg_end + 1 : end;
    }
    return res;
}

/* =========================================================================
 * パス正規化ヘルパ (すべて絶対座標の MOVE_TO / LINE_TO / CUBIC_TO へ)
 * ========================================================================= */
static bool emit_move_to(svg_interpreter_ctx_t *ctx, const fmat2d_t *m, float x, float y) {
    float tx, ty;
    fmat_apply(m, x, y, &tx, &ty);
    return emit_u8(ctx, IR_OP_MOVE_TO) &&
           emit_q16(ctx, clamp_f_to_q16(tx)) &&
           emit_q16(ctx, clamp_f_to_q16(ty));
}

static bool emit_line_to(svg_interpreter_ctx_t *ctx, const fmat2d_t *m, float x, float y) {
    float tx, ty;
    fmat_apply(m, x, y, &tx, &ty);
    return emit_u8(ctx, IR_OP_LINE_TO) &&
           emit_q16(ctx, clamp_f_to_q16(tx)) &&
           emit_q16(ctx, clamp_f_to_q16(ty));
}

static bool emit_cubic_to(
    svg_interpreter_ctx_t *ctx, const fmat2d_t *m,
    float x1, float y1, float x2, float y2, float x, float y
) {
    float tx1, ty1, tx2, ty2, tx, ty;
    fmat_apply(m, x1, y1, &tx1, &ty1);
    fmat_apply(m, x2, y2, &tx2, &ty2);
    fmat_apply(m, x,  y,  &tx,  &ty);
    return emit_u8(ctx, IR_OP_CUBIC_TO) &&
           emit_q16(ctx, clamp_f_to_q16(tx1)) && emit_q16(ctx, clamp_f_to_q16(ty1)) &&
           emit_q16(ctx, clamp_f_to_q16(tx2)) && emit_q16(ctx, clamp_f_to_q16(ty2)) &&
           emit_q16(ctx, clamp_f_to_q16(tx))  && emit_q16(ctx, clamp_f_to_q16(ty));
}

/* W3C SVG 1.1 F.6.5/F.6.6: 楕円弧 (A/a) -> 三次ベジェ曲線列への変換 */
static bool emit_arc_as_cubics(
    svg_interpreter_ctx_t *ctx, const fmat2d_t *m,
    float x1, float y1, float rx, float ry, float phi_deg,
    int large_arc, int sweep, float x2, float y2
) {
    if (fabsf(x1 - x2) < 1e-6f && fabsf(y1 - y2) < 1e-6f) return true;
    rx = fabsf(rx);
    ry = fabsf(ry);
    if (rx < 1e-6f || ry < 1e-6f) {
        return emit_line_to(ctx, m, x2, y2);
    }

    double phi = (double)phi_deg * (M_PI / 180.0);
    double cos_phi = cos(phi);
    double sin_phi = sin(phi);

    double dx2 = 0.5 * ((double)x1 - (double)x2);
    double dy2 = 0.5 * ((double)y1 - (double)y2);
    double x1p =  cos_phi * dx2 + sin_phi * dy2;
    double y1p = -sin_phi * dx2 + cos_phi * dy2;

    double rx_d = (double)rx, ry_d = (double)ry;
    double rx2 = rx_d * rx_d, ry2 = ry_d * ry_d;
    double x1p2 = x1p * x1p, y1p2 = y1p * y1p;

    /* 半径が小さすぎる場合はスケーリング補正 (F.6.6.3) */
    double lambda = x1p2 / rx2 + y1p2 / ry2;
    if (lambda > 1.0) {
        double s = sqrt(lambda);
        rx_d *= s;
        ry_d *= s;
        rx2 = rx_d * rx_d;
        ry2 = ry_d * ry_d;
    }

    double num = rx2 * ry2 - rx2 * y1p2 - ry2 * x1p2;
    double den = rx2 * y1p2 + ry2 * x1p2;
    if (den < 1e-12) return emit_line_to(ctx, m, x2, y2);
    double sq = (num > 0.0) ? sqrt(num / den) : 0.0;
    if (large_arc == sweep) sq = -sq;

    double cxp =  sq * (rx_d * y1p / ry_d);
    double cyp = -sq * (ry_d * x1p / rx_d);

    double cx = cos_phi * cxp - sin_phi * cyp + 0.5 * ((double)x1 + (double)x2);
    double cy = sin_phi * cxp + cos_phi * cyp + 0.5 * ((double)y1 + (double)y2);

    double ux = (x1p - cxp) / rx_d;
    double uy = (y1p - cyp) / ry_d;
    double vx = (-x1p - cxp) / rx_d;
    double vy = (-y1p - cyp) / ry_d;

    double theta1 = atan2(uy, ux);
    double dtheta = atan2(ux * vy - uy * vx, ux * vx + uy * vy);
    if (!sweep && dtheta > 0.0) dtheta -= 2.0 * M_PI;
    if (sweep && dtheta < 0.0)  dtheta += 2.0 * M_PI;

    int segs = (int)ceil(fabs(dtheta) / (M_PI * 0.5));
    if (segs < 1) segs = 1;
    if (segs > 8) segs = 8;

    double delta = dtheta / (double)segs;
    double alpha = (4.0 / 3.0) * tan(delta * 0.25);

    for (int i = 0; i < segs; ++i) {
        double t1 = theta1 + (double)i * delta;
        double t2 = t1 + delta;
        double ct1 = cos(t1), st1 = sin(t1);
        double ct2 = cos(t2), st2 = sin(t2);

        double p1x = ct1 - alpha * st1;
        double p1y = st1 + alpha * ct1;
        double p2x = ct2 + alpha * st2;
        double p2y = st2 - alpha * ct2;
        double p3x = ct2;
        double p3y = st2;

        float bx1 = (float)(cx + cos_phi * rx_d * p1x - sin_phi * ry_d * p1y);
        float by1 = (float)(cy + sin_phi * rx_d * p1x + cos_phi * ry_d * p1y);
        float bx2 = (float)(cx + cos_phi * rx_d * p2x - sin_phi * ry_d * p2y);
        float by2 = (float)(cy + sin_phi * rx_d * p2x + cos_phi * ry_d * p2y);
        float bx3 = (i == segs - 1) ? x2 : (float)(cx + cos_phi * rx_d * p3x - sin_phi * ry_d * p3y);
        float by3 = (i == segs - 1) ? y2 : (float)(cy + sin_phi * rx_d * p3x + cos_phi * ry_d * p3y);

        if (!emit_cubic_to(ctx, m, bx1, by1, bx2, by2, bx3, by3)) return false;
    }
    return true;
}

static bool compile_path_d(svg_interpreter_ctx_t *ctx, const fmat2d_t *m, const char *d, size_t d_len) {
    const char *p = d;
    const char *end = d + d_len;
    char cmd = 0;
    char prev_cmd = 0;

    float cx = 0.0f, cy = 0.0f;
    float sx = 0.0f, sy = 0.0f;
    float last_cp_x = 0.0f, last_cp_y = 0.0f;

    while (p < end) {
        skip_ws_comma(&p, end);
        if (p >= end) break;

        if (isalpha((unsigned char)*p)) {
            cmd = *p++;
        } else if (cmd == 0) {
            break;
        }

        switch (cmd) {
            case 'M':
            case 'm': {
                float x, y;
                if (!parse_float_token(&p, end, &x) || !parse_float_token(&p, end, &y)) return true;
                if (cmd == 'm') { x += cx; y += cy; }
                cx = sx = x;
                cy = sy = y;
                if (!emit_move_to(ctx, m, cx, cy)) return false;
                prev_cmd = cmd;
                /* 以降の連続座標は暗黙の L/l */
                cmd = (cmd == 'M') ? 'L' : 'l';
                break;
            }
            case 'L':
            case 'l': {
                float x, y;
                if (!parse_float_token(&p, end, &x) || !parse_float_token(&p, end, &y)) return true;
                if (cmd == 'l') { x += cx; y += cy; }
                cx = x; cy = y;
                if (!emit_line_to(ctx, m, cx, cy)) return false;
                prev_cmd = cmd;
                break;
            }
            case 'H':
            case 'h': {
                float x;
                if (!parse_float_token(&p, end, &x)) return true;
                cx = (cmd == 'h') ? (cx + x) : x;
                if (!emit_line_to(ctx, m, cx, cy)) return false;
                prev_cmd = cmd;
                break;
            }
            case 'V':
            case 'v': {
                float y;
                if (!parse_float_token(&p, end, &y)) return true;
                cy = (cmd == 'v') ? (cy + y) : y;
                if (!emit_line_to(ctx, m, cx, cy)) return false;
                prev_cmd = cmd;
                break;
            }
            case 'C':
            case 'c': {
                float x1, y1, x2, y2, x, y;
                if (!parse_float_token(&p, end, &x1) || !parse_float_token(&p, end, &y1) ||
                    !parse_float_token(&p, end, &x2) || !parse_float_token(&p, end, &y2) ||
                    !parse_float_token(&p, end, &x)  || !parse_float_token(&p, end, &y)) return true;
                if (cmd == 'c') {
                    x1 += cx; y1 += cy; x2 += cx; y2 += cy; x += cx; y += cy;
                }
                if (!emit_cubic_to(ctx, m, x1, y1, x2, y2, x, y)) return false;
                last_cp_x = x2; last_cp_y = y2;
                cx = x; cy = y;
                prev_cmd = cmd;
                break;
            }
            case 'S':
            case 's': {
                float x2, y2, x, y;
                if (!parse_float_token(&p, end, &x2) || !parse_float_token(&p, end, &y2) ||
                    !parse_float_token(&p, end, &x)  || !parse_float_token(&p, end, &y)) return true;
                float x1 = cx, y1 = cy;
                if (prev_cmd == 'C' || prev_cmd == 'c' || prev_cmd == 'S' || prev_cmd == 's') {
                    x1 = 2.0f * cx - last_cp_x;
                    y1 = 2.0f * cy - last_cp_y;
                }
                if (cmd == 's') { x2 += cx; y2 += cy; x += cx; y += cy; }
                if (!emit_cubic_to(ctx, m, x1, y1, x2, y2, x, y)) return false;
                last_cp_x = x2; last_cp_y = y2;
                cx = x; cy = y;
                prev_cmd = cmd;
                break;
            }
            case 'Q':
            case 'q': {
                float qx, qy, x, y;
                if (!parse_float_token(&p, end, &qx) || !parse_float_token(&p, end, &qy) ||
                    !parse_float_token(&p, end, &x)  || !parse_float_token(&p, end, &y)) return true;
                if (cmd == 'q') { qx += cx; qy += cy; x += cx; y += cy; }
                /* 二次ベジェ -> 三次ベジェへの厳密次数昇格 */
                float c1x = cx + (2.0f / 3.0f) * (qx - cx);
                float c1y = cy + (2.0f / 3.0f) * (qy - cy);
                float c2x = x  + (2.0f / 3.0f) * (qx - x);
                float c2y = y  + (2.0f / 3.0f) * (qy - y);
                if (!emit_cubic_to(ctx, m, c1x, c1y, c2x, c2y, x, y)) return false;
                last_cp_x = qx; last_cp_y = qy;
                cx = x; cy = y;
                prev_cmd = cmd;
                break;
            }
            case 'T':
            case 't': {
                float x, y;
                if (!parse_float_token(&p, end, &x) || !parse_float_token(&p, end, &y)) return true;
                float qx = cx, qy = cy;
                if (prev_cmd == 'Q' || prev_cmd == 'q' || prev_cmd == 'T' || prev_cmd == 't') {
                    qx = 2.0f * cx - last_cp_x;
                    qy = 2.0f * cy - last_cp_y;
                }
                if (cmd == 't') { x += cx; y += cy; }
                float c1x = cx + (2.0f / 3.0f) * (qx - cx);
                float c1y = cy + (2.0f / 3.0f) * (qy - cy);
                float c2x = x  + (2.0f / 3.0f) * (qx - x);
                float c2y = y  + (2.0f / 3.0f) * (qy - y);
                if (!emit_cubic_to(ctx, m, c1x, c1y, c2x, c2y, x, y)) return false;
                last_cp_x = qx; last_cp_y = qy;
                cx = x; cy = y;
                prev_cmd = cmd;
                break;
            }
            case 'A':
            case 'a': {
                float rx, ry, rot, x, y;
                int large_arc = 0, sweep = 0;
                if (!parse_float_token(&p, end, &rx) || !parse_float_token(&p, end, &ry) ||
                    !parse_float_token(&p, end, &rot) ||
                    !parse_arc_flag(&p, end, &large_arc) || !parse_arc_flag(&p, end, &sweep) ||
                    !parse_float_token(&p, end, &x) || !parse_float_token(&p, end, &y)) return true;
                if (cmd == 'a') { x += cx; y += cy; }
                if (!emit_arc_as_cubics(ctx, m, cx, cy, rx, ry, rot, large_arc, sweep, x, y)) return false;
                cx = x; cy = y;
                prev_cmd = cmd;
                break;
            }
            case 'Z':
            case 'z': {
                if (!emit_u8(ctx, IR_OP_CLOSE_PATH)) return false;
                cx = sx; cy = sy;
                prev_cmd = cmd;
                cmd = 0;
                break;
            }
            default:
                return true;
        }
    }
    return true;
}

/* =========================================================================
 * スタイル状態スタック & XML 属性パーサ
 * ========================================================================= */
typedef struct {
    fmat2d_t xform;
    uint32_t fill_rgba;
    bool     has_fill;
    uint8_t  fill_rule;
    uint32_t stroke_rgba;
    bool     has_stroke;
    float    stroke_width;
    float    opacity;
    float    fill_opacity;
    float    stroke_opacity;
    uint16_t node_id;
    bool     emitted_begin_node;
} svg_state_t;

typedef struct {
    const char *name;
    size_t      name_len;
    const char *val;
    size_t      val_len;
} xml_attr_t;

#define MAX_TAG_ATTRS 32u

static uint32_t apply_alpha_scale(uint32_t rgba, float scale) {
    if (scale < 0.0f) scale = 0.0f;
    if (scale > 1.0f) scale = 1.0f;
    uint32_t a = (rgba & 0xFFu);
    uint32_t na = (uint32_t)((float)a * scale + 0.5f);
    if (na > 255u) na = 255u;
    return (rgba & 0xFFFFFF00u) | na;
}

static void apply_style_kv(svg_state_t *st, const char *k, size_t k_len, const char *v, size_t v_len) {
    if (streq_ci(k, k_len, "fill")) {
        uint32_t rgba = 0;
        bool is_none = false;
        if (parse_color(v, v_len, &rgba, &is_none)) {
            st->fill_rgba = rgba;
            st->has_fill = !is_none;
        }
    } else if (streq_ci(k, k_len, "stroke")) {
        uint32_t rgba = 0;
        bool is_none = false;
        if (parse_color(v, v_len, &rgba, &is_none)) {
            st->stroke_rgba = rgba;
            st->has_stroke = !is_none;
        }
    } else if (streq_ci(k, k_len, "stroke-width")) {
        const char *p = v;
        float w = 1.0f;
        if (parse_float_token(&p, v + v_len, &w) && w >= 0.0f) {
            st->stroke_width = w;
        }
    } else if (streq_ci(k, k_len, "fill-rule")) {
        if (streq_ci(v, v_len, "evenodd")) st->fill_rule = IR_FILL_EVENODD;
        else st->fill_rule = IR_FILL_NONZERO;
    } else if (streq_ci(k, k_len, "opacity")) {
        const char *p = v;
        float o = 1.0f;
        if (parse_float_token(&p, v + v_len, &o)) st->opacity *= o;
    } else if (streq_ci(k, k_len, "fill-opacity")) {
        const char *p = v;
        float o = 1.0f;
        if (parse_float_token(&p, v + v_len, &o)) st->fill_opacity = o;
    } else if (streq_ci(k, k_len, "stroke-opacity")) {
        const char *p = v;
        float o = 1.0f;
        if (parse_float_token(&p, v + v_len, &o)) st->stroke_opacity = o;
    }
}

static void parse_inline_style(svg_state_t *st, const char *s, size_t len) {
    const char *p = s;
    const char *end = s + len;
    while (p < end) {
        while (p < end && (isspace((unsigned char)*p) || *p == ';')) p++;
        const char *k = p;
        while (p < end && *p != ':' && *p != ';') p++;
        const char *k_end = p;
        while (k_end > k && isspace((unsigned char)k_end[-1])) k_end--;
        if (p >= end || *p != ':') {
            if (p < end) p++;
            continue;
        }
        p++;
        while (p < end && isspace((unsigned char)*p)) p++;
        const char *v = p;
        while (p < end && *p != ';') p++;
        const char *v_end = p;
        while (v_end > v && isspace((unsigned char)v_end[-1])) v_end--;
        apply_style_kv(st, k, (size_t)(k_end - k), v, (size_t)(v_end - v));
    }
}

static const xml_attr_t *find_attr(const xml_attr_t *attrs, size_t n, const char *name) {
    for (size_t i = 0; i < n; ++i) {
        if (streq_ci(attrs[i].name, attrs[i].name_len, name)) return &attrs[i];
    }
    return NULL;
}

static float attr_float(const xml_attr_t *attrs, size_t n, const char *name, float def_val) {
    const xml_attr_t *a = find_attr(attrs, n, name);
    if (!a) return def_val;
    const char *p = a->val;
    float v = def_val;
    parse_float_token(&p, a->val + a->val_len, &v);
    return v;
}

static uint16_t register_node_id(svg_interpreter_ctx_t *ctx, const char *id_val, size_t id_len) {
    if (!ctx || id_len == 0 || ctx->next_node_id >= IR_MAX_NODES) return 0;
    uint16_t nid = ctx->next_node_id++;
    if (ctx->id_count < SVG_MAX_ID_ENTRIES) {
        size_t copy_len = (id_len < SVG_MAX_ID_NAME_LEN - 1) ? id_len : (SVG_MAX_ID_NAME_LEN - 1);
        memcpy(ctx->id_table[ctx->id_count].name, id_val, copy_len);
        ctx->id_table[ctx->id_count].name[copy_len] = '\0';
        ctx->id_table[ctx->id_count].node_id = nid;
        ctx->id_count++;
    }
    return nid;
}

static bool emit_paint_state(svg_interpreter_ctx_t *ctx, const svg_state_t *st, float stroke_scale) {
    uint32_t fill_rgba = st->has_fill ? apply_alpha_scale(st->fill_rgba, st->opacity * st->fill_opacity) : 0u;
    uint32_t stroke_rgba = st->has_stroke ? apply_alpha_scale(st->stroke_rgba, st->opacity * st->stroke_opacity) : 0u;
    q16_16_t stroke_w = st->has_stroke ? clamp_f_to_q16(st->stroke_width * stroke_scale) : 0;

    if (!emit_u8(ctx, IR_OP_SET_FILL)) return false;
    if (!emit_u32(ctx, fill_rgba)) return false;
    if (!emit_u8(ctx, st->fill_rule)) return false;

    if (!emit_u8(ctx, IR_OP_SET_STROKE)) return false;
    if (!emit_u32(ctx, stroke_rgba)) return false;
    if (!emit_q16(ctx, stroke_w)) return false;
    return true;
}

/* =========================================================================
 * 公開 API 実装
 * ========================================================================= */
void svg_interpreter_init(svg_interpreter_ctx_t *ctx, uint8_t *out_buf, size_t out_cap) {
    if (!ctx) return;
    ctx->out_buf = out_buf;
    ctx->out_cap = out_cap;
    ctx->out_len = 0;
    ctx->next_node_id = 1;
    ctx->id_count = 0;
}

uint16_t svg_interpreter_find_node_id(const svg_interpreter_ctx_t *ctx, const char *id_name) {
    if (!ctx || !id_name) return 0;
    for (size_t i = 0; i < ctx->id_count; ++i) {
        if (strcmp(ctx->id_table[i].name, id_name) == 0) {
            return ctx->id_table[i].node_id;
        }
    }
    return 0;
}

bool svg_interpreter_compile_svg(svg_interpreter_ctx_t *ctx, const char *svg_xml, size_t svg_len) {
    if (!ctx || !ctx->out_buf || !svg_xml || svg_len == 0) return false;
    ctx->out_len = 0;
    ctx->next_node_id = 1;
    ctx->id_count = 0;

    svg_state_t stack[IR_MAX_PATH_DEPTH];
    size_t sp = 0;

    /* ルートデフォルトスタイル (SVG仕様: fill=black, stroke=none, stroke-width=1) */
    memset(&stack[0], 0, sizeof(stack[0]));
    stack[0].xform = fmat_identity();
    stack[0].fill_rgba = 0x000000FFu;
    stack[0].has_fill = true;
    stack[0].fill_rule = IR_FILL_NONZERO;
    stack[0].stroke_rgba = 0u;
    stack[0].has_stroke = false;
    stack[0].stroke_width = 1.0f;
    stack[0].opacity = 1.0f;
    stack[0].fill_opacity = 1.0f;
    stack[0].stroke_opacity = 1.0f;

    const char *p = svg_xml;
    const char *end = svg_xml + svg_len;

    while (p < end) {
        while (p < end && *p != '<') p++;
        if (p >= end) break;
        p++; /* skip '<' */
        if (p >= end) break;

        /* コメント <!-- ... --> や PI <? ... ?> や DOCTYPE <! ... > をスキップ */
        if (*p == '!' || *p == '?') {
            if (p + 2 < end && p[0] == '!' && p[1] == '-' && p[2] == '-') {
                p += 3;
                while (p + 2 < end && !(p[0] == '-' && p[1] == '-' && p[2] == '>')) p++;
                if (p + 2 < end) p += 3;
            } else {
                while (p < end && *p != '>') p++;
                if (p < end) p++;
            }
            continue;
        }

        /* 終了タグ </...> */
        if (*p == '/') {
            while (p < end && *p != '>') p++;
            if (p < end) p++;
            if (sp > 0) {
                if (stack[sp].emitted_begin_node) {
                    if (!emit_u8(ctx, IR_OP_END_NODE)) return false;
                }
                sp--;
            }
            continue;
        }

        /* タグ名パース */
        const char *tag_start = p;
        while (p < end && !isspace((unsigned char)*p) && *p != '>' && *p != '/') p++;
        size_t tag_len = (size_t)(p - tag_start);

        /* 属性リストパース */
        xml_attr_t attrs[MAX_TAG_ATTRS];
        size_t attr_count = 0;
        bool self_closing = false;

        while (p < end) {
            while (p < end && isspace((unsigned char)*p)) p++;
            if (p >= end) break;
            if (*p == '>') { p++; break; }
            if (*p == '/' && p + 1 < end && p[1] == '>') {
                self_closing = true;
                p += 2;
                break;
            }
            const char *an = p;
            while (p < end && *p != '=' && !isspace((unsigned char)*p) && *p != '>' && *p != '/') p++;
            size_t an_len = (size_t)(p - an);
            while (p < end && isspace((unsigned char)*p)) p++;
            const char *av = "";
            size_t av_len = 0;
            if (p < end && *p == '=') {
                p++;
                while (p < end && isspace((unsigned char)*p)) p++;
                if (p < end && (*p == '"' || *p == '\'')) {
                    char q = *p++;
                    av = p;
                    while (p < end && *p != q) p++;
                    av_len = (size_t)(p - av);
                    if (p < end) p++;
                } else {
                    av = p;
                    while (p < end && !isspace((unsigned char)*p) && *p != '>' && *p != '/') p++;
                    av_len = (size_t)(p - av);
                }
            }
            if (an_len > 0 && attr_count < MAX_TAG_ATTRS) {
                attrs[attr_count].name = an;
                attrs[attr_count].name_len = an_len;
                attrs[attr_count].val = av;
                attrs[attr_count].val_len = av_len;
                attr_count++;
            }
        }

        /* 状態プッシュ */
        svg_state_t cur = stack[sp];
        cur.emitted_begin_node = false;

        /* 属性スタイル適用 */
        for (size_t i = 0; i < attr_count; ++i) {
            if (streq_ci(attrs[i].name, attrs[i].name_len, "style")) {
                parse_inline_style(&cur, attrs[i].val, attrs[i].val_len);
            } else {
                apply_style_kv(&cur, attrs[i].name, attrs[i].name_len, attrs[i].val, attrs[i].val_len);
            }
        }

        const xml_attr_t *xf_attr = find_attr(attrs, attr_count, "transform");
        fmat2d_t local_xf = xf_attr ? parse_transform(xf_attr->val, xf_attr->val_len) : fmat_identity();
        const xml_attr_t *id_attr = find_attr(attrs, attr_count, "id");

        /* <svg> viewBox 出力 (解像度非依存フィット用) */
        if (streq_ci(tag_start, tag_len, "svg")) {
            const xml_attr_t *vb = find_attr(attrs, attr_count, "viewBox");
            float vx = 0, vy = 0, vw = 0, vh = 0;
            bool has_vb = false;
            if (vb) {
                const char *vp = vb->val;
                const char *ve = vb->val + vb->val_len;
                if (parse_float_token(&vp, ve, &vx) && parse_float_token(&vp, ve, &vy) &&
                    parse_float_token(&vp, ve, &vw) && parse_float_token(&vp, ve, &vh) &&
                    vw > 0.0f && vh > 0.0f) {
                    has_vb = true;
                }
            }
            if (!has_vb) {
                vw = attr_float(attrs, attr_count, "width", 0.0f);
                vh = attr_float(attrs, attr_count, "height", 0.0f);
                if (vw > 0.0f && vh > 0.0f) has_vb = true;
            }
            if (has_vb) {
                if (!emit_u8(ctx, IR_OP_SET_VIEWBOX) ||
                    !emit_q16(ctx, clamp_f_to_q16(vx)) ||
                    !emit_q16(ctx, clamp_f_to_q16(vy)) ||
                    !emit_q16(ctx, clamp_f_to_q16(vw)) ||
                    !emit_q16(ctx, clamp_f_to_q16(vh))) {
                    return false;
                }
            }
            if (!self_closing && sp + 1 < IR_MAX_PATH_DEPTH) {
                stack[++sp] = cur;
            }
            continue;
        }

        /* id が付いていれば動的ノード (IR_OP_BEGIN_NODE) を発行 */
        bool opened_dynamic_node = false;
        if (id_attr && id_attr->val_len > 0) {
            uint16_t nid = register_node_id(ctx, id_attr->val, id_attr->val_len);
            if (nid > 0) {
                fmat2d_t node_base = fmat_mul(cur.xform, local_xf);
                ir_matrix2d_t ir_m = fmat_to_ir(node_base);
                if (!emit_u8(ctx, IR_OP_BEGIN_NODE) ||
                    !emit_u16(ctx, nid) ||
                    !emit_bytes(ctx, &ir_m, sizeof(ir_m))) {
                    return false;
                }
                cur.node_id = nid;
                /* 動的ノード内はローカル座標で格納し、Renderer側で行列適用する */
                cur.xform = fmat_identity();
                cur.emitted_begin_node = true;
                opened_dynamic_node = true;
            }
        } else {
            /* 静的グループ・要素は親行列へ事前乗算 (公理2) */
            cur.xform = fmat_mul(cur.xform, local_xf);
        }

        /* コンテナタグ <g> */
        if (streq_ci(tag_start, tag_len, "g")) {
            if (self_closing) {
                if (opened_dynamic_node && !emit_u8(ctx, IR_OP_END_NODE)) return false;
            } else if (sp + 1 < IR_MAX_PATH_DEPTH) {
                stack[++sp] = cur;
            }
            continue;
        }

        /* 図形要素の正規化コンパイル */
        bool is_shape = false;
        const fmat2d_t *m = &cur.xform;
        float stroke_scale = fmat_avg_scale(m);
        if (stroke_scale < 1e-4f) stroke_scale = 1.0f;

        if (streq_ci(tag_start, tag_len, "rect")) {
            is_shape = true;
            float x = attr_float(attrs, attr_count, "x", 0.0f);
            float y = attr_float(attrs, attr_count, "y", 0.0f);
            float w = attr_float(attrs, attr_count, "width", 0.0f);
            float h = attr_float(attrs, attr_count, "height", 0.0f);
            float rx = attr_float(attrs, attr_count, "rx", 0.0f);
            float ry = attr_float(attrs, attr_count, "ry", 0.0f);
            if (rx > 0.0f && ry <= 0.0f) ry = rx;
            if (ry > 0.0f && rx <= 0.0f) rx = ry;
            if (rx > w * 0.5f) rx = w * 0.5f;
            if (ry > h * 0.5f) ry = h * 0.5f;

            if (w > 0.0f && h > 0.0f) {
                if (!emit_paint_state(ctx, &cur, stroke_scale)) return false;
                if (rx > 0.0f && ry > 0.0f) {
                    const float k = 0.5522847498f;
                    float kx = rx * k, ky = ry * k;
                    if (!emit_move_to(ctx, m, x + rx, y)) return false;
                    if (!emit_line_to(ctx, m, x + w - rx, y)) return false;
                    if (!emit_cubic_to(ctx, m, x + w - rx + kx, y, x + w, y + ry - ky, x + w, y + ry)) return false;
                    if (!emit_line_to(ctx, m, x + w, y + h - ry)) return false;
                    if (!emit_cubic_to(ctx, m, x + w, y + h - ry + ky, x + w - rx + kx, y + h, x + w - rx, y + h)) return false;
                    if (!emit_line_to(ctx, m, x + rx, y + h)) return false;
                    if (!emit_cubic_to(ctx, m, x + rx - kx, y + h, x, y + h - ry + ky, x, y + h - ry)) return false;
                    if (!emit_line_to(ctx, m, x, y + ry)) return false;
                    if (!emit_cubic_to(ctx, m, x, y + ry - ky, x + rx - kx, y, x + rx, y)) return false;
                } else {
                    if (!emit_move_to(ctx, m, x, y)) return false;
                    if (!emit_line_to(ctx, m, x + w, y)) return false;
                    if (!emit_line_to(ctx, m, x + w, y + h)) return false;
                    if (!emit_line_to(ctx, m, x, y + h)) return false;
                }
                if (!emit_u8(ctx, IR_OP_CLOSE_PATH) || !emit_u8(ctx, IR_OP_DRAW_PATH)) return false;
            }
        } else if (streq_ci(tag_start, tag_len, "circle") || streq_ci(tag_start, tag_len, "ellipse")) {
            is_shape = true;
            float cx_v = attr_float(attrs, attr_count, "cx", 0.0f);
            float cy_v = attr_float(attrs, attr_count, "cy", 0.0f);
            float rx, ry;
            if (streq_ci(tag_start, tag_len, "circle")) {
                rx = ry = attr_float(attrs, attr_count, "r", 0.0f);
            } else {
                rx = attr_float(attrs, attr_count, "rx", 0.0f);
                ry = attr_float(attrs, attr_count, "ry", 0.0f);
            }
            if (rx > 0.0f && ry > 0.0f) {
                const float k = 0.5522847498f;
                float kx = rx * k, ky = ry * k;
                if (!emit_paint_state(ctx, &cur, stroke_scale)) return false;
                if (!emit_move_to(ctx, m, cx_v + rx, cy_v)) return false;
                if (!emit_cubic_to(ctx, m, cx_v + rx, cy_v + ky, cx_v + kx, cy_v + ry, cx_v, cy_v + ry)) return false;
                if (!emit_cubic_to(ctx, m, cx_v - kx, cy_v + ry, cx_v - rx, cy_v + ky, cx_v - rx, cy_v)) return false;
                if (!emit_cubic_to(ctx, m, cx_v - rx, cy_v - ky, cx_v - kx, cy_v - ry, cx_v, cy_v - ry)) return false;
                if (!emit_cubic_to(ctx, m, cx_v + kx, cy_v - ry, cx_v + rx, cy_v - ky, cx_v + rx, cy_v)) return false;
                if (!emit_u8(ctx, IR_OP_CLOSE_PATH) || !emit_u8(ctx, IR_OP_DRAW_PATH)) return false;
            }
        } else if (streq_ci(tag_start, tag_len, "line")) {
            is_shape = true;
            float x1 = attr_float(attrs, attr_count, "x1", 0.0f);
            float y1 = attr_float(attrs, attr_count, "y1", 0.0f);
            float x2 = attr_float(attrs, attr_count, "x2", 0.0f);
            float y2 = attr_float(attrs, attr_count, "y2", 0.0f);
            cur.has_fill = false;
            if (!emit_paint_state(ctx, &cur, stroke_scale)) return false;
            if (!emit_move_to(ctx, m, x1, y1) || !emit_line_to(ctx, m, x2, y2)) return false;
            if (!emit_u8(ctx, IR_OP_DRAW_PATH)) return false;
        } else if (streq_ci(tag_start, tag_len, "polygon") || streq_ci(tag_start, tag_len, "polyline")) {
            is_shape = true;
            bool close_it = streq_ci(tag_start, tag_len, "polygon");
            const xml_attr_t *pts = find_attr(attrs, attr_count, "points");
            if (pts && pts->val_len > 0) {
                if (!emit_paint_state(ctx, &cur, stroke_scale)) return false;
                const char *pp = pts->val;
                const char *pe = pts->val + pts->val_len;
                float px, py;
                bool first = true;
                while (parse_float_token(&pp, pe, &px) && parse_float_token(&pp, pe, &py)) {
                    if (first) {
                        if (!emit_move_to(ctx, m, px, py)) return false;
                        first = false;
                    } else {
                        if (!emit_line_to(ctx, m, px, py)) return false;
                    }
                }
                if (!first) {
                    if (close_it && !emit_u8(ctx, IR_OP_CLOSE_PATH)) return false;
                    if (!emit_u8(ctx, IR_OP_DRAW_PATH)) return false;
                }
            }
        } else if (streq_ci(tag_start, tag_len, "path")) {
            is_shape = true;
            const xml_attr_t *d_attr = find_attr(attrs, attr_count, "d");
            if (d_attr && d_attr->val_len > 0) {
                if (!emit_paint_state(ctx, &cur, stroke_scale)) return false;
                if (!compile_path_d(ctx, m, d_attr->val, d_attr->val_len)) return false;
                if (!emit_u8(ctx, IR_OP_DRAW_PATH)) return false;
            }
        }

        if (is_shape) {
            if (opened_dynamic_node) {
                if (!emit_u8(ctx, IR_OP_END_NODE)) return false;
            }
            if (!self_closing && sp + 1 < IR_MAX_PATH_DEPTH) {
                cur.emitted_begin_node = false;
                stack[++sp] = cur;
            }
        } else if (!self_closing && sp + 1 < IR_MAX_PATH_DEPTH) {
            /* 未知タグもツリー整合のためプッシュ */
            stack[++sp] = cur;
        } else if (self_closing && opened_dynamic_node) {
            if (!emit_u8(ctx, IR_OP_END_NODE)) return false;
        }
    }

    /* 未閉じの動的ノードがあれば安全に閉じる */
    while (sp > 0) {
        if (stack[sp].emitted_begin_node) {
            if (!emit_u8(ctx, IR_OP_END_NODE)) return false;
        }
        sp--;
    }

    return ctx->out_len > 0;
}

bool svg_interpreter_compile_sample_scene(svg_interpreter_ctx_t *ctx, uint16_t target_node_id) {
    if (!ctx) return false;
    ctx->out_len = 0;

    ir_matrix2d_t identity = {
        .a = Q16_16_ONE, .b = 0,
        .c = 0, .d = Q16_16_ONE,
        .tx = 0, .ty = 0
    };

    if (!emit_u8(ctx, IR_OP_BEGIN_NODE)) return false;
    if (!emit_u16(ctx, target_node_id)) return false;
    if (!emit_bytes(ctx, &identity, sizeof(identity))) return false;

    if (!emit_u8(ctx, IR_OP_SET_FILL)) return false;
    if (!emit_u32(ctx, 0xFF0000FFu)) return false;
    if (!emit_u8(ctx, IR_FILL_NONZERO)) return false;

    if (!emit_u8(ctx, IR_OP_SET_STROKE)) return false;
    if (!emit_u32(ctx, 0u)) return false;
    if (!emit_q16(ctx, 0)) return false;

    if (!emit_u8(ctx, IR_OP_MOVE_TO)) return false;
    if (!emit_q16(ctx, FLOAT_TO_Q16_16(10.0f))) return false;
    if (!emit_q16(ctx, FLOAT_TO_Q16_16(10.0f))) return false;

    if (!emit_u8(ctx, IR_OP_LINE_TO)) return false;
    if (!emit_q16(ctx, FLOAT_TO_Q16_16(50.0f))) return false;
    if (!emit_q16(ctx, FLOAT_TO_Q16_16(10.0f))) return false;

    if (!emit_u8(ctx, IR_OP_LINE_TO)) return false;
    if (!emit_q16(ctx, FLOAT_TO_Q16_16(50.0f))) return false;
    if (!emit_q16(ctx, FLOAT_TO_Q16_16(50.0f))) return false;

    if (!emit_u8(ctx, IR_OP_LINE_TO)) return false;
    if (!emit_q16(ctx, FLOAT_TO_Q16_16(10.0f))) return false;
    if (!emit_q16(ctx, FLOAT_TO_Q16_16(50.0f))) return false;

    if (!emit_u8(ctx, IR_OP_CLOSE_PATH)) return false;
    if (!emit_u8(ctx, IR_OP_DRAW_PATH)) return false;
    if (!emit_u8(ctx, IR_OP_END_NODE)) return false;

    return true;
}

size_t svg_interpreter_build_scene_packet(
    uint8_t *out_buf,
    size_t out_cap,
    const uint8_t *ir_data,
    size_t ir_len
) {
    return ir_packet_pack(out_buf, out_cap, IR_PKT_SCENE_FULL, 0u, ir_data, ir_len);
}

size_t svg_interpreter_build_node_xform_packet(
    uint8_t *out_buf,
    size_t out_cap,
    uint16_t node_id,
    const ir_matrix2d_t *xform
) {
    if (!xform) return 0;
    ir_node_xform_payload_t payload;
    payload.node_id = node_id;
    payload.reserved = 0;
    payload.transform = *xform;
    return ir_packet_pack(out_buf, out_cap, IR_PKT_NODE_XFORM, 0u, (const uint8_t *)&payload, sizeof(payload));
}

size_t svg_interpreter_build_node_style_packet(
    uint8_t *out_buf,
    size_t out_cap,
    uint16_t node_id,
    uint16_t style_mask,
    uint32_t fill_rgba,
    uint32_t stroke_rgba,
    q16_16_t stroke_width
) {
    ir_node_style_payload_t payload;
    payload.node_id = node_id;
    payload.mask = style_mask;
    payload.fill_rgba = fill_rgba;
    payload.stroke_rgba = stroke_rgba;
    payload.stroke_width = stroke_width;
    return ir_packet_pack(out_buf, out_cap, IR_PKT_NODE_STYLE, 0u, (const uint8_t *)&payload, sizeof(payload));
}

size_t svg_interpreter_build_frame_commit_packet(
    uint8_t *out_buf,
    size_t out_cap
) {
    return ir_packet_pack(out_buf, out_cap, IR_PKT_FRAME_COMMIT, 0u, NULL, 0u);
}
