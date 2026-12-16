#include "interpreter.h"
#include <string.h>
#include <math.h>
#include <ctype.h>

#if defined(__GNUC__) || defined(__clang__)
#define SVG_NOINLINE __attribute__((noinline))
#else
#define SVG_NOINLINE
#endif
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * 低レベルバイナリ出力ヘルパ
 * ========================================================================= */
static bool emit_bytes(svg_interpreter_ctx_t *ctx, const void *data, size_t len) {
    if (!ctx || !ctx->out_buf) return false;
    if (ctx->out_len + len > ctx->out_cap) {
        ctx->last_error = SVG_ERR_IR_OVERFLOW;
        return false;
    }
    memcpy(ctx->out_buf + ctx->out_len, data, len);
    ctx->out_len += len;
    return true;
}

static bool emit_u8(svg_interpreter_ctx_t *ctx, uint8_t v)  { return emit_bytes(ctx, &v, sizeof(v)); }
static bool emit_u16(svg_interpreter_ctx_t *ctx, uint16_t v){ return emit_bytes(ctx, &v, sizeof(v)); }
static bool emit_i16(svg_interpreter_ctx_t *ctx, int16_t v) { return emit_bytes(ctx, &v, sizeof(v)); }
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

/* out ← a · b */
static SVG_NOINLINE void fmat_mul_to(fmat2d_t *out, const fmat2d_t *a, const fmat2d_t *b) {
    *out = fmat_mul(*a, *b);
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
 * 高速スキャナ & 文字分類 LUT (ゼロヒープ / ロケール非依存 / memchr + BMH)
 * ========================================================================= */
#define CC_WS    0x01u /* space, \t, \n, \r, \v, \f */
#define CC_COMMA 0x02u /* ',' */
#define CC_DIGIT 0x04u /* '0'..'9' */
#define CC_ALPHA 0x08u /* 'A'..'Z', 'a'..'z' */
#define CC_TEND  0x10u /* '>', '/' */
#define CC_EQ    0x20u /* '=' */

static const uint8_t k_cc[256] = {
    [' ']  = CC_WS, ['\t'] = CC_WS, ['\n'] = CC_WS,
    ['\r'] = CC_WS, ['\v'] = CC_WS, ['\f'] = CC_WS,
    [',']  = CC_COMMA,
    ['>']  = CC_TEND, ['/'] = CC_TEND,
    ['=']  = CC_EQ,
    ['0'] = CC_DIGIT, ['1'] = CC_DIGIT, ['2'] = CC_DIGIT, ['3'] = CC_DIGIT, ['4'] = CC_DIGIT,
    ['5'] = CC_DIGIT, ['6'] = CC_DIGIT, ['7'] = CC_DIGIT, ['8'] = CC_DIGIT, ['9'] = CC_DIGIT,
    ['A'] = CC_ALPHA, ['B'] = CC_ALPHA, ['C'] = CC_ALPHA, ['D'] = CC_ALPHA, ['E'] = CC_ALPHA,
    ['F'] = CC_ALPHA, ['G'] = CC_ALPHA, ['H'] = CC_ALPHA, ['I'] = CC_ALPHA, ['J'] = CC_ALPHA,
    ['K'] = CC_ALPHA, ['L'] = CC_ALPHA, ['M'] = CC_ALPHA, ['N'] = CC_ALPHA, ['O'] = CC_ALPHA,
    ['P'] = CC_ALPHA, ['Q'] = CC_ALPHA, ['R'] = CC_ALPHA, ['S'] = CC_ALPHA, ['T'] = CC_ALPHA,
    ['U'] = CC_ALPHA, ['V'] = CC_ALPHA, ['W'] = CC_ALPHA, ['X'] = CC_ALPHA, ['Y'] = CC_ALPHA,
    ['Z'] = CC_ALPHA,
    ['a'] = CC_ALPHA, ['b'] = CC_ALPHA, ['c'] = CC_ALPHA, ['d'] = CC_ALPHA, ['e'] = CC_ALPHA,
    ['f'] = CC_ALPHA, ['g'] = CC_ALPHA, ['h'] = CC_ALPHA, ['i'] = CC_ALPHA, ['j'] = CC_ALPHA,
    ['k'] = CC_ALPHA, ['l'] = CC_ALPHA, ['m'] = CC_ALPHA, ['n'] = CC_ALPHA, ['o'] = CC_ALPHA,
    ['p'] = CC_ALPHA, ['q'] = CC_ALPHA, ['r'] = CC_ALPHA, ['s'] = CC_ALPHA, ['t'] = CC_ALPHA,
    ['u'] = CC_ALPHA, ['v'] = CC_ALPHA, ['w'] = CC_ALPHA, ['x'] = CC_ALPHA, ['y'] = CC_ALPHA,
    ['z'] = CC_ALPHA
};

static inline bool cc_is_ws(char c)       { return (k_cc[(unsigned char)c] & CC_WS) != 0u; }
static inline bool cc_is_ws_comma(char c) { return (k_cc[(unsigned char)c] & (CC_WS | CC_COMMA)) != 0u; }
static inline bool cc_is_digit(char c)    { return (k_cc[(unsigned char)c] & CC_DIGIT) != 0u; }
static inline bool cc_is_alpha(char c)    { return (k_cc[(unsigned char)c] & CC_ALPHA) != 0u; }
static inline bool cc_is_tag_end(char c)  { return (k_cc[(unsigned char)c] & (CC_WS | CC_TEND)) != 0u; }
static inline bool cc_is_attr_end(char c) { return (k_cc[(unsigned char)c] & (CC_WS | CC_TEND | CC_EQ)) != 0u; }

static inline unsigned char ascii_lower(unsigned char c) {
    return (c >= 'A' && c <= 'Z') ? (unsigned char)(c + 32u) : c;
}

static inline const char *scan_char(const char *p, const char *end, char c) {
    if (p >= end) return end;
    const void *hit = memchr(p, (unsigned char)c, (size_t)(end - p));
    return hit ? (const char *)hit : end;
}

static const char *scan_comment_end(const char *p, const char *end) {
    const char *q = p + 2;
    while (q < end) {
        q = scan_char(q, end, '>');
        if (q >= end) return end;
        if (q[-2] == '-' && q[-1] == '-') return q + 1;
        q++;
    }
    return end;
}

/* Boyer-Moore-Horspool (case-insensitive) for "radient" (len=7) to bypass Pass 1 on gradient-free SVGs. */
static bool has_gradient_keyword(const char *s, size_t len) {
    static const char pat[7] = { 'r', 'a', 'd', 'i', 'e', 'n', 't' };
    static const uint8_t shift_tbl[256] = {
        ['r'] = 6, ['R'] = 6,
        ['a'] = 5, ['A'] = 5,
        ['d'] = 4, ['D'] = 4,
        ['i'] = 3, ['I'] = 3,
        ['e'] = 2, ['E'] = 2,
        ['n'] = 1, ['N'] = 1
    };
    if (len < 7u) return false;
    size_t i = 0u;
    size_t limit = len - 7u;
    while (i <= limit) {
        unsigned char last = (unsigned char)s[i + 6u];
        if (ascii_lower(last) == (unsigned char)'t') {
            bool match = true;
            for (int k = 5; k >= 0; --k) {
                if (ascii_lower((unsigned char)s[i + (size_t)k]) != (unsigned char)pat[k]) {
                    match = false;
                    break;
                }
            }
            if (match) return true;
        }
        uint8_t step = shift_tbl[last];
        i += (step != 0u) ? (size_t)step : 7u;
    }
    return false;
}

/* Skip tag body to closing '>' while respecting quoted attributes (without populating xml_attr_t[]). */
static const char *skip_tag_body(const char *p, const char *end) {
    while (p < end) {
        char c = *p;
        if (c == '>') return p + 1;
        if (c == '"' || c == '\'') {
            p = scan_char(p + 1, end, c);
            if (p < end) p++;
        } else {
            p++;
        }
    }
    return end;
}

/* =========================================================================
 * 文字列 / 数値 / 色 / transform パーサ
 * ========================================================================= */
static inline bool streq_ci_n(const char *a, size_t a_len, const char *b, size_t b_len) {
    if (a_len != b_len) return false;
    for (size_t i = 0; i < a_len; ++i) {
        if (ascii_lower((unsigned char)a[i]) != ascii_lower((unsigned char)b[i])) return false;
    }
    return true;
}

static bool streq_ci(const char *a, size_t a_len, const char *b) {
    return streq_ci_n(a, a_len, b, strlen(b));
}

#define STREQ_CI_LIT(a, a_len, lit) streq_ci_n((a), (a_len), (lit), sizeof(lit) - 1u)

static inline void skip_ws_comma(const char **p, const char *end) {
    const char *s = *p;
    while (s < end && cc_is_ws_comma(*s)) s++;
    *p = s;
}

static const float k_pow10_neg[19] = {
    1e0f,  1e-1f, 1e-2f, 1e-3f, 1e-4f, 1e-5f, 1e-6f, 1e-7f, 1e-8f, 1e-9f,
    1e-10f, 1e-11f, 1e-12f, 1e-13f, 1e-14f, 1e-15f, 1e-16f, 1e-17f, 1e-18f
};

/* 整数アキュムレータ版 float パーサ (Xtensa LX7 でのソフト double 演算を排除) */
static bool parse_float_token(const char **p, const char *end, float *out) {
    const char *s = *p;
    while (s < end && cc_is_ws_comma(*s)) s++;
    if (s >= end) { *p = s; return false; }

    bool neg = false;
    if (*s == '+' || *s == '-') {
        neg = (*s == '-');
        s++;
    }

    bool has_digits = false;
    uint32_t m32 = 0u;
    uint64_t m64 = 0u;
    bool use64 = false;
    int sig_digits = 0;
    int exp10 = 0;

    while (s < end && cc_is_digit(*s)) {
        uint32_t d = (uint32_t)(*s - '0');
        if (sig_digits < 9) {
            m32 = m32 * 10u + d;
            if (m32 != 0u) sig_digits++;
        } else if (sig_digits < 18) {
            if (!use64) { m64 = (uint64_t)m32; use64 = true; }
            m64 = m64 * 10u + d;
            sig_digits++;
        } else {
            exp10++;
        }
        s++;
        has_digits = true;
    }

    if (s < end && *s == '.') {
        s++;
        while (s < end && cc_is_digit(*s)) {
            uint32_t d = (uint32_t)(*s - '0');
            if (sig_digits < 9) {
                m32 = m32 * 10u + d;
                if (m32 != 0u) sig_digits++;
                exp10--;
            } else if (sig_digits < 18) {
                if (!use64) { m64 = (uint64_t)m32; use64 = true; }
                m64 = m64 * 10u + d;
                sig_digits++;
                exp10--;
            }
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
        while (es < end && cc_is_digit(*es)) {
            if (exp_val < 1000) exp_val = exp_val * 10 + (*es - '0');
            es++;
            has_exp = true;
        }
        if (has_exp) {
            exp10 += eneg ? -exp_val : exp_val;
            s = es;
        }
    }

    if (s + 1 < end && s[0] == 'p' && s[1] == 'x') {
        s += 2;
    }

    float val = use64 ? (float)m64 : (float)m32;
    if (exp10 < 0 && exp10 >= -18) {
        val *= k_pow10_neg[-exp10];
    } else if (exp10 != 0) {
        val *= powf(10.0f, (float)exp10);
    }

    *p = s;
    *out = neg ? -val : val;
    return true;
}

#define SVG_DEFAULT_FONT_SIZE 16.0f

/* 長さの単位を読み進めて px への倍率を返す。単位がなければ 1 (何も読まない) */
static float take_length_unit(const char **p, const char *end, float em_size) {
    static const struct { char name[4]; float px; } k_units[] = {
        { "rem", 16.0f }, { "px", 1.0f }, { "pt", 4.0f / 3.0f }, { "pc", 16.0f },
        { "mm", 96.0f / 25.4f }, { "cm", 96.0f / 2.54f }, { "in", 96.0f }
    };
    const char *s = *p;
    size_t len = 0u;
    while (s + len < end && cc_is_alpha(s[len])) len++;
    if (len == 0u) return 1.0f;
    float scale = 0.0f;
    if (STREQ_CI_LIT(s, len, "em"))      scale = em_size;
    else if (STREQ_CI_LIT(s, len, "ex")) scale = em_size * 0.5f;
    for (size_t i = 0; scale == 0.0f && i < sizeof(k_units) / sizeof(k_units[0]); ++i) {
        if (streq_ci(s, len, k_units[i].name)) scale = k_units[i].px;
    }
    if (scale == 0.0f) return 1.0f;
    *p = s + len;
    return scale;
}

static bool parse_length_em(const char **p, const char *end, float ref_size, float em_size, float *out) {
    float v = 0.0f;
    if (!parse_float_token(p, end, &v)) return false;
    if (*p < end && **p == '%') {
        (*p)++;
        if (ref_size > 0.0f) {
            v = v * 0.01f * ref_size;
        }
    } else {
        v *= take_length_unit(p, end, em_size);
    }
    *out = v;
    return true;
}

static bool parse_length_token(const char **p, const char *end, float ref_size, float *out) {
    return parse_length_em(p, end, ref_size, SVG_DEFAULT_FONT_SIZE, out);
}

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

/* CSS Color Module の名前付きの色 148 個すべて */
static const named_color_t k_named_colors[] = {
    { "aliceblue",            0xF0F8FFFFu },
    { "antiquewhite",         0xFAEBD7FFu },
    { "aqua",                 0x00FFFFFFu },
    { "aquamarine",           0x7FFFD4FFu },
    { "azure",                0xF0FFFFFFu },
    { "beige",                0xF5F5DCFFu },
    { "bisque",               0xFFE4C4FFu },
    { "black",                0x000000FFu },
    { "blanchedalmond",       0xFFEBCDFFu },
    { "blue",                 0x0000FFFFu },
    { "blueviolet",           0x8A2BE2FFu },
    { "brown",                0xA52A2AFFu },
    { "burlywood",            0xDEB887FFu },
    { "cadetblue",            0x5F9EA0FFu },
    { "chartreuse",           0x7FFF00FFu },
    { "chocolate",            0xD2691EFFu },
    { "coral",                0xFF7F50FFu },
    { "cornflowerblue",       0x6495EDFFu },
    { "cornsilk",             0xFFF8DCFFu },
    { "crimson",              0xDC143CFFu },
    { "cyan",                 0x00FFFFFFu },
    { "darkblue",             0x00008BFFu },
    { "darkcyan",             0x008B8BFFu },
    { "darkgoldenrod",        0xB8860BFFu },
    { "darkgray",             0xA9A9A9FFu },
    { "darkgreen",            0x006400FFu },
    { "darkgrey",             0xA9A9A9FFu },
    { "darkkhaki",            0xBDB76BFFu },
    { "darkmagenta",          0x8B008BFFu },
    { "darkolivegreen",       0x556B2FFFu },
    { "darkorange",           0xFF8C00FFu },
    { "darkorchid",           0x9932CCFFu },
    { "darkred",              0x8B0000FFu },
    { "darksalmon",           0xE9967AFFu },
    { "darkseagreen",         0x8FBC8FFFu },
    { "darkslateblue",        0x483D8BFFu },
    { "darkslategray",        0x2F4F4FFFu },
    { "darkslategrey",        0x2F4F4FFFu },
    { "darkturquoise",        0x00CED1FFu },
    { "darkviolet",           0x9400D3FFu },
    { "deeppink",             0xFF1493FFu },
    { "deepskyblue",          0x00BFFFFFu },
    { "dimgray",              0x696969FFu },
    { "dimgrey",              0x696969FFu },
    { "dodgerblue",           0x1E90FFFFu },
    { "firebrick",            0xB22222FFu },
    { "floralwhite",          0xFFFAF0FFu },
    { "forestgreen",          0x228B22FFu },
    { "fuchsia",              0xFF00FFFFu },
    { "gainsboro",            0xDCDCDCFFu },
    { "ghostwhite",           0xF8F8FFFFu },
    { "gold",                 0xFFD700FFu },
    { "goldenrod",            0xDAA520FFu },
    { "gray",                 0x808080FFu },
    { "green",                0x008000FFu },
    { "greenyellow",          0xADFF2FFFu },
    { "grey",                 0x808080FFu },
    { "honeydew",             0xF0FFF0FFu },
    { "hotpink",              0xFF69B4FFu },
    { "indianred",            0xCD5C5CFFu },
    { "indigo",               0x4B0082FFu },
    { "ivory",                0xFFFFF0FFu },
    { "khaki",                0xF0E68CFFu },
    { "lavender",             0xE6E6FAFFu },
    { "lavenderblush",        0xFFF0F5FFu },
    { "lawngreen",            0x7CFC00FFu },
    { "lemonchiffon",         0xFFFACDFFu },
    { "lightblue",            0xADD8E6FFu },
    { "lightcoral",           0xF08080FFu },
    { "lightcyan",            0xE0FFFFFFu },
    { "lightgoldenrodyellow", 0xFAFAD2FFu },
    { "lightgray",            0xD3D3D3FFu },
    { "lightgreen",           0x90EE90FFu },
    { "lightgrey",            0xD3D3D3FFu },
    { "lightpink",            0xFFB6C1FFu },
    { "lightsalmon",          0xFFA07AFFu },
    { "lightseagreen",        0x20B2AAFFu },
    { "lightskyblue",         0x87CEFAFFu },
    { "lightslategray",       0x778899FFu },
    { "lightslategrey",       0x778899FFu },
    { "lightsteelblue",       0xB0C4DEFFu },
    { "lightyellow",          0xFFFFE0FFu },
    { "lime",                 0x00FF00FFu },
    { "limegreen",            0x32CD32FFu },
    { "linen",                0xFAF0E6FFu },
    { "magenta",              0xFF00FFFFu },
    { "maroon",               0x800000FFu },
    { "mediumaquamarine",     0x66CDAAFFu },
    { "mediumblue",           0x0000CDFFu },
    { "mediumorchid",         0xBA55D3FFu },
    { "mediumpurple",         0x9370DBFFu },
    { "mediumseagreen",       0x3CB371FFu },
    { "mediumslateblue",      0x7B68EEFFu },
    { "mediumspringgreen",    0x00FA9AFFu },
    { "mediumturquoise",      0x48D1CCFFu },
    { "mediumvioletred",      0xC71585FFu },
    { "midnightblue",         0x191970FFu },
    { "mintcream",            0xF5FFFAFFu },
    { "mistyrose",            0xFFE4E1FFu },
    { "moccasin",             0xFFE4B5FFu },
    { "navajowhite",          0xFFDEADFFu },
    { "navy",                 0x000080FFu },
    { "oldlace",              0xFDF5E6FFu },
    { "olive",                0x808000FFu },
    { "olivedrab",            0x6B8E23FFu },
    { "orange",               0xFFA500FFu },
    { "orangered",            0xFF4500FFu },
    { "orchid",               0xDA70D6FFu },
    { "palegoldenrod",        0xEEE8AAFFu },
    { "palegreen",            0x98FB98FFu },
    { "paleturquoise",        0xAFEEEEFFu },
    { "palevioletred",        0xDB7093FFu },
    { "papayawhip",           0xFFEFD5FFu },
    { "peachpuff",            0xFFDAB9FFu },
    { "peru",                 0xCD853FFFu },
    { "pink",                 0xFFC0CBFFu },
    { "plum",                 0xDDA0DDFFu },
    { "powderblue",           0xB0E0E6FFu },
    { "purple",               0x800080FFu },
    { "rebeccapurple",        0x663399FFu },
    { "red",                  0xFF0000FFu },
    { "rosybrown",            0xBC8F8FFFu },
    { "royalblue",            0x4169E1FFu },
    { "saddlebrown",          0x8B4513FFu },
    { "salmon",               0xFA8072FFu },
    { "sandybrown",           0xF4A460FFu },
    { "seagreen",             0x2E8B57FFu },
    { "seashell",             0xFFF5EEFFu },
    { "sienna",               0xA0522DFFu },
    { "silver",               0xC0C0C0FFu },
    { "skyblue",              0x87CEEBFFu },
    { "slateblue",            0x6A5ACDFFu },
    { "slategray",            0x708090FFu },
    { "slategrey",            0x708090FFu },
    { "snow",                 0xFFFAFAFFu },
    { "springgreen",          0x00FF7FFFu },
    { "steelblue",            0x4682B4FFu },
    { "tan",                  0xD2B48CFFu },
    { "teal",                 0x008080FFu },
    { "thistle",              0xD8BFD8FFu },
    { "tomato",               0xFF6347FFu },
    { "turquoise",            0x40E0D0FFu },
    { "violet",               0xEE82EEFFu },
    { "wheat",                0xF5DEB3FFu },
    { "white",                0xFFFFFFFFu },
    { "whitesmoke",           0xF5F5F5FFu },
    { "yellow",               0xFFFF00FFu },
    { "yellowgreen",          0x9ACD32FFu }
};

/* Issue #3: グラデーション定義テーブル (事前走査で収集し url(#id) を代表色へ解決)
 * CoreS3 等のスタック制約対応: id / href / gradientTransform は入力 XML へのゼロコピー参照とし、
 * フラグをビットマスクへ圧縮、線形/放射パラメータを共用配列化してフレーム消費を最小化する。 */
#define SVG_MAX_GRADIENTS 24u

enum {
    GRAD_F_HAS_COLOR  = (1u << 0),
    GRAD_F_IS_LINEAR  = (1u << 1),
    GRAD_F_USER_SPACE = (1u << 2),
    GRAD_F_HAS_UNITS  = (1u << 3),
    GRAD_F_HAS_SPREAD = (1u << 4),
    GRAD_F_HAS_XFORM  = (1u << 5),
    GRAD_F_HAS_C0     = (1u << 6),  /* x1 / cx */
    GRAD_F_HAS_C1     = (1u << 7),  /* y1 / cy */
    GRAD_F_HAS_C2     = (1u << 8),  /* x2 / r  */
    GRAD_F_HAS_C3     = (1u << 9),  /* y2 / fx */
    GRAD_F_HAS_C4     = (1u << 10), /* -- / fy */
    GRAD_F_LINEAR_RGB = (1u << 11)  /* color-interpolation="linearRGB" */
};

typedef struct {
    const char *id;
    const char *href;
    const char *xform_str;
    uint32_t    rgba;
    float       c[5]; /* linear: [x1, y1, x2, y2], radial: [cx, cy, r, fx, fy] */
    uint32_t    stop_rgba[IR_MAX_GRAD_STOPS];
    uint16_t    stop_off[IR_MAX_GRAD_STOPS]; /* 0..65535 -> Q0.16 (65535 == 1.0) */
    uint16_t    id_len;
    uint16_t    href_len;
    uint16_t    xform_len;
    uint16_t    flags;
    uint8_t     spread_method;
    uint8_t     stop_count;
} svg_grad_entry_t;

typedef struct {
    svg_grad_entry_t entries[SVG_MAX_GRADIENTS];
    uint16_t         count;
} svg_grad_table_t;

static bool parse_solid_color(const char *s, size_t len, uint32_t *out_rgba, bool *out_is_none) {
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

    if ((len > 4 && STREQ_CI_LIT(s, 4, "rgb(")) || (len > 5 && STREQ_CI_LIT(s, 5, "rgba("))) {
        const char *end = s + len;
        const char *p = scan_char(s, end, '(');
        if (p >= end) return false;
        p++;
        float r = 0, g = 0, b = 0, a = 1.0f;
        if (!parse_float_token(&p, end, &r)) return false;
        if (p < end && *p == '%') { r *= 2.55f; p++; }
        if (!parse_float_token(&p, end, &g)) return false;
        if (p < end && *p == '%') { g *= 2.55f; p++; }
        if (!parse_float_token(&p, end, &b)) return false;
        if (p < end && *p == '%') { b *= 2.55f; p++; }
        while (p < end && (cc_is_ws_comma(*p) || *p == '/')) p++;
        if (parse_float_token(&p, end, &a)) {
            if (p < end && *p == '%') { a *= 0.01f; p++; }
        } else {
            a = 1.0f;
        }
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

    if ((len > 4 && STREQ_CI_LIT(s, 4, "hsl(")) || (len > 5 && STREQ_CI_LIT(s, 5, "hsla("))) {
        const char *end = s + len;
        const char *p = scan_char(s, end, '(');
        if (p >= end) return false;
        p++;
        float h = 0.0f, sat = 0.0f, lit = 0.0f, a = 1.0f;
        if (!parse_float_token(&p, end, &h)) return false;
        if (p + 3 <= end && STREQ_CI_LIT(p, 3, "deg")) p += 3;
        if (!parse_float_token(&p, end, &sat)) return false;
        if (p >= end || *p != '%') return false;
        p++;
        if (!parse_float_token(&p, end, &lit)) return false;
        if (p >= end || *p != '%') return false;
        p++;
        while (p < end && (cc_is_ws_comma(*p) || *p == '/')) p++;
        if (p < end && *p != ')') {
            if (!parse_float_token(&p, end, &a)) return false;
            if (p < end && *p == '%') { a *= 0.01f; p++; }
        }
        while (p < end && cc_is_ws(*p)) p++;
        if (p >= end || *p != ')') return false;

        h = fmodf(h, 360.0f);
        if (h < 0.0f) h += 360.0f;
        if (sat < 0.0f) sat = 0.0f;
        if (sat > 100.0f) sat = 100.0f;
        if (lit < 0.0f) lit = 0.0f;
        if (lit > 100.0f) lit = 100.0f;
        if (a < 0.0f) a = 0.0f;
        if (a > 1.0f) a = 1.0f;

        float sf = sat * 0.01f;
        float lf = lit * 0.01f;
        float c = (1.0f - fabsf(2.0f * lf - 1.0f)) * sf;
        float hp = h / 60.0f;
        float x = c * (1.0f - fabsf(fmodf(hp, 2.0f) - 1.0f));
        float m = lf - c * 0.5f;
        float r1 = 0.0f, g1 = 0.0f, b1 = 0.0f;
        if (hp < 1.0f)      { r1 = c; g1 = x; b1 = 0.0f; }
        else if (hp < 2.0f) { r1 = x; g1 = c; b1 = 0.0f; }
        else if (hp < 3.0f) { r1 = 0.0f; g1 = c; b1 = x; }
        else if (hp < 4.0f) { r1 = 0.0f; g1 = x; b1 = c; }
        else if (hp < 5.0f) { r1 = x; g1 = 0.0f; b1 = c; }
        else                { r1 = c; g1 = 0.0f; b1 = x; }

        uint32_t ri = (uint32_t)((r1 + m) * 255.0f + 0.5f);
        uint32_t gi = (uint32_t)((g1 + m) * 255.0f + 0.5f);
        uint32_t bi = (uint32_t)((b1 + m) * 255.0f + 0.5f);
        uint32_t ai = (uint32_t)(a * 255.0f + 0.5f);
        if (ri > 255u) ri = 255u;
        if (gi > 255u) gi = 255u;
        if (bi > 255u) bi = 255u;
        if (ai > 255u) ai = 255u;
        *out_rgba = (ri << 24) | (gi << 16) | (bi << 8) | ai;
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

static bool parse_paint_ex(
    const char *s,
    size_t len,
    const svg_grad_table_t *grads,
    uint32_t *out_rgba,
    bool *out_is_none,
    int8_t *out_grad_idx
) {
    if (out_grad_idx) *out_grad_idx = -1;
    while (len > 0 && isspace((unsigned char)*s)) { s++; len--; }
    while (len > 0 && isspace((unsigned char)s[len - 1])) { len--; }
    if (len == 0) return false;

    /* url(#id) [fallback] 構文の解決 (Issue #3 / #21) */
    if (len > 4 && (s[0] == 'u' || s[0] == 'U') && (s[1] == 'r' || s[1] == 'R') &&
        (s[2] == 'l' || s[2] == 'L') && s[3] == '(') {
        const char *end = s + len;
        const char *rp = s + 4;
        while (rp < end && *rp != ')') rp++;
        if (rp < end) {
            const char *id_s = s + 4;
            const char *id_e = rp;
            while (id_s < id_e && (isspace((unsigned char)*id_s) || *id_s == '\'' || *id_s == '"')) id_s++;
            while (id_e > id_s && (isspace((unsigned char)id_e[-1]) || id_e[-1] == '\'' || id_e[-1] == '"')) id_e--;
            if (id_s < id_e && *id_s == '#') id_s++;
            size_t id_len = (size_t)(id_e - id_s);

            if (grads && id_len > 0) {
                for (size_t i = 0; i < grads->count; ++i) {
                    if ((grads->entries[i].flags & GRAD_F_HAS_COLOR) != 0u &&
                        grads->entries[i].id_len == id_len &&
                        memcmp(grads->entries[i].id, id_s, id_len) == 0) {
                        *out_rgba = grads->entries[i].rgba;
                        *out_is_none = false;
                        if (out_grad_idx && grads->entries[i].stop_count >= 2u) {
                            *out_grad_idx = (int8_t)i;
                        }
                        return true;
                    }
                }
            }
            const char *fb = rp + 1;
            while (fb < end && isspace((unsigned char)*fb)) fb++;
            if (fb < end) {
                return parse_solid_color(fb, (size_t)(end - fb), out_rgba, out_is_none);
            }
            return false;
        }
    }

    return parse_solid_color(s, len, out_rgba, out_is_none);
}

static bool parse_paint(
    const char *s,
    size_t len,
    const svg_grad_table_t *grads,
    uint32_t *out_rgba,
    bool *out_is_none
) {
    return parse_paint_ex(s, len, grads, out_rgba, out_is_none, NULL);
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
        const char *arg_end = scan_char(p, end, ')');

        float v[6] = {0};
        int n = 0;
        const char *ap = p;
        /* CSS の書き方 (px・deg・rad・turn) も受け取る */
        while (n < 6 && parse_float_token(&ap, arg_end, &v[n])) {
            const char *us = ap;
            while (ap < arg_end && cc_is_alpha(*ap)) ap++;
            size_t ulen = (size_t)(ap - us);
            if (STREQ_CI_LIT(us, ulen, "rad"))       v[n] *= (float)(180.0 / M_PI);
            else if (STREQ_CI_LIT(us, ulen, "turn")) v[n] *= 360.0f;
            else if (STREQ_CI_LIT(us, ulen, "grad")) v[n] *= 0.9f;
            n++;
        }

        fmat2d_t t = fmat_identity();
        if (streq_ci(fn_start, fn_len, "translate") && n >= 1) {
            t.tx = v[0];
            t.ty = (n >= 2) ? v[1] : 0.0f;
        } else if (streq_ci(fn_start, fn_len, "translateX") && n >= 1) {
            t.tx = v[0];
        } else if (streq_ci(fn_start, fn_len, "translateY") && n >= 1) {
            t.ty = v[0];
        } else if (streq_ci(fn_start, fn_len, "scaleX") && n >= 1) {
            t.a = v[0];
        } else if (streq_ci(fn_start, fn_len, "scaleY") && n >= 1) {
            t.d = v[0];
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
 * XML 属性パーサ共通ヘルパ
 * ========================================================================= */
typedef struct {
    const char *name;
    size_t      name_len;
    const char *val;
    size_t      val_len;
} xml_attr_t;

#define MAX_TAG_ATTRS 32u

static const xml_attr_t *find_attr(const xml_attr_t *attrs, size_t n, const char *name) {
    for (size_t i = 0; i < n; ++i) {
        if (streq_ci(attrs[i].name, attrs[i].name_len, name)) return &attrs[i];
    }
    return NULL;
}

static size_t parse_tag_attrs(const char **p_io, const char *end, xml_attr_t *attrs, bool *out_self_closing) {
    const char *p = *p_io;
    size_t attr_count = 0;
    *out_self_closing = false;

    while (p < end) {
        while (p < end && cc_is_ws(*p)) p++;
        if (p >= end) break;
        if (*p == '>') { p++; break; }
        if (*p == '/' && p + 1 < end && p[1] == '>') {
            *out_self_closing = true;
            p += 2;
            break;
        }
        const char *an = p;
        while (p < end && !cc_is_attr_end(*p)) p++;
        size_t an_len = (size_t)(p - an);
        while (p < end && cc_is_ws(*p)) p++;
        const char *av = "";
        size_t av_len = 0;
        if (p < end && *p == '=') {
            p++;
            while (p < end && cc_is_ws(*p)) p++;
            if (p < end && (*p == '"' || *p == '\'')) {
                char q = *p++;
                av = p;
                p = scan_char(p, end, q);
                av_len = (size_t)(p - av);
                if (p < end) p++;
            } else {
                av = p;
                while (p < end && !cc_is_tag_end(*p)) p++;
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
    *p_io = p;
    return attr_count;
}

static uint32_t apply_alpha_scale(uint32_t rgba, float scale) {
    if (scale < 0.0f) scale = 0.0f;
    if (scale > 1.0f) scale = 1.0f;
    uint32_t a = (rgba & 0xFFu);
    uint32_t na = (uint32_t)((float)a * scale + 0.5f);
    if (na > 255u) na = 255u;
    return (rgba & 0xFFFFFF00u) | na;
}

/* Issue #3: SVG 全体を軽く事前走査し、<linearGradient>/<radialGradient> の代表色を集める
 * (<defs> が図形より後ろに書かれていても解決できる) */
/* color-interpolation="linearRGB" (属性または style) */
static bool mixes_in_linear_rgb(const xml_attr_t *attrs, size_t attr_count);

static SVG_NOINLINE void prescan_gradients(const char *svg_xml, size_t svg_len, svg_grad_table_t *gt) {
    gt->count = 0;
    if (!has_gradient_keyword(svg_xml, svg_len)) {
        return;
    }
    const char *p = svg_xml;
    const char *end = svg_xml + svg_len;

    int cur_grad = -1;
    uint32_t sum_r = 0, sum_g = 0, sum_b = 0, sum_a = 0, stop_cnt = 0;

    while (p < end) {
        p = scan_char(p, end, '<');
        if (p >= end) break;
        p++;
        if (p >= end) break;
        if (*p == '!' || *p == '?') {
            if (p + 2 < end && p[0] == '!' && p[1] == '-' && p[2] == '-') {
                p = scan_comment_end(p + 3, end);
            } else {
                p = scan_char(p, end, '>');
                if (p < end) p++;
            }
            continue;
        }
        if (*p == '/') {
            p++;
            const char *ts = p;
            while (p < end && !cc_is_tag_end(*p)) p++;
            size_t tlen = (size_t)(p - ts);
            p = scan_char(p, end, '>');
            if (p < end) p++;
            if (cur_grad >= 0 &&
                (STREQ_CI_LIT(ts, tlen, "linearGradient") || STREQ_CI_LIT(ts, tlen, "radialGradient"))) {
                if (stop_cnt > 0) {
                    gt->entries[cur_grad].rgba =
                        (((sum_r / stop_cnt) & 0xFFu) << 24) |
                        (((sum_g / stop_cnt) & 0xFFu) << 16) |
                        (((sum_b / stop_cnt) & 0xFFu) << 8)  |
                        ((sum_a / stop_cnt) & 0xFFu);
                    gt->entries[cur_grad].flags |= GRAD_F_HAS_COLOR;
                }
                cur_grad = -1;
            }
            continue;
        }

        const char *ts = p;
        while (p < end && !cc_is_tag_end(*p)) p++;
        size_t tlen = (size_t)(p - ts);

        bool is_grad = STREQ_CI_LIT(ts, tlen, "linearGradient") || STREQ_CI_LIT(ts, tlen, "radialGradient");
        bool is_stop = (cur_grad >= 0) && STREQ_CI_LIT(ts, tlen, "stop");
        if (!is_grad && !is_stop) {
            p = skip_tag_body(p, end);
            continue;
        }

        xml_attr_t attrs[MAX_TAG_ATTRS];
        bool sc = false;
        size_t n_attr = parse_tag_attrs(&p, end, attrs, &sc);

        if (is_grad) {
            const xml_attr_t *id_a = find_attr(attrs, n_attr, "id");
            if (id_a && id_a->val_len > 0 && gt->count < SVG_MAX_GRADIENTS) {
                int gidx = (int)gt->count++;
                svg_grad_entry_t *ge = &gt->entries[gidx];
                memset(ge, 0, sizeof(*ge));
                ge->id = id_a->val;
                ge->id_len = (uint16_t)((id_a->val_len > 0xFFFFu) ? 0xFFFFu : id_a->val_len);
                bool is_lin = STREQ_CI_LIT(ts, tlen, "linearGradient");
                if (is_lin) {
                    ge->flags |= GRAD_F_IS_LINEAR;
                    ge->c[0] = 0.0f; ge->c[1] = 0.0f; ge->c[2] = 1.0f; ge->c[3] = 0.0f;
                } else {
                    ge->c[0] = 0.5f; ge->c[1] = 0.5f; ge->c[2] = 0.5f; ge->c[3] = 0.5f; ge->c[4] = 0.5f;
                }
                ge->spread_method = IR_GRAD_SPREAD_PAD;

                const xml_attr_t *gu = find_attr(attrs, n_attr, "gradientUnits");
                if (gu) {
                    ge->flags |= GRAD_F_HAS_UNITS;
                    if (STREQ_CI_LIT(gu->val, gu->val_len, "userSpaceOnUse")) ge->flags |= GRAD_F_USER_SPACE;
                }
                const xml_attr_t *sm = find_attr(attrs, n_attr, "spreadMethod");
                if (sm) {
                    ge->flags |= GRAD_F_HAS_SPREAD;
                    if (STREQ_CI_LIT(sm->val, sm->val_len, "reflect"))     ge->spread_method = IR_GRAD_SPREAD_REFLECT;
                    else if (STREQ_CI_LIT(sm->val, sm->val_len, "repeat")) ge->spread_method = IR_GRAD_SPREAD_REPEAT;
                    else                                                   ge->spread_method = IR_GRAD_SPREAD_PAD;
                }
                if (mixes_in_linear_rgb(attrs, n_attr)) ge->flags |= GRAD_F_LINEAR_RGB;
                const xml_attr_t *gtf = find_attr(attrs, n_attr, "gradientTransform");
                if (gtf && gtf->val_len > 0) {
                    ge->flags |= GRAD_F_HAS_XFORM;
                    ge->xform_str = gtf->val;
                    ge->xform_len = (uint16_t)((gtf->val_len > 0xFFFFu) ? 0xFFFFu : gtf->val_len);
                }
                const xml_attr_t *hr = find_attr(attrs, n_attr, "href");
                if (!hr) hr = find_attr(attrs, n_attr, "xlink:href");
                if (hr && hr->val_len > 0) {
                    const char *hs = hr->val;
                    size_t hl = hr->val_len;
                    while (hl > 0 && isspace((unsigned char)*hs)) { hs++; hl--; }
                    if (hl > 0 && *hs == '#') { hs++; hl--; }
                    while (hl > 0 && isspace((unsigned char)hs[hl - 1])) hl--;
                    ge->href = hs;
                    ge->href_len = (uint16_t)((hl > 0xFFFFu) ? 0xFFFFu : hl);
                }

                static const char *const lin_names[4] = { "x1", "y1", "x2", "y2" };
                static const char *const rad_names[5] = { "cx", "cy", "r", "fx", "fy" };
                const char *const *cnames = is_lin ? lin_names : rad_names;
                int ncoords = is_lin ? 4 : 5;
                for (int ci = 0; ci < ncoords; ++ci) {
                    const xml_attr_t *ca = find_attr(attrs, n_attr, cnames[ci]);
                    if (ca) {
                        const char *cp = ca->val;
                        const char *ce = ca->val + ca->val_len;
                        float fv = 0.0f;
                        if (parse_float_token(&cp, ce, &fv)) {
                            while (cp < ce && isspace((unsigned char)*cp)) cp++;
                            if (cp < ce && *cp == '%') fv *= 0.01f;
                            ge->c[ci] = fv;
                            ge->flags |= (uint16_t)(GRAD_F_HAS_C0 << ci);
                        }
                    }
                }
                if (!sc) {
                    cur_grad = gidx;
                    sum_r = sum_g = sum_b = sum_a = stop_cnt = 0;
                }
            }
        } else if (cur_grad >= 0 && streq_ci(ts, tlen, "stop")) {
            uint32_t rgba = 0x000000FFu;
            bool is_none = false;
            bool has_sc = false;
            float stop_op = 1.0f;

            const xml_attr_t *sc_a = find_attr(attrs, n_attr, "stop-color");
            if (sc_a && parse_solid_color(sc_a->val, sc_a->val_len, &rgba, &is_none)) {
                has_sc = !is_none;
            }
            const xml_attr_t *so_a = find_attr(attrs, n_attr, "stop-opacity");
            if (so_a) {
                const char *sp_ = so_a->val;
                parse_float_token(&sp_, so_a->val + so_a->val_len, &stop_op);
            }
            const xml_attr_t *st_a = find_attr(attrs, n_attr, "style");
            if (st_a) {
                const char *sp_ = st_a->val;
                const char *se_ = st_a->val + st_a->val_len;
                while (sp_ < se_) {
                    while (sp_ < se_ && (isspace((unsigned char)*sp_) || *sp_ == ';')) sp_++;
                    const char *k = sp_;
                    while (sp_ < se_ && *sp_ != ':' && *sp_ != ';') sp_++;
                    const char *ke = sp_;
                    while (ke > k && isspace((unsigned char)ke[-1])) ke--;
                    if (sp_ >= se_ || *sp_ != ':') { if (sp_ < se_) sp_++; continue; }
                    sp_++;
                    while (sp_ < se_ && isspace((unsigned char)*sp_)) sp_++;
                    const char *v = sp_;
                    while (sp_ < se_ && *sp_ != ';') sp_++;
                    const char *ve = sp_;
                    while (ve > v && isspace((unsigned char)ve[-1])) ve--;
                    if (streq_ci(k, (size_t)(ke - k), "stop-color")) {
                        if (parse_solid_color(v, (size_t)(ve - v), &rgba, &is_none)) has_sc = !is_none;
                    } else if (streq_ci(k, (size_t)(ke - k), "stop-opacity")) {
                        const char *op_p = v;
                        parse_float_token(&op_p, ve, &stop_op);
                    }
                }
            }
            float stop_off = 0.0f;
            const xml_attr_t *off_a = find_attr(attrs, n_attr, "offset");
            if (off_a) {
                const char *op = off_a->val;
                const char *oe = off_a->val + off_a->val_len;
                float ov = 0.0f;
                if (parse_float_token(&op, oe, &ov)) {
                    while (op < oe && isspace((unsigned char)*op)) op++;
                    if (op < oe && *op == '%') ov *= 0.01f;
                    if (ov < 0.0f) ov = 0.0f;
                    if (ov > 1.0f) ov = 1.0f;
                    stop_off = ov;
                }
            }
            if (has_sc) {
                rgba = apply_alpha_scale(rgba, stop_op);
                sum_r += (rgba >> 24) & 0xFFu;
                sum_g += (rgba >> 16) & 0xFFu;
                sum_b += (rgba >> 8)  & 0xFFu;
                sum_a += rgba & 0xFFu;
                stop_cnt++;
                svg_grad_entry_t *ge = &gt->entries[cur_grad];
                if (ge->stop_count < IR_MAX_GRAD_STOPS) {
                    int32_t off_i = (int32_t)(stop_off * 65535.0f + 0.5f);
                    if (off_i < 0) off_i = 0;
                    if (off_i > 65535) off_i = 65535;
                    uint16_t off_u = (uint16_t)off_i;
                    if (ge->stop_count > 0u && off_u < ge->stop_off[ge->stop_count - 1u]) {
                        off_u = ge->stop_off[ge->stop_count - 1u];
                    }
                    ge->stop_off[ge->stop_count] = off_u;
                    ge->stop_rgba[ge->stop_count] = rgba;
                    ge->stop_count++;
                }
            }
        }
    }

    /* href / xlink:href 継承解決 (最大 4 段、循環防止) */
    for (int pass = 0; pass < 4; ++pass) {
        bool changed = false;
        for (size_t i = 0; i < gt->count; ++i) {
            svg_grad_entry_t *dst = &gt->entries[i];
            if (dst->href_len == 0u) continue;
            for (size_t j = 0; j < gt->count; ++j) {
                if (i == j || gt->entries[j].id_len != dst->href_len ||
                    memcmp(gt->entries[j].id, dst->href, dst->href_len) != 0) continue;
                const svg_grad_entry_t *src_g = &gt->entries[j];
                if (dst->stop_count == 0u && src_g->stop_count > 0u) {
                    memcpy(dst->stop_off, src_g->stop_off, sizeof(dst->stop_off));
                    memcpy(dst->stop_rgba, src_g->stop_rgba, sizeof(dst->stop_rgba));
                    dst->stop_count = src_g->stop_count;
                    dst->rgba = src_g->rgba;
                    if (src_g->flags & GRAD_F_HAS_COLOR) dst->flags |= GRAD_F_HAS_COLOR;
                    changed = true;
                }
                if (!(dst->flags & GRAD_F_HAS_UNITS) && (src_g->flags & GRAD_F_HAS_UNITS)) {
                    dst->flags |= GRAD_F_HAS_UNITS | (src_g->flags & GRAD_F_USER_SPACE);
                    changed = true;
                }
                if (!(dst->flags & GRAD_F_HAS_SPREAD) && (src_g->flags & GRAD_F_HAS_SPREAD)) {
                    dst->spread_method = src_g->spread_method;
                    dst->flags |= GRAD_F_HAS_SPREAD;
                    changed = true;
                }
                if (!(dst->flags & GRAD_F_HAS_XFORM) && (src_g->flags & GRAD_F_HAS_XFORM)) {
                    dst->xform_str = src_g->xform_str;
                    dst->xform_len = src_g->xform_len;
                    dst->flags |= GRAD_F_HAS_XFORM;
                    changed = true;
                }
                if (((dst->flags ^ src_g->flags) & GRAD_F_IS_LINEAR) == 0u) {
                    int ncoords = (dst->flags & GRAD_F_IS_LINEAR) ? 4 : 5;
                    for (int ci = 0; ci < ncoords; ++ci) {
                        uint16_t bit = (uint16_t)(GRAD_F_HAS_C0 << ci);
                        if (!(dst->flags & bit) && (src_g->flags & bit)) {
                            dst->c[ci] = src_g->c[ci];
                            dst->flags |= bit;
                            changed = true;
                        }
                    }
                }
                break;
            }
        }
        if (!changed) break;
    }
    for (size_t i = 0; i < gt->count; ++i) {
        svg_grad_entry_t *ge = &gt->entries[i];
        if (!(ge->flags & GRAD_F_IS_LINEAR)) {
            if (!(ge->flags & GRAD_F_HAS_C3)) ge->c[3] = ge->c[0]; /* fx = cx */
            if (!(ge->flags & GRAD_F_HAS_C4)) ge->c[4] = ge->c[1]; /* fy = cy */
        }
    }
}

/* =========================================================================
 * Issue #18: <use> 参照先要素テーブル (ゼロヒープ・1パス事前スキャン)
 * ========================================================================= */
#define SVG_MAX_DEF_ELEMENTS 64u
#define SVG_MAX_USE_DEPTH    8u

typedef struct {
    const char *id;
    const char *elem_start;
    uint32_t    elem_len;
    uint16_t    id_len;
} svg_def_elem_t;

#define SVG_MAX_STYLE_BLOCKS 4u

typedef struct {
    const char *css;
    uint32_t    len;
} svg_css_block_t;

typedef struct {
    svg_def_elem_t  items[SVG_MAX_DEF_ELEMENTS];
    uint16_t        count;
    svg_css_block_t css[SVG_MAX_STYLE_BLOCKS]; /* <style> の中身 (入力 XML への参照) */
    uint8_t         css_count;
} svg_def_table_t;

/* <style> の中身の終わり (</style の手前) を返す */
static const char *scan_style_end(const char *p, const char *end) {
    while (p < end) {
        p = scan_char(p, end, '<');
        if (end - p >= 7 && p[1] == '/' && STREQ_CI_LIT(p + 2, 5, "style")) return p;
        if (p < end) p++;
    }
    return end;
}

/* =========================================================================
 * <style> の CSS 規則。セレクタは * / 要素名 / .class / #id と、それらをつないだもの (rect.a.b) を
 * カンマ区切りで受け取る。子孫 (空白) や疑似クラスを含むものは当てはめない
 * ========================================================================= */
typedef struct {
    const char *tag;
    size_t      tag_len;
    const char *cls;
    size_t      cls_len;
    const char *id;
    size_t      id_len;
} css_subject_t;

static bool css_has_class(const css_subject_t *su, const char *name, size_t len) {
    const char *p = su->cls;
    const char *end = su->cls ? su->cls + su->cls_len : NULL;
    while (p < end) {
        while (p < end && cc_is_ws(*p)) p++;
        const char *s = p;
        while (p < end && !cc_is_ws(*p)) p++;
        if ((size_t)(p - s) == len && len > 0u && memcmp(s, name, len) == 0) return true;
    }
    return false;
}

/* 当てはまれば詳細度 (id=100, class=10, 要素=1) + 1、当てはまらなければ 0 */
static int css_match(const char *s, const char *e, const css_subject_t *su) {
    while (s < e && cc_is_ws(*s)) s++;
    while (e > s && cc_is_ws(e[-1])) e--;
    if (s >= e) return 0;
    int spec = 1;
    while (s < e) {
        char kind = *s;
        if (kind == '.' || kind == '#' || kind == '*') s++;
        const char *n = s;
        while (s < e && *s != '.' && *s != '#') {
            if (cc_is_ws(*s) || *s == '>' || *s == '+' || *s == '~' || *s == ':' || *s == '[' || *s == '*') return 0;
            s++;
        }
        size_t len = (size_t)(s - n);
        if (kind == '.') {
            if (!css_has_class(su, n, len)) return 0;
            spec += 10;
        } else if (kind == '#') {
            if (len != su->id_len || len == 0u || memcmp(n, su->id, len) != 0) return 0;
            spec += 100;
        } else if (kind != '*') {
            if (!streq_ci_n(n, len, su->tag, su->tag_len)) return 0;
            spec += 1;
        }
    }
    return spec;
}

static const char *css_skip_ws(const char *p, const char *end) {
    for (;;) {
        while (p < end && cc_is_ws(*p)) p++;
        if (end - p >= 2 && p[0] == '/' && p[1] == '*') {
            p += 2;
            while (p < end && !(end - p >= 2 && p[0] == '*' && p[1] == '/')) p++;
            p = (end - p >= 2) ? p + 2 : end;
        } else if (end - p >= 9 && memcmp(p, "<![CDATA[", 9) == 0) {
            p += 9;
        } else if (end - p >= 3 && memcmp(p, "]]>", 3) == 0) {
            p += 3;
        } else {
            return p;
        }
    }
}

typedef struct {
    const svg_def_table_t *defs;
    css_subject_t          su;
    uint8_t                block;
    const char            *p;
} css_iter_t;

static css_iter_t css_iter(const svg_def_table_t *defs, const char *tag, size_t tag_len,
                           const xml_attr_t *attrs, size_t attr_count) {
    css_iter_t it;
    memset(&it, 0, sizeof(it));
    it.defs = defs;
    if (!defs || defs->css_count == 0u) return it;
    const xml_attr_t *cls = find_attr(attrs, attr_count, "class");
    const xml_attr_t *id = find_attr(attrs, attr_count, "id");
    it.su.tag = tag;
    it.su.tag_len = tag_len;
    if (cls) { it.su.cls = cls->val; it.su.cls_len = cls->val_len; }
    if (id)  { it.su.id = id->val;   it.su.id_len = id->val_len; }
    return it;
}

/* 当てはまる規則を出てくる順に返す。*out_spec は詳細度 */
static bool css_next_rule(css_iter_t *it, const char **out_body, size_t *out_len, int *out_spec) {
    while (it->defs && it->block < it->defs->css_count) {
        const svg_css_block_t *b = &it->defs->css[it->block];
        const char *end = b->css + b->len;
        const char *p = css_skip_ws(it->p ? it->p : b->css, end);
        if (p >= end) {
            it->block++;
            it->p = NULL;
            continue;
        }
        const char *sel = p;
        while (p < end && *p != '{' && *p != ';') p++;
        if (p >= end || *p == ';') { /* @import …; など */
            it->p = (p < end) ? p + 1 : end;
            continue;
        }
        const char *sel_end = p;
        const char *body = ++p;
        int depth = 1;
        while (p < end) {
            if (*p == '{') depth++;
            else if (*p == '}' && --depth == 0) break;
            p++;
        }
        const char *body_end = p;
        it->p = (p < end) ? p + 1 : end;
        if (*sel == '@') continue; /* @keyframes・@media は中身ごと飛ばす */

        int best = 0;
        while (sel < sel_end) {
            const char *c = scan_char(sel, sel_end, ',');
            int m = css_match(sel, c, &it->su);
            if (m > best) best = m;
            sel = (c < sel_end) ? c + 1 : sel_end;
        }
        if (best > 0) {
            *out_body = body;
            *out_len = (size_t)(body_end - body);
            *out_spec = best;
            return true;
        }
    }
    return false;
}

/* 宣言の並び (style 属性・CSS 規則の中身) から 1 つの性質を探す */
static bool find_decl(const char *s, size_t len, const char *prop, const char **out_val, size_t *out_len) {
    const char *end = s + len;
    bool found = false;
    while (s < end) {
        const char *semi = scan_char(s, end, ';');
        const char *colon = scan_char(s, semi, ':');
        if (colon < semi) {
            const char *ks = css_skip_ws(s, colon), *ke = colon;
            while (ke > ks && cc_is_ws(ke[-1])) ke--;
            if (streq_ci(ks, (size_t)(ke - ks), prop)) {
                const char *vs = colon + 1, *ve = semi;
                while (vs < ve && cc_is_ws(*vs)) vs++;
                while (ve > vs && cc_is_ws(ve[-1])) ve--;
                *out_val = vs;
                *out_len = (size_t)(ve - vs);
                found = true; /* 同じ性質が 2 度あれば後のもの */
            }
        }
        s = (semi < end) ? semi + 1 : end;
    }
    return found;
}

/* 性質の値を、CSS の優先順 (style 属性 > <style> の規則 > 属性) で探す */
static SVG_NOINLINE bool find_prop(const svg_def_table_t *defs, const char *tag, size_t tag_len,
                      const xml_attr_t *attrs, size_t attr_count, const char *prop,
                      const char **out_val, size_t *out_len) {
    const xml_attr_t *st = find_attr(attrs, attr_count, "style");
    if (st && find_decl(st->val, st->val_len, prop, out_val, out_len)) return true;
    css_iter_t it = css_iter(defs, tag, tag_len, attrs, attr_count);
    const char *body = NULL;
    size_t blen = 0u;
    int spec = 0, best = 0;
    while (css_next_rule(&it, &body, &blen, &spec)) {
        if (spec >= best && find_decl(body, blen, prop, out_val, out_len)) best = spec;
    }
    if (best > 0) return true;
    const xml_attr_t *a = find_attr(attrs, attr_count, prop);
    if (!a) return false;
    *out_val = a->val;
    *out_len = a->val_len;
    return true;
}

static bool mixes_in_linear_rgb(const xml_attr_t *attrs, size_t attr_count) {
    const char *v;
    size_t len;
    return find_prop(NULL, "", 0u, attrs, attr_count, "color-interpolation", &v, &len) && STREQ_CI_LIT(v, len, "linearRGB");
}

static const svg_def_elem_t *find_def_elem(const svg_def_table_t *defs, const char *id, size_t len) {
    if (!defs || !id || len == 0) return NULL;
    for (size_t i = 0; i < defs->count; ++i) {
        if (defs->items[i].id_len == len && memcmp(defs->items[i].id, id, len) == 0) {
            return &defs->items[i];
        }
    }
    return NULL;
}

static SVG_NOINLINE void prescan_def_elements(const char *svg_xml, size_t svg_len, svg_def_table_t *out) {
    out->count = 0;
    out->css_count = 0;
    const char *p = svg_xml;
    const char *end = svg_xml + svg_len;

    typedef struct {
        int         def_idx;
        const char *tag;
        size_t      tag_len;
    } open_ent_t;
    open_ent_t stk[IR_MAX_PATH_DEPTH * 2];
    size_t sp = 0;

    while (p < end) {
        p = scan_char(p, end, '<');
        if (p >= end) break;
        const char *lt = p;
        p++;
        if (p >= end) break;

        if (*p == '!' || *p == '?') {
            if (p + 2 < end && p[0] == '!' && p[1] == '-' && p[2] == '-') {
                p = scan_comment_end(p + 3, end);
            } else {
                p = scan_char(p, end, '>');
                if (p < end) p++;
            }
            continue;
        }

        if (*p == '/') {
            p++;
            const char *ct = p;
            while (p < end && !cc_is_tag_end(*p)) p++;
            size_t ct_len = (size_t)(p - ct);
            p = scan_char(p, end, '>');
            if (p < end) p++;
            while (sp > 0) {
                sp--;
                if (stk[sp].def_idx >= 0) {
                    svg_def_elem_t *de = &out->items[stk[sp].def_idx];
                    de->elem_len = (uint32_t)(p - de->elem_start);
                }
                if (stk[sp].tag_len == ct_len && memcmp(stk[sp].tag, ct, ct_len) == 0) {
                    break;
                }
            }
            continue;
        }

        const char *tag_start = p;
        while (p < end && !cc_is_tag_end(*p)) p++;
        size_t tag_len = (size_t)(p - tag_start);

        xml_attr_t attrs[MAX_TAG_ATTRS];
        bool self_closing = false;
        size_t attr_count = parse_tag_attrs(&p, end, attrs, &self_closing);

        if (!self_closing && STREQ_CI_LIT(tag_start, tag_len, "style")) {
            const char *css_end = scan_style_end(p, end);
            if (css_end > p && out->css_count < SVG_MAX_STYLE_BLOCKS) {
                out->css[out->css_count].css = p;
                out->css[out->css_count].len = (uint32_t)(css_end - p);
                out->css_count++;
            }
            p = css_end; /* CSS の中の < や > をタグとして読まない */
        }

        int def_idx = -1;
        const xml_attr_t *id_attr = find_attr(attrs, attr_count, "id");
        if (id_attr && id_attr->val_len > 0 && out->count < SVG_MAX_DEF_ELEMENTS &&
            !STREQ_CI_LIT(tag_start, tag_len, "svg") &&
            !STREQ_CI_LIT(tag_start, tag_len, "linearGradient") &&
            !STREQ_CI_LIT(tag_start, tag_len, "radialGradient")) {
            def_idx = (int)out->count++;
            svg_def_elem_t *de = &out->items[def_idx];
            de->id = id_attr->val;
            de->id_len = (uint16_t)((id_attr->val_len > 0xFFFFu) ? 0xFFFFu : id_attr->val_len);
            de->elem_start = lt;
            de->elem_len = (uint32_t)(p - lt);
        }

        if (!self_closing && sp < (IR_MAX_PATH_DEPTH * 2)) {
            stk[sp].def_idx = def_idx;
            stk[sp].tag = tag_start;
            stk[sp].tag_len = tag_len;
            sp++;
        }
    }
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

#define ARC_FIXED_SEGS 4

static bool emit_line_as_arc_cubics(svg_interpreter_ctx_t *ctx, const fmat2d_t *m, float x1, float y1, float x2, float y2) {
    float dx = (x2 - x1) / (3.0f * ARC_FIXED_SEGS), dy = (y2 - y1) / (3.0f * ARC_FIXED_SEGS);
    for (int i = 0; i < ARC_FIXED_SEGS; ++i) {
        float t = 3.0f * (float)i;
        if (!emit_cubic_to(ctx, m, x1 + dx * (t + 1.0f), y1 + dy * (t + 1.0f),
                           x1 + dx * (t + 2.0f), y1 + dy * (t + 2.0f),
                           x1 + dx * (t + 3.0f), y1 + dy * (t + 3.0f))) return false;
    }
    return true;
}

static bool emit_arc_as_cubics(
    svg_interpreter_ctx_t *ctx, const fmat2d_t *m,
    float x1, float y1, float rx, float ry, float phi_deg,
    int large_arc, int sweep, float x2, float y2
) {
    bool same_pt = fabsf(x1 - x2) < 1e-6f && fabsf(y1 - y2) < 1e-6f;
    if (same_pt && !ctx->arc_fixed_segs) return true;
    rx = fabsf(rx);
    ry = fabsf(ry);
    if (same_pt || rx < 1e-6f || ry < 1e-6f) {
        return ctx->arc_fixed_segs ? emit_line_as_arc_cubics(ctx, m, x1, y1, x2, y2)
                                   : emit_line_to(ctx, m, x2, y2);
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
    if (den < 1e-12) {
        return ctx->arc_fixed_segs ? emit_line_as_arc_cubics(ctx, m, x1, y1, x2, y2)
                                   : emit_line_to(ctx, m, x2, y2);
    }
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
    if (ctx->arc_fixed_segs) segs = ARC_FIXED_SEGS;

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

        if (cc_is_alpha(*p)) {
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
 * Issue #4: UTF-8 & XML 実体参照デコード + <text>/<tspan> グリフ展開
 * ========================================================================= */
static bool decode_next_xml_codepoint(const char **p_io, const char *end, uint32_t *out_cp) {
    const char *p = *p_io;
    if (p >= end) return false;

    if (*p == '&') {
        const char *semi = p + 1;
        while (semi < end && *semi != ';' && (size_t)(semi - p) < 12) semi++;
        if (semi < end && *semi == ';') {
            const char *ent = p + 1;
            size_t elen = (size_t)(semi - ent);
            uint32_t cp = 0;
            bool ok = false;
            if (elen > 1 && ent[0] == '#') {
                if (ent[1] == 'x' || ent[1] == 'X') {
                    for (size_t i = 2; i < elen; ++i) {
                        int d = hex_digit(ent[i]);
                        if (d < 0) { ok = false; break; }
                        cp = (cp << 4) | (uint32_t)d;
                        ok = true;
                    }
                } else {
                    for (size_t i = 1; i < elen; ++i) {
                        if (!isdigit((unsigned char)ent[i])) { ok = false; break; }
                        cp = cp * 10u + (uint32_t)(ent[i] - '0');
                        ok = true;
                    }
                }
            } else if (elen == 3 && strncmp(ent, "amp", 3) == 0) { cp = '&'; ok = true; }
            else if (elen == 2 && strncmp(ent, "lt", 2) == 0)   { cp = '<'; ok = true; }
            else if (elen == 2 && strncmp(ent, "gt", 2) == 0)   { cp = '>'; ok = true; }
            else if (elen == 4 && strncmp(ent, "quot", 4) == 0) { cp = '"'; ok = true; }
            else if (elen == 4 && strncmp(ent, "apos", 4) == 0) { cp = '\''; ok = true; }
            if (ok) {
                *p_io = semi + 1;
                *out_cp = cp;
                return true;
            }
        }
    }

    uint8_t c0 = (uint8_t)*p++;
    if (c0 < 0x80u) {
        *out_cp = c0;
    } else if ((c0 & 0xE0u) == 0xC0u && p < end) {
        uint8_t c1 = (uint8_t)*p++;
        *out_cp = ((uint32_t)(c0 & 0x1Fu) << 6) | (uint32_t)(c1 & 0x3Fu);
    } else if ((c0 & 0xF0u) == 0xE0u && p + 1 < end) {
        uint8_t c1 = (uint8_t)*p++;
        uint8_t c2 = (uint8_t)*p++;
        *out_cp = ((uint32_t)(c0 & 0x0Fu) << 12) | ((uint32_t)(c1 & 0x3Fu) << 6) | (uint32_t)(c2 & 0x3Fu);
    } else if ((c0 & 0xF8u) == 0xF0u && p + 2 < end) {
        uint8_t c1 = (uint8_t)*p++;
        uint8_t c2 = (uint8_t)*p++;
        uint8_t c3 = (uint8_t)*p++;
        *out_cp = ((uint32_t)(c0 & 0x07u) << 18) | ((uint32_t)(c1 & 0x3Fu) << 12) |
                  ((uint32_t)(c2 & 0x3Fu) << 6)  | (uint32_t)(c3 & 0x3Fu);
    } else {
        *out_cp = '?';
    }
    *p_io = p;
    return true;
}

/* Issue #14: グリフ輪郭のコンパクト符号化 (Q10.6 相対座標 + ネイティブ 2 次ベジェ)
 * ir_cur_x/y はレンダラ側の量子化後 Q16.16 座標を厳密追跡し、累積誤差をゼロに抑える。 */
typedef struct {
    svg_interpreter_ctx_t *ctx;
    fmat2d_t               m;
    q16_16_t               ir_cur_x;
    q16_16_t               ir_cur_y;
    q16_16_t               ir_start_x;
    q16_16_t               ir_start_y;
    bool                   has_cur;
    bool                   emitted_any;
} glyph_emit_ctx_t;

static bool q16_delta_to_q10_6(int64_t dq, int16_t *out) {
    int64_t rounded = (dq >= 0) ? ((dq + 512) >> 10) : -(((-dq) + 512) >> 10);
    if (rounded < -32768 || rounded > 32767) return false;
    *out = (int16_t)rounded;
    return true;
}

static q16_16_t q16_add_q10_6(q16_16_t base, int16_t d) {
    int64_t s = (int64_t)base + (int64_t)d * 1024;
    if (s > INT32_MAX) return INT32_MAX;
    if (s < INT32_MIN) return INT32_MIN;
    return (q16_16_t)s;
}

static bool gs_move_to(void *sc, float x, float y) {
    glyph_emit_ctx_t *g = (glyph_emit_ctx_t *)sc;
    float ox, oy;
    fmat_apply(&g->m, x, y, &ox, &oy);
    q16_16_t qx = clamp_f_to_q16(ox);
    q16_16_t qy = clamp_f_to_q16(oy);
    g->emitted_any = true;
    int16_t dx10, dy10;
    if (g->has_cur &&
        q16_delta_to_q10_6((int64_t)qx - (int64_t)g->ir_cur_x, &dx10) &&
        q16_delta_to_q10_6((int64_t)qy - (int64_t)g->ir_cur_y, &dy10)) {
        if (!emit_u8(g->ctx, IR_OP_REL_MOVE_TO) ||
            !emit_i16(g->ctx, dx10) || !emit_i16(g->ctx, dy10)) {
            return false;
        }
        g->ir_cur_x = q16_add_q10_6(g->ir_cur_x, dx10);
        g->ir_cur_y = q16_add_q10_6(g->ir_cur_y, dy10);
        g->ir_start_x = g->ir_cur_x;
        g->ir_start_y = g->ir_cur_y;
        return true;
    }
    if (!emit_u8(g->ctx, IR_OP_MOVE_TO) ||
        !emit_q16(g->ctx, qx) || !emit_q16(g->ctx, qy)) {
        return false;
    }
    g->ir_cur_x = g->ir_start_x = qx;
    g->ir_cur_y = g->ir_start_y = qy;
    g->has_cur = true;
    return true;
}

static bool gs_line_to(void *sc, float x, float y) {
    glyph_emit_ctx_t *g = (glyph_emit_ctx_t *)sc;
    float ox, oy;
    fmat_apply(&g->m, x, y, &ox, &oy);
    q16_16_t qx = clamp_f_to_q16(ox);
    q16_16_t qy = clamp_f_to_q16(oy);
    g->emitted_any = true;
    int16_t dx10, dy10;
    if (g->has_cur &&
        q16_delta_to_q10_6((int64_t)qx - (int64_t)g->ir_cur_x, &dx10) &&
        q16_delta_to_q10_6((int64_t)qy - (int64_t)g->ir_cur_y, &dy10)) {
        if (!emit_u8(g->ctx, IR_OP_REL_LINE_TO) ||
            !emit_i16(g->ctx, dx10) || !emit_i16(g->ctx, dy10)) {
            return false;
        }
        g->ir_cur_x = q16_add_q10_6(g->ir_cur_x, dx10);
        g->ir_cur_y = q16_add_q10_6(g->ir_cur_y, dy10);
        return true;
    }
    if (!emit_u8(g->ctx, IR_OP_LINE_TO) ||
        !emit_q16(g->ctx, qx) || !emit_q16(g->ctx, qy)) {
        return false;
    }
    if (!g->has_cur) {
        g->ir_start_x = qx;
        g->ir_start_y = qy;
        g->has_cur = true;
    }
    g->ir_cur_x = qx;
    g->ir_cur_y = qy;
    return true;
}

static bool gs_quad_to(void *sc, float qx_f, float qy_f, float x, float y) {
    glyph_emit_ctx_t *g = (glyph_emit_ctx_t *)sc;
    float ox1, oy1, ox2, oy2;
    fmat_apply(&g->m, qx_f, qy_f, &ox1, &oy1);
    fmat_apply(&g->m, x, y, &ox2, &oy2);
    q16_16_t q1x = clamp_f_to_q16(ox1);
    q16_16_t q1y = clamp_f_to_q16(oy1);
    q16_16_t q2x = clamp_f_to_q16(ox2);
    q16_16_t q2y = clamp_f_to_q16(oy2);
    g->emitted_any = true;
    int16_t d1x, d1y, d2x, d2y;
    if (g->has_cur &&
        q16_delta_to_q10_6((int64_t)q1x - (int64_t)g->ir_cur_x, &d1x) &&
        q16_delta_to_q10_6((int64_t)q1y - (int64_t)g->ir_cur_y, &d1y) &&
        q16_delta_to_q10_6((int64_t)q2x - (int64_t)g->ir_cur_x, &d2x) &&
        q16_delta_to_q10_6((int64_t)q2y - (int64_t)g->ir_cur_y, &d2y)) {
        if (!emit_u8(g->ctx, IR_OP_REL_QUAD_TO) ||
            !emit_i16(g->ctx, d1x) || !emit_i16(g->ctx, d1y) ||
            !emit_i16(g->ctx, d2x) || !emit_i16(g->ctx, d2y)) {
            return false;
        }
        g->ir_cur_x = q16_add_q10_6(g->ir_cur_x, d2x);
        g->ir_cur_y = q16_add_q10_6(g->ir_cur_y, d2y);
        return true;
    }
    if (!emit_u8(g->ctx, IR_OP_QUAD_TO) ||
        !emit_q16(g->ctx, q1x) || !emit_q16(g->ctx, q1y) ||
        !emit_q16(g->ctx, q2x) || !emit_q16(g->ctx, q2y)) {
        return false;
    }
    if (!g->has_cur) {
        g->ir_start_x = q2x;
        g->ir_start_y = q2y;
        g->has_cur = true;
    }
    g->ir_cur_x = q2x;
    g->ir_cur_y = q2y;
    return true;
}

static bool gs_cubic_to(void *sc, float x1, float y1, float x2, float y2, float x, float y) {
    glyph_emit_ctx_t *g = (glyph_emit_ctx_t *)sc;
    float ox1, oy1, ox2, oy2, ox3, oy3;
    fmat_apply(&g->m, x1, y1, &ox1, &oy1);
    fmat_apply(&g->m, x2, y2, &ox2, &oy2);
    fmat_apply(&g->m, x, y, &ox3, &oy3);
    q16_16_t q1x = clamp_f_to_q16(ox1);
    q16_16_t q1y = clamp_f_to_q16(oy1);
    q16_16_t q2x = clamp_f_to_q16(ox2);
    q16_16_t q2y = clamp_f_to_q16(oy2);
    q16_16_t q3x = clamp_f_to_q16(ox3);
    q16_16_t q3y = clamp_f_to_q16(oy3);
    g->emitted_any = true;
    int16_t d1x, d1y, d2x, d2y, d3x, d3y;
    if (g->has_cur &&
        q16_delta_to_q10_6((int64_t)q1x - (int64_t)g->ir_cur_x, &d1x) &&
        q16_delta_to_q10_6((int64_t)q1y - (int64_t)g->ir_cur_y, &d1y) &&
        q16_delta_to_q10_6((int64_t)q2x - (int64_t)g->ir_cur_x, &d2x) &&
        q16_delta_to_q10_6((int64_t)q2y - (int64_t)g->ir_cur_y, &d2y) &&
        q16_delta_to_q10_6((int64_t)q3x - (int64_t)g->ir_cur_x, &d3x) &&
        q16_delta_to_q10_6((int64_t)q3y - (int64_t)g->ir_cur_y, &d3y)) {
        if (!emit_u8(g->ctx, IR_OP_REL_CUBIC_TO) ||
            !emit_i16(g->ctx, d1x) || !emit_i16(g->ctx, d1y) ||
            !emit_i16(g->ctx, d2x) || !emit_i16(g->ctx, d2y) ||
            !emit_i16(g->ctx, d3x) || !emit_i16(g->ctx, d3y)) {
            return false;
        }
        g->ir_cur_x = q16_add_q10_6(g->ir_cur_x, d3x);
        g->ir_cur_y = q16_add_q10_6(g->ir_cur_y, d3y);
        return true;
    }
    if (!emit_u8(g->ctx, IR_OP_CUBIC_TO) ||
        !emit_q16(g->ctx, q1x) || !emit_q16(g->ctx, q1y) ||
        !emit_q16(g->ctx, q2x) || !emit_q16(g->ctx, q2y) ||
        !emit_q16(g->ctx, q3x) || !emit_q16(g->ctx, q3y)) {
        return false;
    }
    if (!g->has_cur) {
        g->ir_start_x = q3x;
        g->ir_start_y = q3y;
        g->has_cur = true;
    }
    g->ir_cur_x = q3x;
    g->ir_cur_y = q3y;
    return true;
}

static bool gs_close_path(void *sc) {
    glyph_emit_ctx_t *g = (glyph_emit_ctx_t *)sc;
    if (g->has_cur) {
        g->ir_cur_x = g->ir_start_x;
        g->ir_cur_y = g->ir_start_y;
    }
    return emit_u8(g->ctx, IR_OP_CLOSE_PATH);
}

static const svg_glyph_sink_t k_glyph_sink = {
    .move_to    = gs_move_to,
    .line_to    = gs_line_to,
    .quad_to    = gs_quad_to,
    .cubic_to   = gs_cubic_to,
    .close_path = gs_close_path
};

typedef enum {
    SVG_ANCHOR_START = 0,
    SVG_ANCHOR_MIDDLE = 1,
    SVG_ANCHOR_END = 2
} svg_text_anchor_t;

/* =========================================================================
 * スタイル状態スタック
 * ========================================================================= */
#define SVG_MAX_DASH_SEGMENTS 8u

typedef struct {
    fmat2d_t xform;
    uint32_t color_rgba;
    uint32_t fill_rgba;
    uint32_t stroke_rgba;
    float    stroke_width;
    float    stroke_miterlimit;
    float    dash_array[SVG_MAX_DASH_SEGMENTS];
    float    dash_offset;
    float    path_length; /* pathLength (0 = 指定なし)。図形ごとに入れ直す */
    float    opacity;
    float    fill_opacity;
    float    stroke_opacity;
    float    font_size;
    float    letter_spacing;
    float    baseline_shift;   /* baseline-shift による上げ幅 (px) */
    float    text_x;
    float    text_y;
    float    text_origin_x;
    float    text_inline_size;
    float    text_line_height;
    float    use_w;
    float    use_h;
    uint16_t node_id;
    int16_t  anim_node_idx;
    uint8_t  fill_rule;
    int8_t   fill_grad_idx;
    int8_t   stroke_grad_idx;
    uint8_t  stroke_linecap;
    uint8_t  stroke_linejoin;
    uint8_t  dash_count;
    uint8_t  text_anchor;
    int8_t   baseline_pct;     /* dominant-baseline による下げ幅 (font-size の %) */
    uint8_t  clip_rule;
    bool     has_fill : 1;
    bool     has_stroke : 1;
    bool     in_text : 1;
    bool     text_space : 1;    /* 直前が空白か (続く空白を 1 つにまとめる) */
    bool     emitted_begin_node : 1;
    bool     emitted_push_clip : 1;
    bool     emitted_push_mask : 1;
    bool     clip_geom_only : 1;
    bool     in_mask_def : 1;
    bool     skip_render : 1;
    bool     in_use_body : 1;
    bool     hidden : 1;
    bool     fill_explicit : 1;
    bool     stroke_explicit : 1;
    bool     emitted_group : 1;
    bool     emitted_filter : 1;
    bool     emitted_filter_node : 1;
    uint8_t  filter_depth : 2;
} svg_state_t;

#define SVG_MAX_FILTERS      24u

static bool is_non_rendering_container(const char *tag, size_t len) {
    /* Issue #2: 参照されるまで直接描かない入れ物タグを網羅 */
    return STREQ_CI_LIT(tag, len, "defs") ||
           STREQ_CI_LIT(tag, len, "clipPath") ||
           STREQ_CI_LIT(tag, len, "mask") ||
           STREQ_CI_LIT(tag, len, "pattern") ||
           STREQ_CI_LIT(tag, len, "marker") ||
           STREQ_CI_LIT(tag, len, "symbol") ||
           STREQ_CI_LIT(tag, len, "filter") ||
           STREQ_CI_LIT(tag, len, "style") ||
           STREQ_CI_LIT(tag, len, "title") ||
           STREQ_CI_LIT(tag, len, "desc") ||
           STREQ_CI_LIT(tag, len, "metadata");
}

static void apply_style_kv(
    svg_state_t *st,
    const svg_state_t *parent, /* 継承元。opacity と em・% の基準 */
    const svg_grad_table_t *grads,
    const char *k, size_t k_len,
    const char *v, size_t v_len
) {
    if (STREQ_CI_LIT(k, k_len, "color")) {
        uint32_t rgba = 0;
        bool is_none = false;
        if (parse_solid_color(v, v_len, &rgba, &is_none) && !is_none) {
            st->color_rgba = rgba;
        }
    } else if (STREQ_CI_LIT(k, k_len, "fill")) {
        if (STREQ_CI_LIT(v, v_len, "currentColor")) {
            st->fill_rgba = st->color_rgba;
            st->has_fill = true;
            st->fill_grad_idx = -1;
            st->fill_explicit = true;
        } else {
            uint32_t rgba = 0;
            bool is_none = false;
            int8_t gidx = -1;
            if (parse_paint_ex(v, v_len, grads, &rgba, &is_none, &gidx)) {
                st->fill_rgba = rgba;
                st->has_fill = !is_none;
                st->fill_grad_idx = is_none ? -1 : gidx;
                st->fill_explicit = true;
            }
        }
    } else if (STREQ_CI_LIT(k, k_len, "stroke")) {
        if (STREQ_CI_LIT(v, v_len, "currentColor")) {
            st->stroke_rgba = st->color_rgba;
            st->has_stroke = true;
            st->stroke_grad_idx = -1;
            st->stroke_explicit = true;
        } else {
            uint32_t rgba = 0;
            bool is_none = false;
            int8_t gidx = -1;
            if (parse_paint_ex(v, v_len, grads, &rgba, &is_none, &gidx)) {
                st->stroke_grad_idx = is_none ? -1 : gidx;
                st->stroke_rgba = rgba;
                st->has_stroke = !is_none;
                st->stroke_explicit = true;
            }
        }
    } else if (STREQ_CI_LIT(k, k_len, "stroke-width")) {
        const char *p = v;
        float w = 1.0f;
        if (parse_length_em(&p, v + v_len, 0.0f, st->font_size, &w) && w >= 0.0f) {
            st->stroke_width = w;
        }
    } else if (STREQ_CI_LIT(k, k_len, "stroke-linecap")) {
        if (STREQ_CI_LIT(v, v_len, "butt"))        st->stroke_linecap = IR_LINECAP_BUTT;
        else if (STREQ_CI_LIT(v, v_len, "round"))  st->stroke_linecap = IR_LINECAP_ROUND;
        else if (STREQ_CI_LIT(v, v_len, "square")) st->stroke_linecap = IR_LINECAP_SQUARE;
    } else if (STREQ_CI_LIT(k, k_len, "stroke-linejoin")) {
        if (STREQ_CI_LIT(v, v_len, "miter"))       st->stroke_linejoin = IR_LINEJOIN_MITER;
        else if (STREQ_CI_LIT(v, v_len, "round"))  st->stroke_linejoin = IR_LINEJOIN_ROUND;
        else if (STREQ_CI_LIT(v, v_len, "bevel"))  st->stroke_linejoin = IR_LINEJOIN_BEVEL;
    } else if (STREQ_CI_LIT(k, k_len, "stroke-miterlimit")) {
        const char *p = v;
        float ml = 0.0f;
        if (parse_float_token(&p, v + v_len, &ml) && ml >= 1.0f) {
            st->stroke_miterlimit = ml;
        }
    } else if (STREQ_CI_LIT(k, k_len, "stroke-dasharray")) {
        if (STREQ_CI_LIT(v, v_len, "none")) {
            st->dash_count = 0;
        } else {
            const char *p = v;
            const char *e = v + v_len;
            float tmp[SVG_MAX_DASH_SEGMENTS];
            uint8_t cnt = 0;
            bool valid = true;
            float sum = 0.0f;
            while (cnt < SVG_MAX_DASH_SEGMENTS) {
                float val = 0.0f;
                if (!parse_float_token(&p, e, &val)) break;
                if (val < 0.0f) { valid = false; break; }
                tmp[cnt++] = val;
                sum += val;
            }
            if (valid && cnt > 0u) {
                if (sum <= 1e-6f) {
                    st->dash_count = 0;
                } else {
                    memcpy(st->dash_array, tmp, (size_t)cnt * sizeof(float));
                    st->dash_count = cnt;
                }
            }
        }
    } else if (STREQ_CI_LIT(k, k_len, "stroke-dashoffset")) {
        const char *p = v;
        float off = 0.0f;
        if (parse_float_token(&p, v + v_len, &off)) {
            st->dash_offset = off;
        }
    } else if (STREQ_CI_LIT(k, k_len, "fill-rule")) {
        if (STREQ_CI_LIT(v, v_len, "evenodd")) st->fill_rule = IR_FILL_EVENODD;
        else st->fill_rule = IR_FILL_NONZERO;
    } else if (STREQ_CI_LIT(k, k_len, "clip-rule")) {
        if (STREQ_CI_LIT(v, v_len, "evenodd")) st->clip_rule = IR_FILL_EVENODD;
        else st->clip_rule = IR_FILL_NONZERO;
    } else if (STREQ_CI_LIT(k, k_len, "opacity")) {
        const char *p = v;
        float o = 1.0f;
        if (parse_float_token(&p, v + v_len, &o)) {
            if (p < v + v_len && *p == '%') o *= 0.01f;
            if (o < 0.0f) o = 0.0f;
            if (o > 1.0f) o = 1.0f;
            st->opacity = parent->opacity * o;
        }
    } else if (STREQ_CI_LIT(k, k_len, "fill-opacity")) {
        const char *p = v;
        float o = 1.0f;
        if (parse_float_token(&p, v + v_len, &o)) st->fill_opacity = o;
    } else if (STREQ_CI_LIT(k, k_len, "stroke-opacity")) {
        const char *p = v;
        float o = 1.0f;
        if (parse_float_token(&p, v + v_len, &o)) st->stroke_opacity = o;
    } else if (STREQ_CI_LIT(k, k_len, "font-size")) {
        const char *p = v;
        float fs = SVG_DEFAULT_FONT_SIZE;
        if (parse_length_em(&p, v + v_len, parent->font_size, parent->font_size, &fs) && fs > 0.0f) {
            st->font_size = fs;
        }
    } else if (STREQ_CI_LIT(k, k_len, "text-anchor")) {
        if (STREQ_CI_LIT(v, v_len, "middle")) st->text_anchor = SVG_ANCHOR_MIDDLE;
        else if (STREQ_CI_LIT(v, v_len, "end")) st->text_anchor = SVG_ANCHOR_END;
        else st->text_anchor = SVG_ANCHOR_START;
    } else if (STREQ_CI_LIT(k, k_len, "letter-spacing")) {
        const char *p = v;
        float ls = 0.0f;
        if (STREQ_CI_LIT(v, v_len, "normal")) st->letter_spacing = 0.0f;
        else if (parse_length_em(&p, v + v_len, 0.0f, st->font_size, &ls)) st->letter_spacing = ls;
    } else if (STREQ_CI_LIT(k, k_len, "dominant-baseline") || STREQ_CI_LIT(k, k_len, "alignment-baseline")) {
        /* 字形の寸法は glyph provider から得られないので、一般的な書体の比率で揃える */
        if (STREQ_CI_LIT(v, v_len, "central"))      st->baseline_pct = 35;
        else if (STREQ_CI_LIT(v, v_len, "middle"))  st->baseline_pct = 27;
        else if (STREQ_CI_LIT(v, v_len, "hanging")) st->baseline_pct = 78;
        else if (STREQ_CI_LIT(v, v_len, "text-before-edge") || STREQ_CI_LIT(v, v_len, "text-top") ||
                 STREQ_CI_LIT(v, v_len, "before-edge")) st->baseline_pct = 88;
        else if (STREQ_CI_LIT(v, v_len, "text-after-edge") || STREQ_CI_LIT(v, v_len, "text-bottom") ||
                 STREQ_CI_LIT(v, v_len, "after-edge") || STREQ_CI_LIT(v, v_len, "ideographic")) st->baseline_pct = -12;
        else st->baseline_pct = 0;
    } else if (STREQ_CI_LIT(k, k_len, "baseline-shift")) {
        const char *p = v;
        float bs = 0.0f;
        if (STREQ_CI_LIT(v, v_len, "super"))         st->baseline_shift = parent->font_size * 0.33f;
        else if (STREQ_CI_LIT(v, v_len, "sub"))      st->baseline_shift = parent->font_size * -0.2f;
        else if (STREQ_CI_LIT(v, v_len, "baseline")) st->baseline_shift = 0.0f;
        else if (parse_length_em(&p, v + v_len, parent->font_size, st->font_size, &bs)) st->baseline_shift = bs;
    } else if (STREQ_CI_LIT(k, k_len, "inline-size")) {
        const char *p = v;
        float isz = 0.0f;
        if (parse_float_token(&p, v + v_len, &isz) && isz > 0.0f) {
            st->text_inline_size = isz;
        }
    } else if (STREQ_CI_LIT(k, k_len, "line-height")) {
        const char *p = v;
        float lh = 0.0f;
        if (parse_float_token(&p, v + v_len, &lh) && lh > 0.0f) {
            while (p < v + v_len && isspace((unsigned char)*p)) p++;
            if (p == v + v_len && lh <= 5.0f) {
                st->text_line_height = st->font_size * lh;
            } else {
                st->text_line_height = lh;
            }
        }
    } else if (STREQ_CI_LIT(k, k_len, "display")) {
        if (STREQ_CI_LIT(v, v_len, "none")) st->skip_render = true;
    } else if (STREQ_CI_LIT(k, k_len, "visibility")) {
        if (STREQ_CI_LIT(v, v_len, "hidden") || STREQ_CI_LIT(v, v_len, "collapse")) st->hidden = true;
        else if (STREQ_CI_LIT(v, v_len, "visible")) st->hidden = false;
    }
}

static void parse_inline_style(svg_state_t *st, const svg_state_t *parent, const svg_grad_table_t *grads, const char *s, size_t len) {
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
        apply_style_kv(st, parent, grads, k, (size_t)(k_end - k), v, (size_t)(v_end - v));
    }
}

static float attr_length_em(const xml_attr_t *attrs, size_t n, const char *name, float ref_size, float em_size, float def_val) {
    const xml_attr_t *a = find_attr(attrs, n, name);
    if (!a) return def_val;
    const char *p = a->val;
    float v = def_val;
    parse_length_em(&p, a->val + a->val_len, ref_size, em_size, &v);
    return v;
}

static float attr_length(const xml_attr_t *attrs, size_t n, const char *name, float ref_size, float def_val) {
    return attr_length_em(attrs, n, name, ref_size, SVG_DEFAULT_FONT_SIZE, def_val);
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

static bool has_gradient(const svg_grad_table_t *grads, int8_t idx) {
    return grads && idx >= 0 && (size_t)idx < grads->count && grads->entries[idx].stop_count >= 2u;
}

/* 位置は 0 のまま書き、形が決まってから place_gradient で埋める */
static bool emit_gradient_op(svg_interpreter_ctx_t *ctx, const svg_grad_entry_t *ge, float alpha,
                             uint8_t rule, uint8_t linear_op, uint8_t radial_op) {
    const bool linear = (ge->flags & GRAD_F_IS_LINEAR) != 0u;
    if (!emit_u8(ctx, linear ? linear_op : radial_op)) return false;
    if (!emit_u8(ctx, (uint8_t)(rule | ((ge->spread_method & 3u) << 1) |
                                ((ge->flags & GRAD_F_LINEAR_RGB) ? IR_GRAD_FLAG_LINEAR_RGB : 0u)))) return false;
    for (int k = linear ? 4 : 8; k > 0; --k) {
        if (!emit_q16(ctx, 0)) return false;
    }
    if (!emit_u8(ctx, ge->stop_count)) return false;
    for (uint8_t si = 0; si < ge->stop_count; ++si) {
        q16_16_t off_q = (ge->stop_off[si] == 65535u) ? Q16_16_ONE : (q16_16_t)ge->stop_off[si];
        if (!emit_q16(ctx, off_q)) return false;
        if (!emit_u32(ctx, apply_alpha_scale(ge->stop_rgba[si], alpha))) return false;
    }
    return true;
}

static bool emit_paint_state(
    svg_interpreter_ctx_t *ctx,
    const svg_grad_table_t *grads,
    const svg_state_t *st,
    float stroke_scale
) {
    uint32_t fill_rgba = st->has_fill ? apply_alpha_scale(st->fill_rgba, st->opacity * st->fill_opacity) : 0u;
    uint32_t stroke_rgba = st->has_stroke ? apply_alpha_scale(st->stroke_rgba, st->opacity * st->stroke_opacity) : 0u;
    q16_16_t stroke_w = st->has_stroke ? clamp_f_to_q16(st->stroke_width * stroke_scale) : 0;

    if (st->has_fill && has_gradient(grads, st->fill_grad_idx)) {
        if (!emit_gradient_op(ctx, &grads->entries[st->fill_grad_idx], st->opacity * st->fill_opacity,
                              (uint8_t)(st->fill_rule & 1u), IR_OP_SET_FILL_GRAD, IR_OP_SET_FILL_RADIAL_GRAD)) return false;
    } else {
        uint8_t rule_byte = (uint8_t)(st->fill_rule & 1u);
        if (st->fill_explicit)   rule_byte |= IR_FILL_FLAG_EXPLICIT;
        if (st->stroke_explicit) rule_byte |= IR_FILL_FLAG_STROKE_EXPLICIT;
        if (!emit_u8(ctx, IR_OP_SET_FILL)) return false;
        if (!emit_u32(ctx, fill_rgba)) return false;
        if (!emit_u8(ctx, rule_byte)) return false;
    }

    if (!emit_u8(ctx, IR_OP_SET_STROKE)) return false;
    if (!emit_u32(ctx, stroke_rgba)) return false;
    if (!emit_q16(ctx, stroke_w)) return false;
    ctx->stroke_grad_off = 0u;
    if (stroke_w > 0 && has_gradient(grads, st->stroke_grad_idx)) {
        ctx->stroke_grad_off = ctx->out_len;
        if (!emit_gradient_op(ctx, &grads->entries[st->stroke_grad_idx], st->opacity * st->stroke_opacity,
                              0u, IR_OP_SET_STROKE_GRAD, IR_OP_SET_STROKE_RADIAL_GRAD)) return false;
    }

    q16_16_t ml_q16 = clamp_f_to_q16(st->stroke_miterlimit);
    if (stroke_w > 0 &&
        (st->stroke_linecap != ctx->last_stroke_cap ||
         st->stroke_linejoin != ctx->last_stroke_join ||
         ml_q16 != ctx->last_miter_limit)) {
        if (!emit_u8(ctx, IR_OP_SET_STROKE_STYLE) ||
            !emit_u8(ctx, st->stroke_linecap) ||
            !emit_u8(ctx, st->stroke_linejoin) ||
            !emit_q16(ctx, ml_q16)) {
            return false;
        }
        ctx->last_stroke_cap = st->stroke_linecap;
        ctx->last_stroke_join = st->stroke_linejoin;
        ctx->last_miter_limit = ml_q16;
    }
    return true;
}

/* =========================================================================
 * Issue #17: stroke-dasharray / stroke-dashoffset コンパイル時区間分割
 * ========================================================================= */
typedef struct {
    svg_interpreter_ctx_t *ctx;
    float   pat[SVG_MAX_DASH_SEGMENTS * 2u];
    uint8_t pat_len_n;
    float   pat_total;
    float   dash_offset;
    uint8_t idx;
    float   rem;
    bool    drawing;
    bool    in_dash;
} dash_walker_t;

static void dash_walker_init(dash_walker_t *dw, svg_interpreter_ctx_t *ctx, const svg_state_t *st, float stroke_scale) {
    dw->ctx = ctx;
    uint8_t n = st->dash_count;
    uint8_t eff = (n & 1u) ? (uint8_t)(n * 2u) : n;
    if (eff > SVG_MAX_DASH_SEGMENTS * 2u) eff = SVG_MAX_DASH_SEGMENTS * 2u;
    dw->pat_len_n = eff;
    dw->pat_total = 0.0f;
    for (uint8_t i = 0; i < eff; ++i) {
        float v = st->dash_array[i % n] * stroke_scale;
        dw->pat[i] = v;
        dw->pat_total += v;
    }
    dw->dash_offset = st->dash_offset * stroke_scale;
    dw->idx = 0;
    dw->rem = 0.0f;
    dw->drawing = true;
    dw->in_dash = false;
}

static void dash_walker_reset_subpath(dash_walker_t *dw) {
    dw->idx = 0;
    dw->drawing = true;
    dw->in_dash = false;
    if (dw->pat_total <= 1e-6f) {
        dw->rem = 1e9f;
        return;
    }
    float off = fmodf(dw->dash_offset, dw->pat_total);
    if (off < 0.0f) off += dw->pat_total;
    dw->rem = dw->pat[0];
    while (off >= dw->rem && dw->rem > 0.0f) {
        off -= dw->rem;
        dw->idx = (uint8_t)((dw->idx + 1u) % dw->pat_len_n);
        dw->drawing = !dw->drawing;
        dw->rem = dw->pat[dw->idx];
        while (dw->rem <= 1e-6f) {
            dw->idx = (uint8_t)((dw->idx + 1u) % dw->pat_len_n);
            dw->drawing = !dw->drawing;
            dw->rem = dw->pat[dw->idx];
        }
    }
    dw->rem -= off;
}

static bool dash_emit_pt(svg_interpreter_ctx_t *ctx, uint8_t op, float x, float y) {
    return emit_u8(ctx, op) &&
           emit_q16(ctx, clamp_f_to_q16(x)) &&
           emit_q16(ctx, clamp_f_to_q16(y));
}

static bool dash_advance_segment(dash_walker_t *dw, float x0, float y0, float x1, float y1) {
    float dx = x1 - x0;
    float dy = y1 - y0;
    float seg_len = sqrtf(dx * dx + dy * dy);
    if (seg_len < 1e-5f) return true;

    float inv_len = 1.0f / seg_len;
    float px = x0, py = y0;
    float walked = 0.0f;

    while (walked < seg_len - 1e-5f) {
        float left = seg_len - walked;
        float step = (left < dw->rem) ? left : dw->rem;
        float next_w = walked + step;
        float t = next_w * inv_len;
        float nx = x0 + dx * t;
        float ny = y0 + dy * t;

        if (dw->drawing && step > 1e-5f) {
            if (!dw->in_dash) {
                if (!dash_emit_pt(dw->ctx, IR_OP_MOVE_TO, px, py)) return false;
                dw->in_dash = true;
            }
            if (!dash_emit_pt(dw->ctx, IR_OP_LINE_TO, nx, ny)) return false;
        }

        px = nx;
        py = ny;
        walked = next_w;
        dw->rem -= step;
        if (dw->rem <= 1e-5f) {
            dw->idx = (uint8_t)((dw->idx + 1u) % dw->pat_len_n);
            dw->drawing = !dw->drawing;
            dw->rem = dw->pat[dw->idx];
            if (!dw->drawing) dw->in_dash = false;
            for (uint8_t guard = 0; guard < dw->pat_len_n && dw->rem <= 1e-6f; ++guard) {
                dw->idx = (uint8_t)((dw->idx + 1u) % dw->pat_len_n);
                dw->drawing = !dw->drawing;
                dw->rem = dw->pat[dw->idx];
                if (!dw->drawing) dw->in_dash = false;
            }
        }
    }
    return true;
}

static bool dash_advance_cubic(
    dash_walker_t *dw,
    float x0, float y0,
    float x1, float y1,
    float x2, float y2,
    float x3, float y3
) {
    typedef struct {
        float x0, y0, x1, y1, x2, y2, x3, y3;
        uint8_t depth;
    } dc_item_t;
    dc_item_t stk[16];
    int sp = 1;
    stk[0].x0 = x0; stk[0].y0 = y0;
    stk[0].x1 = x1; stk[0].y1 = y1;
    stk[0].x2 = x2; stk[0].y2 = y2;
    stk[0].x3 = x3; stk[0].y3 = y3;
    stk[0].depth = 0;

    const float tol_sq = 0.0625f;
    while (sp > 0) {
        dc_item_t c = stk[--sp];
        float dx = c.x3 - c.x0;
        float dy = c.y3 - c.y0;
        float d2 = fabsf((c.x1 - c.x3) * dy - (c.y1 - c.y3) * dx);
        float d3 = fabsf((c.x2 - c.x3) * dy - (c.y2 - c.y3) * dx);
        float len_sq = dx * dx + dy * dy;
        bool flat;
        if (len_sq < 1e-6f) {
            float m1 = (c.x1 - c.x0) * (c.x1 - c.x0) + (c.y1 - c.y0) * (c.y1 - c.y0);
            float m2 = (c.x2 - c.x0) * (c.x2 - c.x0) + (c.y2 - c.y0) * (c.y2 - c.y0);
            flat = (m1 <= tol_sq && m2 <= tol_sq);
        } else {
            float d = d2 + d3;
            flat = (d * d <= tol_sq * len_sq);
        }
        if (flat || c.depth >= 8 || sp + 2 > 16) {
            if (!dash_advance_segment(dw, c.x0, c.y0, c.x3, c.y3)) return false;
        } else {
            float x01 = 0.5f * (c.x0 + c.x1), y01 = 0.5f * (c.y0 + c.y1);
            float x12 = 0.5f * (c.x1 + c.x2), y12 = 0.5f * (c.y1 + c.y2);
            float x23 = 0.5f * (c.x2 + c.x3), y23 = 0.5f * (c.y2 + c.y3);
            float x012 = 0.5f * (x01 + x12),  y012 = 0.5f * (y01 + y12);
            float x123 = 0.5f * (x12 + x23),  y123 = 0.5f * (y12 + y23);
            float x0123 = 0.5f * (x012 + x123), y0123 = 0.5f * (y012 + y123);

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
    return true;
}

/* 図形の範囲 (変換前の座標)。box = { x0, y0, x1, y1 } */
static void measure_geom_box(const svg_interpreter_ctx_t *ctx, const fmat2d_t *m,
                             size_t geom_start, size_t geom_end, float box[4]) {
    float det = m->a * m->d - m->b * m->c;
    bool has_inv = (fabsf(det) > 1e-8f);
    float inv_det = has_inv ? (1.0f / det) : 0.0f;
    float lx0 = 1e9f, ly0 = 1e9f, lx1 = -1e9f, ly1 = -1e9f;
    size_t rp = geom_start;
    while (rp < geom_end) {
        uint8_t op = ctx->out_buf[rp++];
        size_t npts = 0u;
        if (op == IR_OP_MOVE_TO || op == IR_OP_LINE_TO) npts = 1u;
        else if (op == IR_OP_QUAD_TO) npts = 2u;
        else if (op == IR_OP_CUBIC_TO) npts = 3u;
        else if (op == IR_OP_CLOSE_PATH) continue;
        else break;
        if (rp + npts * 8u > geom_end) break;
        for (size_t k = 0; k < npts; ++k) {
            q16_16_t qx, qy;
            memcpy(&qx, ctx->out_buf + rp, 4); rp += 4;
            memcpy(&qy, ctx->out_buf + rp, 4); rp += 4;
            float wx = Q16_16_TO_FLOAT(qx);
            float wy = Q16_16_TO_FLOAT(qy);
            float lx = wx, ly = wy;
            if (has_inv) {
                float dx = wx - m->tx;
                float dy = wy - m->ty;
                /* Issue #70: 逆行列は [d -c; -b a] / det (b と c を取り違えると回転時にずれる) */
                lx = ( m->d * dx - m->c * dy) * inv_det;
                ly = (-m->b * dx + m->a * dy) * inv_det;
            }
            if (lx < lx0) lx0 = lx;
            if (lx > lx1) lx1 = lx;
            if (ly < ly0) ly0 = ly;
            if (ly > ly1) ly1 = ly;
        }
    }
    box[0] = lx0; box[1] = ly0; box[2] = lx1; box[3] = ly1;
}

/* op_off に書いたグラデーション命令の位置を埋める */
static SVG_NOINLINE void place_gradient(svg_interpreter_ctx_t *ctx, const svg_grad_entry_t *ge, const fmat2d_t *m,
                                        const float box[4], size_t op_off) {
    /* grad 座標系 -> IR ユーザー空間の変換行列 gm = m * bbox * gradientTransform */
    fmat2d_t gm = (ge->xform_len > 0u) ? parse_transform(ge->xform_str, ge->xform_len) : fmat_identity();
    if ((ge->flags & GRAD_F_USER_SPACE) == 0u) {
        fmat2d_t bb = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
        if (box[0] <= box[2] && box[1] <= box[3]) {
            bb.a = box[2] - box[0];
            bb.d = box[3] - box[1];
            bb.tx = box[0];
            bb.ty = box[1];
            /* 水平・垂直な線は幅か高さが 0。仕様では描かれないが、書いた人の向きで塗れるよう 1 とみなす */
            if (bb.a < 1e-4f) bb.a = 1.0f;
            if (bb.d < 1e-4f) bb.d = 1.0f;
        }
        fmat_mul_to(&gm, &bb, &gm);
    }
    fmat_mul_to(&gm, m, &gm);

    if ((ge->flags & GRAD_F_IS_LINEAR) != 0u) {
        float gx0, gy0, gx1, gy1;
        fmat_apply(&gm, ge->c[0], ge->c[1], &gx0, &gy0);
        fmat_apply(&gm, ge->c[2], ge->c[3], &gx1, &gy1);
        /* Issue #49: 異方性スケール/skew (objectBoundingBox や gradientTransform) でも
         * 等色線が正しく写像されるよう、逆転置行列から終点ベクトル V = g / ||g||^2 を算出 */
        float du = ge->c[2] - ge->c[0];
        float dv = ge->c[3] - ge->c[1];
        float d_len2 = du * du + dv * dv;
        float gdet = gm.a * gm.d - gm.b * gm.c;
        if (d_len2 > 1e-12f && fabsf(gdet) > 1e-12f) {
            float denom = gdet * d_len2;
            float grad_x = ( gm.d * du - gm.b * dv) / denom;
            float grad_y = (-gm.c * du + gm.a * dv) / denom;
            float g2 = grad_x * grad_x + grad_y * grad_y;
            if (g2 > 1e-16f) {
                gx1 = gx0 + grad_x / g2;
                gy1 = gy0 + grad_y / g2;
            }
        }
        q16_16_t q[4] = {
            clamp_f_to_q16(gx0), clamp_f_to_q16(gy0),
            clamp_f_to_q16(gx1), clamp_f_to_q16(gy1)
        };
        memcpy(ctx->out_buf + op_off + 2u, q, sizeof(q));
    } else {
        float cx, cy, fx, fy, px, py, qx, qy;
        fmat_apply(&gm, ge->c[0], ge->c[1], &cx, &cy);
        fmat_apply(&gm, ge->c[3], ge->c[4], &fx, &fy);
        fmat_apply(&gm, ge->c[0] + ge->c[2], ge->c[1], &px, &py);
        fmat_apply(&gm, ge->c[0], ge->c[1] + ge->c[2], &qx, &qy);
        q16_16_t q[8] = {
            clamp_f_to_q16(cx), clamp_f_to_q16(cy),
            clamp_f_to_q16(fx), clamp_f_to_q16(fy),
            clamp_f_to_q16(px - cx), clamp_f_to_q16(py - cy),
            clamp_f_to_q16(qx - cx), clamp_f_to_q16(qy - cy)
        };
        memcpy(ctx->out_buf + op_off + 2u, q, sizeof(q));
    }
}

static void patch_gradients_from_geom(
    svg_interpreter_ctx_t *ctx,
    const svg_grad_table_t *grads,
    const svg_state_t *st,
    size_t paint_start,
    size_t geom_start,
    size_t geom_end
) {
    const bool fill = st->has_fill && has_gradient(grads, st->fill_grad_idx) && paint_start < geom_start;
    const bool stroke = ctx->stroke_grad_off > 0u;
    if (!fill && !stroke) return;
    float box[4];
    measure_geom_box(ctx, &st->xform, geom_start, geom_end, box);
    if (fill) place_gradient(ctx, &grads->entries[st->fill_grad_idx], &st->xform, box, paint_start);
    if (stroke) place_gradient(ctx, &grads->entries[st->stroke_grad_idx], &st->xform, box, ctx->stroke_grad_off);
}


/* =========================================================================
 * 形のアニメーション (d / points / x1..y2 / rx,ry) と stroke-dashoffset
 *
 * 公理3 のとおり再コンパイルせずに形を動かすため、値ごとの形を「元の形との差分」として
 * IR_OP_PATH_MORPH に並べておき、再生時は混合係数だけを IR_PKT_NODE_PATH で送る。
 * ========================================================================= */
typedef enum {
    GEOM_PATH,
    GEOM_POLYLINE,
    GEOM_POLYGON,
    GEOM_LINE,
    GEOM_ELLIPSE,
    GEOM_CIRCLE                         /* g[4] (rx) が r。ry は見ない */
} geom_kind_t;

typedef struct {
    geom_kind_t kind;
    const char *str;                    /* d / points */
    size_t      len;
    float       cx, cy;                 /* ellipse の中心 */
    float       g[SVG_ANIM_GEOM_ATTRS]; /* x1, y1, x2, y2, rx, ry */
} shape_geom_t;

static bool emit_shape_geom(svg_interpreter_ctx_t *ctx, const fmat2d_t *m, const shape_geom_t *sg) {
    switch (sg->kind) {
        case GEOM_PATH:
            return compile_path_d(ctx, m, sg->str, sg->len);
        case GEOM_POLYLINE:
        case GEOM_POLYGON: {
            const char *p = sg->str, *e = sg->str + sg->len;
            float x, y;
            bool first = true;
            while (parse_float_token(&p, e, &x) && parse_float_token(&p, e, &y)) {
                if (!(first ? emit_move_to(ctx, m, x, y) : emit_line_to(ctx, m, x, y))) return false;
                first = false;
            }
            return first || sg->kind == GEOM_POLYLINE || emit_u8(ctx, IR_OP_CLOSE_PATH);
        }
        case GEOM_LINE:
            return emit_move_to(ctx, m, sg->g[0], sg->g[1]) && emit_line_to(ctx, m, sg->g[2], sg->g[3]);
        case GEOM_ELLIPSE:
        case GEOM_CIRCLE: {
            float cx = sg->cx, cy = sg->cy, rx = sg->g[4];
            float ry = (sg->kind == GEOM_CIRCLE) ? rx : sg->g[5];
            float kx = rx * 0.5522847498f, ky = ry * 0.5522847498f;
            return emit_move_to(ctx, m, cx + rx, cy) &&
                   emit_cubic_to(ctx, m, cx + rx, cy + ky, cx + kx, cy + ry, cx, cy + ry) &&
                   emit_cubic_to(ctx, m, cx - kx, cy + ry, cx - rx, cy + ky, cx - rx, cy) &&
                   emit_cubic_to(ctx, m, cx - rx, cy - ky, cx - kx, cy - ry, cx, cy - ry) &&
                   emit_cubic_to(ctx, m, cx + kx, cy - ry, cx + rx, cy - ky, cx + rx, cy) &&
                   emit_u8(ctx, IR_OP_CLOSE_PATH);
        }
    }
    return false;
}

/* 出力済みの絶対座標ジオメトリ 1 命令の点数。ジオメトリ以外は -1 */
static int geom_op_points(uint8_t op) {
    switch (op) {
        case IR_OP_MOVE_TO:
        case IR_OP_LINE_TO:    return 1;
        case IR_OP_CUBIC_TO:   return 3;
        case IR_OP_CLOSE_PATH: return 0;
        default:               return -1;
    }
}

static void read_geom_pts(const uint8_t *ir, size_t pos, int n, float out[6]) {
    for (int i = 0; i < n * 2; ++i) {
        q16_16_t q;
        memcpy(&q, ir + pos + (size_t)i * 4u, 4u);
        out[i] = Q16_16_TO_FLOAT(q);
    }
}

/* pathLength 用: 出力済みジオメトリの全長 (三次ベジェは 16 分割の折れ線) */
static float measure_geom_length(const uint8_t *ir, size_t pos, size_t end) {
    float cx = 0.0f, cy = 0.0f, sx = 0.0f, sy = 0.0f, total = 0.0f;
    while (pos < end) {
        uint8_t op = ir[pos++];
        int n = geom_op_points(op);
        if (n < 0 || pos + (size_t)n * 8u > end) break;
        float v[6];
        read_geom_pts(ir, pos, n, v);
        pos += (size_t)n * 8u;
        if (op == IR_OP_MOVE_TO) {
            cx = sx = v[0]; cy = sy = v[1];
        } else if (op == IR_OP_CUBIC_TO) {
            float px = cx, py = cy;
            for (int i = 1; i <= 16; ++i) {
                float t = (float)i / 16.0f, u = 1.0f - t;
                float b0 = u * u * u, b1 = 3.0f * u * u * t, b2 = 3.0f * u * t * t, b3 = t * t * t;
                float x = b0 * cx + b1 * v[0] + b2 * v[2] + b3 * v[4];
                float y = b0 * cy + b1 * v[1] + b2 * v[3] + b3 * v[5];
                total += sqrtf((x - px) * (x - px) + (y - py) * (y - py));
                px = x; py = y;
            }
            cx = v[4]; cy = v[5];
        } else {
            float x = (op == IR_OP_CLOSE_PATH) ? sx : v[0];
            float y = (op == IR_OP_CLOSE_PATH) ? sy : v[1];
            total += sqrtf((x - cx) * (x - cx) + (y - cy) * (y - cy));
            cx = x; cy = y;
        }
    }
    return total;
}

/* stroke-dasharray / stroke-dashoffset の 1 が、パス座標系でいくつになるか */
static float dash_unit_scale(const svg_interpreter_ctx_t *ctx, const svg_state_t *st, float stroke_scale,
                             size_t geom_start, size_t geom_end) {
    if (st->path_length <= 0.0f) return stroke_scale;
    float len = measure_geom_length(ctx->out_buf, geom_start, geom_end);
    return (len > 0.0f) ? (len / st->path_length) : stroke_scale;
}

static bool finalize_shape_path(
    svg_interpreter_ctx_t *ctx,
    const svg_grad_table_t *grads,
    const svg_state_t *st,
    float stroke_scale,
    size_t paint_start,
    size_t geom_start
) {
    size_t geom_end = ctx->out_len;
    patch_gradients_from_geom(ctx, grads, st, paint_start, geom_start, geom_end);

    bool is_dashed = (st->has_stroke && st->stroke_width > 0.0f && st->dash_count > 0u);
    if (!is_dashed) {
        return emit_u8(ctx, IR_OP_DRAW_PATH);
    }

    if (st->has_fill) {
        size_t stroke_off = 0u;
        if (ctx->out_buf[paint_start] == IR_OP_SET_FILL) {
            stroke_off = paint_start + 6u;
        } else if (ctx->out_buf[paint_start] == IR_OP_SET_FILL_GRAD && paint_start + 19u <= geom_start) {
            uint8_t sc = ctx->out_buf[paint_start + 18u];
            stroke_off = paint_start + 19u + (size_t)sc * 8u;
        } else if (ctx->out_buf[paint_start] == IR_OP_SET_FILL_RADIAL_GRAD && paint_start + 35u <= geom_start) {
            uint8_t sc = ctx->out_buf[paint_start + 34u];
            stroke_off = paint_start + 35u + (size_t)sc * 8u;
        }
        if (stroke_off > 0u && stroke_off + 9u <= geom_start && ctx->out_buf[stroke_off] == IR_OP_SET_STROKE) {
            uint32_t zero_u32 = 0u;
            q16_16_t zero_q16 = 0;
            memcpy(ctx->out_buf + stroke_off + 1u, &zero_u32, 4);
            memcpy(ctx->out_buf + stroke_off + 5u, &zero_q16, 4);
        }
        if (!emit_u8(ctx, IR_OP_DRAW_PATH)) return false;
    }

    size_t dash_start = ctx->out_len;
    svg_state_t st_stroke_only = *st;
    st_stroke_only.has_fill = false;
    st_stroke_only.fill_grad_idx = -1;
    if (!st->has_fill) ctx->last_stroke_cap = 0xFFu; /* 先に書いた分は下で消すので、線の端の形も書き直す */
    if (!emit_paint_state(ctx, grads, &st_stroke_only, stroke_scale)) return false;
    patch_gradients_from_geom(ctx, grads, &st_stroke_only, dash_start, geom_start, geom_end);

    dash_walker_t dw;
    dash_walker_init(&dw, ctx, st, dash_unit_scale(ctx, st, stroke_scale, geom_start, geom_end));

    float cx = 0.0f, cy = 0.0f, sx = 0.0f, sy = 0.0f;
    bool has_sub = false;
    size_t rp = geom_start;
    while (rp < geom_end) {
        uint8_t op = ctx->out_buf[rp++];
        if (op == IR_OP_MOVE_TO && rp + 8u <= geom_end) {
            q16_16_t qx, qy;
            memcpy(&qx, ctx->out_buf + rp, 4); rp += 4;
            memcpy(&qy, ctx->out_buf + rp, 4); rp += 4;
            cx = sx = Q16_16_TO_FLOAT(qx);
            cy = sy = Q16_16_TO_FLOAT(qy);
            has_sub = true;
            dash_walker_reset_subpath(&dw);
        } else if (op == IR_OP_LINE_TO && rp + 8u <= geom_end) {
            q16_16_t qx, qy;
            memcpy(&qx, ctx->out_buf + rp, 4); rp += 4;
            memcpy(&qy, ctx->out_buf + rp, 4); rp += 4;
            float nx = Q16_16_TO_FLOAT(qx);
            float ny = Q16_16_TO_FLOAT(qy);
            if (!has_sub) {
                cx = sx = nx; cy = sy = ny; has_sub = true;
                dash_walker_reset_subpath(&dw);
            } else {
                if (!dash_advance_segment(&dw, cx, cy, nx, ny)) return false;
                cx = nx; cy = ny;
            }
        } else if (op == IR_OP_CUBIC_TO && rp + 24u <= geom_end) {
            q16_16_t qx1, qy1, qx2, qy2, qx3, qy3;
            memcpy(&qx1, ctx->out_buf + rp, 4); rp += 4;
            memcpy(&qy1, ctx->out_buf + rp, 4); rp += 4;
            memcpy(&qx2, ctx->out_buf + rp, 4); rp += 4;
            memcpy(&qy2, ctx->out_buf + rp, 4); rp += 4;
            memcpy(&qx3, ctx->out_buf + rp, 4); rp += 4;
            memcpy(&qy3, ctx->out_buf + rp, 4); rp += 4;
            float x1 = Q16_16_TO_FLOAT(qx1), y1 = Q16_16_TO_FLOAT(qy1);
            float x2 = Q16_16_TO_FLOAT(qx2), y2 = Q16_16_TO_FLOAT(qy2);
            float x3 = Q16_16_TO_FLOAT(qx3), y3 = Q16_16_TO_FLOAT(qy3);
            if (!has_sub) {
                cx = sx = x3; cy = sy = y3; has_sub = true;
                dash_walker_reset_subpath(&dw);
            } else {
                if (!dash_advance_cubic(&dw, cx, cy, x1, y1, x2, y2, x3, y3)) return false;
                cx = x3; cy = y3;
            }
        } else if (op == IR_OP_CLOSE_PATH) {
            if (has_sub) {
                if (!dash_advance_segment(&dw, cx, cy, sx, sy)) return false;
                cx = sx; cy = sy;
            }
        } else {
            break;
        }
    }
    if (!emit_u8(ctx, IR_OP_DRAW_PATH)) return false;

    if (!st->has_fill) {
        size_t dash_bytes = ctx->out_len - dash_start;
        memmove(ctx->out_buf + paint_start, ctx->out_buf + dash_start, dash_bytes);
        ctx->out_len = paint_start + dash_bytes;
    }
    return true;
}

static bool is_kinsoku_head(uint32_t cp) {
    switch (cp) {
        case 0x3001u: /* 、 */
        case 0x3002u: /* 。 */
        case 0xFF0Cu: /* ， */
        case 0xFF0Eu: /* ． */
        case 0xFF01u: /* ！ */
        case 0xFF1Fu: /* ？ */
        case 0xFF1Au: /* ： */
        case 0xFF1Bu: /* ； */
        case 0x30FBu: /* ・ */
        case 0x30FCu: /* ー */
        case 0x300Du: /* 」 */
        case 0x300Fu: /* 』 */
        case 0xFF09u: /* ） */
        case 0x3011u: /* 】 */
        case 0x3015u: /* 〕 */
        case 0x3009u: /* 〉 */
        case 0x300Bu: /* 》 */
        case 0x3041u: case 0x3043u: case 0x3045u: case 0x3047u: case 0x3049u: /* ぁぃぅぇぉ */
        case 0x3063u: case 0x3083u: case 0x3085u: case 0x3087u: case 0x308Eu: /* っゃゅょゎ */
        case 0x30A1u: case 0x30A3u: case 0x30A5u: case 0x30A7u: case 0x30A9u: /* ァィゥェォ */
        case 0x30C3u: case 0x30E3u: case 0x30E5u: case 0x30E7u: case 0x30EEu: /* ッャュョヮ */
        case 0x30F5u: case 0x30F6u: /* ヵヶ */
        case '.': case ',': case '!': case '?': case ':': case ';':
        case ')': case ']': case '}': case '%':
        case 0x00B0u: case 0x2103u: /* ° ℃ */
            return true;
        default:
            return false;
    }
}

static bool is_word_token_cp(uint32_t cp) {
    if (cp >= '0' && cp <= '9') return true;
    if (cp >= 'A' && cp <= 'Z') return true;
    if (cp >= 'a' && cp <= 'z') return true;
    if (cp == '_' || cp == '-' || cp == '.' || cp == '%' ||
        cp == 0x03A9u || cp == 0x2126u || cp == 0x00B5u || cp == 0x03BCu) return true; /* Ω µ μ */
    return false;
}

static bool emit_text_slice(
    svg_interpreter_ctx_t *ctx,
    const svg_grad_table_t *grads,
    svg_state_t *st,
    const char *txt,
    const char *end,
    float start_x,
    float start_y,
    bool apply_anchor,
    float *out_pen_x
) {
    if (!ctx->glyph_provider || txt >= end) {
        if (out_pen_x) *out_pen_x = start_x;
        return true;
    }

    float total_adv = 0.0f;
    if (apply_anchor && st->text_anchor != SVG_ANCHOR_START) {
        const char *mp = txt;
        uint32_t cp = 0;
        while (decode_next_xml_codepoint(&mp, end, &cp)) {
            if (cp == '\n' || cp == '\r') continue;
            float adv = 0.0f;
            if (ctx->glyph_provider(cp, st->font_size, NULL, NULL, &adv, ctx->glyph_user_arg)) {
                total_adv += adv + st->letter_spacing;
            }
        }
    }

    float pen_x = start_x;
    if (apply_anchor) {
        if (st->text_anchor == SVG_ANCHOR_MIDDLE) pen_x -= total_adv * 0.5f;
        else if (st->text_anchor == SVG_ANCHOR_END) pen_x -= total_adv;
    }
    float pen_y = start_y + (float)st->baseline_pct * 0.01f * st->font_size - st->baseline_shift;

    float stroke_scale = fmat_avg_scale(&st->xform);
    if (stroke_scale < 1e-4f) stroke_scale = 1.0f;

    size_t run_save_len = ctx->out_len;
    if (!emit_paint_state(ctx, grads, st, stroke_scale)) return false;
    if (st->has_fill && has_gradient(grads, st->fill_grad_idx)) {
        place_gradient(ctx, &grads->entries[st->fill_grad_idx], &st->xform, ctx->text_box, run_save_len);
    }
    if (ctx->stroke_grad_off > 0u) {
        place_gradient(ctx, &grads->entries[st->stroke_grad_idx], &st->xform, ctx->text_box, ctx->stroke_grad_off);
    }
    bool run_emitted_any = false;

    q16_16_t fs_q16 = clamp_f_to_q16(st->font_size);
    q16_16_t ma_q16 = clamp_f_to_q16(st->xform.a);
    q16_16_t mb_q16 = clamp_f_to_q16(st->xform.b);
    q16_16_t mc_q16 = clamp_f_to_q16(st->xform.c);
    q16_16_t md_q16 = clamp_f_to_q16(st->xform.d);

    const char *p = txt;
    uint32_t cp = 0;
    const bool collapse = st->text_inline_size <= 0.0f;
    while (decode_next_xml_codepoint(&p, end, &cp)) {
        if (collapse) {
            /* 続く空白・改行は 1 つの空白にまとめる (タグをまたいでも) */
            bool ws = cp == ' ' || cp == '\t' || cp == '\n' || cp == '\r';
            if (ws && st->text_space) continue;
            st->text_space = ws;
            if (ws) cp = ' ';
        } else if (cp == '\n' || cp == '\r') {
            continue;
        }
        float base_x = st->xform.a * pen_x + st->xform.c * pen_y + st->xform.tx;
        float base_y = st->xform.b * pen_x + st->xform.d * pen_y + st->xform.ty;
        q16_16_t qbase_x = clamp_f_to_q16(base_x);
        q16_16_t qbase_y = clamp_f_to_q16(base_y);

        int hit = -1;
        for (size_t ci = 0; ci < ctx->glyph_cache_count; ++ci) {
            if (ctx->glyph_cache[ci].codepoint == cp &&
                ctx->glyph_cache[ci].font_size_q16 == fs_q16 &&
                ctx->glyph_cache[ci].a == ma_q16 &&
                ctx->glyph_cache[ci].b == mb_q16 &&
                ctx->glyph_cache[ci].c == mc_q16 &&
                ctx->glyph_cache[ci].d == md_q16) {
                hit = (int)ci;
                break;
            }
        }
        if (hit >= 0) {
            q16_16_t dx = (q16_16_t)((int64_t)qbase_x - (int64_t)ctx->glyph_cache[hit].origin_x);
            q16_16_t dy = (q16_16_t)((int64_t)qbase_y - (int64_t)ctx->glyph_cache[hit].origin_y);
            if (!emit_u8(ctx, IR_OP_REPLAY_PATH) ||
                !emit_u16(ctx, ctx->glyph_cache[hit].start_off) ||
                !emit_u16(ctx, ctx->glyph_cache[hit].byte_len) ||
                !emit_q16(ctx, dx) ||
                !emit_q16(ctx, dy) ||
                !emit_u8(ctx, IR_OP_DRAW_PATH)) {
                return false;
            }
            run_emitted_any = true;
            pen_x += ctx->glyph_cache[hit].advance + st->letter_spacing;
            continue;
        }

        fmat2d_t pen_t = { 1.0f, 0.0f, 0.0f, 1.0f, pen_x, pen_y };
        glyph_emit_ctx_t gctx;
        gctx.ctx = ctx;
        gctx.m = fmat_mul(st->xform, pen_t);
        gctx.ir_cur_x = 0;
        gctx.ir_cur_y = 0;
        gctx.ir_start_x = 0;
        gctx.ir_start_y = 0;
        gctx.has_cur = false;
        gctx.emitted_any = false;

        size_t glyph_start_off = ctx->out_len;
        float adv = 0.0f;
        bool ok = ctx->glyph_provider(cp, st->font_size, &k_glyph_sink, &gctx, &adv, ctx->glyph_user_arg);
        if (ctx->last_error == SVG_ERR_IR_OVERFLOW) return false;
        if (ok && gctx.emitted_any) {
            if (!emit_u8(ctx, IR_OP_DRAW_PATH)) return false;
            run_emitted_any = true;
            size_t glyph_byte_len = ctx->out_len - 1u - glyph_start_off;
            if (glyph_byte_len > 0u && glyph_byte_len <= 0xFFFFu &&
                ctx->glyph_cache_count < SVG_MAX_GLYPH_CACHE) {
                size_t idx = ctx->glyph_cache_count++;
                ctx->glyph_cache[idx].codepoint = cp;
                ctx->glyph_cache[idx].font_size_q16 = fs_q16;
                ctx->glyph_cache[idx].a = ma_q16;
                ctx->glyph_cache[idx].b = mb_q16;
                ctx->glyph_cache[idx].c = mc_q16;
                ctx->glyph_cache[idx].d = md_q16;
                ctx->glyph_cache[idx].origin_x = qbase_x;
                ctx->glyph_cache[idx].origin_y = qbase_y;
                ctx->glyph_cache[idx].start_off = (uint16_t)glyph_start_off;
                ctx->glyph_cache[idx].byte_len = (uint16_t)glyph_byte_len;
                ctx->glyph_cache[idx].advance = adv;
            }
        }
        if (ok) pen_x += adv + st->letter_spacing;
    }

    if (!run_emitted_any) {
        ctx->out_len = run_save_len;
        ctx->last_stroke_cap = 0xFFu;
    }
    if (out_pen_x) *out_pen_x = pen_x;
    return true;
}

static SVG_NOINLINE bool emit_wrapped_text_run(
    svg_interpreter_ctx_t *ctx,
    const svg_grad_table_t *grads,
    svg_state_t *st,
    const char *txt,
    const char *end
) {
    float line_h = (st->text_line_height > 0.0f) ? st->text_line_height : (st->font_size * 1.35f);
    float origin_x = st->text_origin_x;
    float max_w = st->text_inline_size;

    float cur_x = st->text_x;
    float cur_y = st->text_y;
    float cur_w = (cur_x > origin_x) ? (cur_x - origin_x) : 0.0f;
    bool line_has_anchor = (cur_w <= 1e-4f);

    const char *line_s = txt;
    const char *p = txt;
    const char *last_brk_end = NULL;
    const char *last_brk_next = NULL;
    uint32_t prev_cp = 0u;
    const char *prev_char_s = txt;

    while (p < end) {
        const char *char_s = p;
        uint32_t cp = 0u;
        if (!decode_next_xml_codepoint(&p, end, &cp)) break;
        if (cp == '\r') continue;

        if (cp == '\n') {
            float dummy_px = cur_x;
            if (!emit_text_slice(ctx, grads, st, line_s, char_s, cur_x, cur_y, line_has_anchor, &dummy_px)) return false;
            cur_x = origin_x;
            cur_y += line_h;
            cur_w = 0.0f;
            line_has_anchor = true;
            line_s = p;
            last_brk_end = NULL;
            last_brk_next = NULL;
            prev_cp = 0u;
            prev_char_s = p;
            continue;
        }

        if (prev_cp != 0u && !is_kinsoku_head(cp)) {
            if (prev_cp == ' ' || prev_cp == '\t') {
                last_brk_end = prev_char_s;
                last_brk_next = char_s;
            } else if (!(is_word_token_cp(prev_cp) && is_word_token_cp(cp))) {
                last_brk_end = char_s;
                last_brk_next = char_s;
            }
        }

        float adv = 0.0f;
        (void)ctx->glyph_provider(cp, st->font_size, NULL, NULL, &adv, ctx->glyph_user_arg);
        adv += st->letter_spacing;

        if (cur_w + adv > max_w + 1e-4f && char_s > line_s) {
            const char *emit_end = char_s;
            const char *next_start = char_s;
            if (last_brk_next && last_brk_next > line_s) {
                emit_end = last_brk_end;
                next_start = last_brk_next;
            }
            while (emit_end > line_s && (emit_end[-1] == ' ' || emit_end[-1] == '\t')) emit_end--;
            float dummy_px = cur_x;
            if (!emit_text_slice(ctx, grads, st, line_s, emit_end, cur_x, cur_y, line_has_anchor, &dummy_px)) return false;

            cur_x = origin_x;
            cur_y += line_h;
            cur_w = 0.0f;
            line_has_anchor = true;
            while (next_start < end && (*next_start == ' ' || *next_start == '\t')) next_start++;
            line_s = next_start;
            p = next_start;
            last_brk_end = NULL;
            last_brk_next = NULL;
            prev_cp = 0u;
            prev_char_s = next_start;
            continue;
        }

        cur_w += adv;
        prev_cp = cp;
        prev_char_s = char_s;
    }

    if (line_s < end) {
        float out_px = cur_x;
        if (!emit_text_slice(ctx, grads, st, line_s, end, cur_x, cur_y, line_has_anchor, &out_px)) return false;
        st->text_x = out_px;
    } else {
        st->text_x = cur_x;
    }
    st->text_y = cur_y;
    return true;
}

static SVG_NOINLINE bool emit_text_run(
    svg_interpreter_ctx_t *ctx,
    const svg_grad_table_t *grads,
    svg_state_t *st,
    const char *txt,
    size_t txt_len
) {
    if (!ctx->glyph_provider || st->skip_render || st->hidden || txt_len == 0) return true;

    if (st->text_inline_size > 0.0f) {
        while (txt_len > 0 && isspace((unsigned char)*txt)) { txt++; txt_len--; }
        while (txt_len > 0 && isspace((unsigned char)txt[txt_len - 1])) { txt_len--; }
        return txt_len == 0 || emit_wrapped_text_run(ctx, grads, st, txt, txt + txt_len);
    }

    const char *end = txt + txt_len;
    float pen_x = st->text_x;
    if (!emit_text_slice(ctx, grads, st, txt, end, st->text_x, st->text_y, false, &pen_x)) return false;
    st->text_x = pen_x;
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
    ctx->last_error = SVG_OK;
    ctx->glyph_provider = NULL;
    ctx->glyph_user_arg = NULL;
    ctx->id_count = 0;
    ctx->link_count = 0;
    ctx->glyph_cache_count = 0;
    ctx->anim_timeline = NULL;
    ctx->filter_count = 0u;
    ctx->effect_count = 0u;
    ctx->fx.anim_key = NULL;
    ctx->arc_fixed_segs = false;
    ctx->last_stroke_cap = IR_LINECAP_BUTT;
    ctx->last_stroke_join = IR_LINEJOIN_MITER;
    ctx->last_miter_limit = FLOAT_TO_Q16_16(4.0f);
}

void svg_interpreter_set_anim_timeline(
    svg_interpreter_ctx_t *ctx,
    svg_anim_timeline_t *timeline
) {
    if (!ctx) return;
    ctx->anim_timeline = timeline;
}

void svg_interpreter_set_glyph_provider(
    svg_interpreter_ctx_t *ctx,
    svg_glyph_provider_fn provider,
    void *user_arg
) {
    if (!ctx) return;
    ctx->glyph_provider = provider;
    ctx->glyph_user_arg = user_arg;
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

/* =========================================================================
 * Issue #29: <animate> / <animateTransform> / <set> パース & タイムライン登録
 * ========================================================================= */
static bool is_anim_tag(const char *tag, size_t len) {
    return STREQ_CI_LIT(tag, len, "animate") ||
           STREQ_CI_LIT(tag, len, "animateTransform") ||
           STREQ_CI_LIT(tag, len, "animateMotion") ||
           STREQ_CI_LIT(tag, len, "set");
}

/* 開きタグ直後から閉じタグまでを軽量走査し、直下に <animate*>/<set> 子要素があるか判定 */
static bool element_has_direct_anim_child(const char *p, const char *end, bool *out_has_opacity) {
    if (out_has_opacity) *out_has_opacity = false;
    bool found_any = false;
    int depth = 0;
    while (p < end) {
        const char *lt = (const char *)memchr(p, '<', (size_t)(end - p));
        if (!lt) return false;
        p = lt + 1;
        if (p >= end) return false;
        if (*p == '!') {
            if ((size_t)(end - p) >= 3u && p[1] == '-' && p[2] == '-') {
                p += 3;
                while (p + 2 < end && !(p[0] == '-' && p[1] == '-' && p[2] == '>')) p++;
                p = (p + 2 < end) ? (p + 3) : end;
            } else {
                const char *gt = (const char *)memchr(p, '>', (size_t)(end - p));
                p = gt ? (gt + 1) : end;
            }
            continue;
        }
        if (*p == '?') {
            const char *gt = (const char *)memchr(p, '>', (size_t)(end - p));
            p = gt ? (gt + 1) : end;
            continue;
        }
        bool closing = false;
        if (*p == '/') {
            closing = true;
            p++;
        }
        while (p < end && isspace((unsigned char)*p)) p++;
        const char *ts = p;
        while (p < end && !isspace((unsigned char)*p) && *p != '>' && *p != '/') p++;
        size_t tlen = (size_t)(p - ts);
        const char *attr_s = p;

        /* タグ終端 '>' を引用符考慮で探す */
        bool self_close = false;
        while (p < end && *p != '>') {
            if (*p == '"' || *p == '\'') {
                char q = *p++;
                while (p < end && *p != q) p++;
                if (p < end) p++;
                continue;
            }
            if (*p == '/' && p + 1 < end && p[1] == '>') {
                self_close = true;
                p++;
                break;
            }
            p++;
        }
        const char *attr_e = p;
        if (p < end && *p == '>') p++;

        if (closing) {
            if (depth == 0) return found_any; /* 自身の閉じタグ到達 */
            depth--;
        } else {
            if (depth == 0 && is_anim_tag(ts, tlen)) {
                found_any = true;
                if (out_has_opacity && !*out_has_opacity) {
                    const char *q = attr_s;
                    while (q + 9 <= attr_e) {
                        if ((q[0] == '"' || q[0] == '\'') &&
                            STREQ_CI_LIT(q + 1, 7, "opacity") &&
                            q[8] == q[0]) {
                            *out_has_opacity = true;
                            break;
                        }
                        q++;
                    }
                }
                if (!out_has_opacity || *out_has_opacity) return true;
            }
            if (!self_close) depth++;
        }
    }
    return found_any;
}

static bool parse_anim_time_ms(const char *s, size_t len, float *out_ms) {
    while (len > 0 && isspace((unsigned char)*s)) { s++; len--; }
    while (len > 0 && isspace((unsigned char)s[len - 1])) { len--; }
    if (len == 0) return false;

    /* clock-value: mm:ss(.f) または hh:mm:ss(.f) */
    const char *colon = (const char *)memchr(s, ':', len);
    if (colon) {
        const char *p = s;
        const char *e = s + len;
        float a = 0.0f, b = 0.0f, c = 0.0f;
        if (!parse_float_token(&p, e, &a)) return false;
        if (p >= e || *p != ':') return false;
        p++;
        if (!parse_float_token(&p, e, &b)) return false;
        if (p < e && *p == ':') {
            p++;
            if (!parse_float_token(&p, e, &c)) return false;
            *out_ms = (a * 3600.0f + b * 60.0f + c) * 1000.0f;
        } else {
            *out_ms = (a * 60.0f + b) * 1000.0f;
        }
        return true;
    }

    const char *p = s;
    const char *e = s + len;
    float v = 0.0f;
    if (!parse_float_token(&p, e, &v)) return false;
    while (p < e && isspace((unsigned char)*p)) p++;
    size_t ulen = (size_t)(e - p);
    if (ulen == 2 && (p[0] == 'm' || p[0] == 'M') && (p[1] == 's' || p[1] == 'S')) {
        *out_ms = v;
    } else if (ulen == 3 && (p[0] == 'm' || p[0] == 'M') && (p[1] == 'i' || p[1] == 'I') && (p[2] == 'n' || p[2] == 'N')) {
        *out_ms = v * 60000.0f;
    } else if (ulen == 1 && (p[0] == 'h' || p[0] == 'H')) {
        *out_ms = v * 3600000.0f;
    } else {
        /* 's' または無単位は秒扱い */
        *out_ms = v * 1000.0f;
    }
    return true;
}

static bool parse_anim_key_value(
    const char *s,
    size_t len,
    svg_anim_prop_t prop,
    const svg_grad_table_t *grads,
    float vb_ref,
    float out[4],
    uint8_t *out_arity
) {
    while (len > 0 && isspace((unsigned char)*s)) { s++; len--; }
    while (len > 0 && isspace((unsigned char)s[len - 1])) { len--; }
    if (len == 0) return false;
    out[0] = out[1] = out[2] = out[3] = 0.0f;

    switch (prop) {
        case SVG_ANIM_ATTR_FILL:
        case SVG_ANIM_ATTR_STROKE: {
            uint32_t rgba = 0u;
            bool is_none = false;
            if (!parse_paint(s, len, grads, &rgba, &is_none)) return false;
            if (is_none) rgba = 0u;
            out[0] = (float)((rgba >> 24) & 0xFFu);
            out[1] = (float)((rgba >> 16) & 0xFFu);
            out[2] = (float)((rgba >> 8)  & 0xFFu);
            out[3] = (float)(rgba & 0xFFu);
            *out_arity = 4u;
            return true;
        }
        case SVG_ANIM_ATTR_VISIBILITY: {
            bool vis = !(STREQ_CI_LIT(s, len, "hidden") ||
                         STREQ_CI_LIT(s, len, "collapse") ||
                         STREQ_CI_LIT(s, len, "none"));
            out[0] = vis ? 1.0f : 0.0f;
            *out_arity = 1u;
            return true;
        }
        case SVG_ANIM_XFORM_TRANSLATE:
        case SVG_ANIM_XFORM_ROTATE:
        case SVG_ANIM_XFORM_SCALE:
        case SVG_ANIM_XFORM_SKEWX:
        case SVG_ANIM_XFORM_SKEWY: {
            const char *p = s;
            const char *e = s + len;
            uint8_t cnt = 0u;
            while (cnt < 3u && parse_float_token(&p, e, &out[cnt])) {
                cnt++;
            }
            if (cnt == 0u) return false;
            *out_arity = cnt;
            return true;
        }
        default: {
            const char *lp = s;
            float v = 0.0f;
            if (!parse_length_token(&lp, s + len, vb_ref, &v)) return false;
            out[0] = v;
            *out_arity = 1u;
            return true;
        }
    }
}

static void get_anim_base_value(
    const svg_anim_node_t *nd,
    svg_anim_prop_t prop,
    float out[4],
    uint8_t *out_arity
) {
    out[0] = out[1] = out[2] = out[3] = 0.0f;
    *out_arity = 1u;
    switch (prop) {
        case SVG_ANIM_XFORM_TRANSLATE: out[0] = 0.0f; out[1] = 0.0f; *out_arity = 2u; break;
        case SVG_ANIM_XFORM_ROTATE:    out[0] = 0.0f; *out_arity = 1u; break;
        case SVG_ANIM_XFORM_SCALE:     out[0] = 1.0f; out[1] = 1.0f; *out_arity = 2u; break;
        case SVG_ANIM_XFORM_SKEWX:
        case SVG_ANIM_XFORM_SKEWY:     out[0] = 0.0f; *out_arity = 1u; break;
        case SVG_ANIM_ATTR_X:          out[0] = nd->base_pos_x; break;
        case SVG_ANIM_ATTR_Y:          out[0] = nd->base_pos_y; break;
        case SVG_ANIM_ATTR_R:          out[0] = nd->base_r; break;
        case SVG_ANIM_ATTR_WIDTH:      out[0] = nd->base_w; break;
        case SVG_ANIM_ATTR_HEIGHT:     out[0] = nd->base_h; break;
        case SVG_ANIM_ATTR_FILL:
            out[0] = (float)((nd->base_fill_rgba >> 24) & 0xFFu);
            out[1] = (float)((nd->base_fill_rgba >> 16) & 0xFFu);
            out[2] = (float)((nd->base_fill_rgba >> 8)  & 0xFFu);
            out[3] = (float)(nd->base_fill_rgba & 0xFFu);
            *out_arity = 4u;
            break;
        case SVG_ANIM_ATTR_STROKE:
            out[0] = (float)((nd->base_stroke_rgba >> 24) & 0xFFu);
            out[1] = (float)((nd->base_stroke_rgba >> 16) & 0xFFu);
            out[2] = (float)((nd->base_stroke_rgba >> 8)  & 0xFFu);
            out[3] = (float)(nd->base_stroke_rgba & 0xFFu);
            *out_arity = 4u;
            break;
        case SVG_ANIM_ATTR_STROKE_WIDTH:   out[0] = nd->base_stroke_width; break;
        case SVG_ANIM_ATTR_OPACITY:        out[0] = nd->base_opacity; break;
        case SVG_ANIM_ATTR_FILL_OPACITY:   out[0] = nd->base_fill_opacity; break;
        case SVG_ANIM_ATTR_STROKE_OPACITY: out[0] = nd->base_stroke_opacity; break;
        case SVG_ANIM_ATTR_VISIBILITY:     out[0] = nd->base_visible ? 1.0f : 0.0f; break;
        case SVG_ANIM_PATH_X1:
        case SVG_ANIM_PATH_Y1:
        case SVG_ANIM_PATH_X2:
        case SVG_ANIM_PATH_Y2:
        case SVG_ANIM_PATH_RX:
        case SVG_ANIM_PATH_RY:             out[0] = nd->base_geom[prop - SVG_ANIM_PATH_X1]; break;
        case SVG_ANIM_PATH_DASHOFFSET:     out[0] = nd->base_dash_offset; break;
        default: break;
    }
}

/* Issue #43: 静的 id 付き要素が <animate>/<animateTransform>/<set> の href="#id" 対象か確認 */
static bool svg_has_anim_href_for_id(const char *xml, size_t xml_len, const char *id, size_t id_len, bool *out_has_opacity) {
    if (out_has_opacity) *out_has_opacity = false;
    bool found = false;
    if (!xml || !id || id_len == 0u || xml_len < id_len + 8u) return false;
    const char *p = xml;
    const char *end = xml + xml_len;
    while (p < end) {
        const char *h = (const char *)memchr(p, '#', (size_t)(end - p));
        if (!h) return found; /* 最後の参照のあとに # がなくても、見つけたことは忘れない */
        p = h + 1;
        if ((size_t)(end - p) < id_len) return found;
        if (memcmp(p, id, id_len) != 0) continue;
        char after = (p + id_len < end) ? p[id_len] : '\0';
        if (after != '\"' && after != '\'') continue;
        /* 直前の '<' まで戻ってアニメーションタグかつ href 属性内か確認 */
        const char *lt = h;
        while (lt > xml && *lt != '<') lt--;
        if (*lt != '<') continue;
        const char *ts = lt + 1;
        const char *te = ts;
        while (te < h && !cc_is_tag_end(*te)) te++;
        if (is_anim_tag(ts, (size_t)(te - ts))) {
            found = true;
            if (out_has_opacity && !*out_has_opacity) {
                const char *gt = (const char *)memchr(te, '>', (size_t)(end - te));
                const char *ae = gt ? gt : end;
                for (const char *q = te; q + 9 <= ae; ++q) {
                    if ((q[0] == '"' || q[0] == '\'') && STREQ_CI_LIT(q + 1, 7, "opacity") && q[8] == q[0]) {
                        *out_has_opacity = true;
                        break;
                    }
                }
            }
            if (!out_has_opacity || *out_has_opacity) return true;
        }
    }
    return found;
}

static int16_t register_anim_node(
    svg_anim_timeline_t *tl,
    uint16_t node_id,
    const fmat2d_t *parent_xf,
    const fmat2d_t *local_xf,
    const svg_state_t *st,
    float parent_opacity,
    float own_opacity,
    float stroke_scale,
    float base_x,
    float base_y,
    bool base_visible,
    bool is_group
) {
    if (!tl || node_id == 0u) return -1;
    for (size_t i = 0; i < tl->node_count; ++i) {
        if (tl->nodes[i].node_id == node_id) return (int16_t)i;
    }
    if (tl->node_count >= SVG_ANIM_MAX_NODES) {
        tl->dropped_nodes++;
        return -2;
    }
    size_t idx = tl->node_count++;
    svg_anim_node_t *nd = &tl->nodes[idx];
    memset(nd, 0, sizeof(*nd));
    nd->node_id = node_id;
    nd->parent_xform[0] = parent_xf->a;  nd->parent_xform[1] = parent_xf->b;
    nd->parent_xform[2] = parent_xf->c;  nd->parent_xform[3] = parent_xf->d;
    nd->parent_xform[4] = parent_xf->tx; nd->parent_xform[5] = parent_xf->ty;
    nd->local_xform[0]  = local_xf->a;   nd->local_xform[1]  = local_xf->b;
    nd->local_xform[2]  = local_xf->c;   nd->local_xform[3]  = local_xf->d;
    nd->local_xform[4]  = local_xf->tx;  nd->local_xform[5]  = local_xf->ty;
    nd->base_fill_rgba      = st->fill_rgba;
    nd->base_stroke_rgba    = st->stroke_rgba;
    nd->base_stroke_width   = st->stroke_width;
    nd->parent_opacity      = parent_opacity;
    nd->base_opacity        = own_opacity;
    nd->is_group            = is_group;
    nd->base_fill_opacity   = st->fill_opacity;
    nd->base_stroke_opacity = st->stroke_opacity;
    nd->base_pos_x          = base_x;
    nd->base_pos_y          = base_y;
    nd->stroke_scale        = stroke_scale;
    nd->has_fill            = st->has_fill;
    nd->has_stroke          = st->has_stroke;
    nd->base_visible        = base_visible;
    return (int16_t)idx;
}


/* =========================================================================
 * Issue #42: <animateMotion> パス平坦化 & <mpath> 抽出 (SVG_NOINLINE)
 * ========================================================================= */
static void motion_path_add_pt(svg_anim_motion_path_t *mp, float x, float y) {
    if (mp->pt_count >= SVG_ANIM_MAX_MOTION_PTS) return;
    if (mp->pt_count == 0u) {
        mp->x[0] = x;
        mp->y[0] = y;
        mp->cum_len[0] = 0.0f;
        mp->total_len = 0.0f;
        mp->pt_count = 1u;
        return;
    }
    uint16_t prev = (uint16_t)(mp->pt_count - 1u);
    float dx = x - mp->x[prev];
    float dy = y - mp->y[prev];
    float seg = sqrtf(dx * dx + dy * dy);
    mp->total_len += seg;
    mp->x[mp->pt_count] = x;
    mp->y[mp->pt_count] = y;
    mp->cum_len[mp->pt_count] = mp->total_len;
    mp->pt_count++;
}

static void motion_path_add_cubic(
    svg_anim_motion_path_t *mp,
    float x0, float y0, float x1, float y1, float x2, float y2, float x3, float y3
) {
    const int steps = 8;
    for (int i = 1; i <= steps; ++i) {
        float t = (float)i / (float)steps;
        float inv = 1.0f - t;
        float b0 = inv * inv * inv;
        float b1 = 3.0f * inv * inv * t;
        float b2 = 3.0f * inv * t * t;
        float b3 = t * t * t;
        motion_path_add_pt(mp,
                           b0 * x0 + b1 * x1 + b2 * x2 + b3 * x3,
                           b0 * y0 + b1 * y1 + b2 * y2 + b3 * y3);
    }
}

static void motion_path_add_arc(
    svg_anim_motion_path_t *mp,
    float x1, float y1, float rx, float ry, float phi_deg,
    int large_arc, int sweep, float x2, float y2
) {
    if (fabsf(x1 - x2) < 1e-6f && fabsf(y1 - y2) < 1e-6f) return;
    rx = fabsf(rx); ry = fabsf(ry);
    if (rx < 1e-6f || ry < 1e-6f) {
        motion_path_add_pt(mp, x2, y2);
        return;
    }
    float phi = phi_deg * (float)(M_PI / 180.0);
    float cp = cosf(phi), sp = sinf(phi);
    float dx2 = (x1 - x2) * 0.5f, dy2 = (y1 - y2) * 0.5f;
    float x1p = cp * dx2 + sp * dy2;
    float y1p = -sp * dx2 + cp * dy2;
    float lam = (x1p * x1p) / (rx * rx) + (y1p * y1p) / (ry * ry);
    if (lam > 1.0f) {
        float s = sqrtf(lam);
        rx *= s; ry *= s;
    }
    float rx2 = rx * rx, ry2 = ry * ry;
    float num = rx2 * ry2 - rx2 * y1p * y1p - ry2 * x1p * x1p;
    float den = rx2 * y1p * y1p + ry2 * x1p * x1p;
    float coef = (den > 1e-12f && num > 0.0f) ? sqrtf(num / den) : 0.0f;
    if (large_arc == sweep) coef = -coef;
    float cxp = coef * (rx * y1p / ry);
    float cyp = coef * (-ry * x1p / rx);
    float cx = cp * cxp - sp * cyp + (x1 + x2) * 0.5f;
    float cy = sp * cxp + cp * cyp + (y1 + y2) * 0.5f;

    float ux = (x1p - cxp) / rx, uy = (y1p - cyp) / ry;
    float vx = (-x1p - cxp) / rx, vy = (-y1p - cyp) / ry;
    float theta1 = atan2f(uy, ux);
    float dtheta = atan2f(ux * vy - uy * vx, ux * vx + uy * vy);
    if (!sweep && dtheta > 0.0f) dtheta -= (float)(2.0 * M_PI);
    else if (sweep && dtheta < 0.0f) dtheta += (float)(2.0 * M_PI);

    const int steps = 8;
    for (int i = 1; i <= steps; ++i) {
        float ang = theta1 + dtheta * ((float)i / (float)steps);
        float ca = cosf(ang), sa = sinf(ang);
        float px = cp * rx * ca - sp * ry * sa + cx;
        float py = sp * rx * ca + cp * ry * sa + cy;
        motion_path_add_pt(mp, px, py);
    }
}

static SVG_NOINLINE bool parse_motion_path_d(svg_anim_motion_path_t *mp, const char *d, size_t d_len) {
    memset(mp, 0, sizeof(*mp));
    if (!d || d_len == 0u) return false;
    const char *p = d;
    const char *end = d + d_len;
    char cmd = 0, prev_cmd = 0;
    float cx = 0.0f, cy = 0.0f, sx = 0.0f, sy = 0.0f;
    float last_cp_x = 0.0f, last_cp_y = 0.0f;

    while (p < end) {
        skip_ws_comma(&p, end);
        if (p >= end) break;
        if (cc_is_alpha(*p)) cmd = *p++;
        else if (cmd == 0) break;

        switch (cmd) {
            case 'M': case 'm': {
                float x, y;
                if (!parse_float_token(&p, end, &x) || !parse_float_token(&p, end, &y)) goto done;
                if (cmd == 'm') { x += cx; y += cy; }
                cx = sx = x; cy = sy = y;
                motion_path_add_pt(mp, cx, cy);
                prev_cmd = cmd;
                cmd = (cmd == 'M') ? 'L' : 'l';
                break;
            }
            case 'L': case 'l': {
                float x, y;
                if (!parse_float_token(&p, end, &x) || !parse_float_token(&p, end, &y)) goto done;
                if (cmd == 'l') { x += cx; y += cy; }
                cx = x; cy = y;
                motion_path_add_pt(mp, cx, cy);
                prev_cmd = cmd;
                break;
            }
            case 'H': case 'h': {
                float x;
                if (!parse_float_token(&p, end, &x)) goto done;
                cx = (cmd == 'h') ? (cx + x) : x;
                motion_path_add_pt(mp, cx, cy);
                prev_cmd = cmd;
                break;
            }
            case 'V': case 'v': {
                float y;
                if (!parse_float_token(&p, end, &y)) goto done;
                cy = (cmd == 'v') ? (cy + y) : y;
                motion_path_add_pt(mp, cx, cy);
                prev_cmd = cmd;
                break;
            }
            case 'C': case 'c': {
                float x1, y1, x2, y2, x, y;
                if (!parse_float_token(&p, end, &x1) || !parse_float_token(&p, end, &y1) ||
                    !parse_float_token(&p, end, &x2) || !parse_float_token(&p, end, &y2) ||
                    !parse_float_token(&p, end, &x)  || !parse_float_token(&p, end, &y)) goto done;
                if (cmd == 'c') { x1 += cx; y1 += cy; x2 += cx; y2 += cy; x += cx; y += cy; }
                motion_path_add_cubic(mp, cx, cy, x1, y1, x2, y2, x, y);
                last_cp_x = x2; last_cp_y = y2;
                cx = x; cy = y;
                prev_cmd = cmd;
                break;
            }
            case 'S': case 's': {
                float x2, y2, x, y;
                if (!parse_float_token(&p, end, &x2) || !parse_float_token(&p, end, &y2) ||
                    !parse_float_token(&p, end, &x)  || !parse_float_token(&p, end, &y)) goto done;
                float x1 = cx, y1 = cy;
                if (prev_cmd == 'C' || prev_cmd == 'c' || prev_cmd == 'S' || prev_cmd == 's') {
                    x1 = 2.0f * cx - last_cp_x;
                    y1 = 2.0f * cy - last_cp_y;
                }
                if (cmd == 's') { x2 += cx; y2 += cy; x += cx; y += cy; }
                motion_path_add_cubic(mp, cx, cy, x1, y1, x2, y2, x, y);
                last_cp_x = x2; last_cp_y = y2;
                cx = x; cy = y;
                prev_cmd = cmd;
                break;
            }
            case 'Q': case 'q': {
                float qx, qy, x, y;
                if (!parse_float_token(&p, end, &qx) || !parse_float_token(&p, end, &qy) ||
                    !parse_float_token(&p, end, &x)  || !parse_float_token(&p, end, &y)) goto done;
                if (cmd == 'q') { qx += cx; qy += cy; x += cx; y += cy; }
                float c1x = cx + (2.0f / 3.0f) * (qx - cx);
                float c1y = cy + (2.0f / 3.0f) * (qy - cy);
                float c2x = x  + (2.0f / 3.0f) * (qx - x);
                float c2y = y  + (2.0f / 3.0f) * (qy - y);
                motion_path_add_cubic(mp, cx, cy, c1x, c1y, c2x, c2y, x, y);
                last_cp_x = qx; last_cp_y = qy;
                cx = x; cy = y;
                prev_cmd = cmd;
                break;
            }
            case 'T': case 't': {
                float x, y;
                if (!parse_float_token(&p, end, &x) || !parse_float_token(&p, end, &y)) goto done;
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
                motion_path_add_cubic(mp, cx, cy, c1x, c1y, c2x, c2y, x, y);
                last_cp_x = qx; last_cp_y = qy;
                cx = x; cy = y;
                prev_cmd = cmd;
                break;
            }
            case 'A': case 'a': {
                float rx, ry, rot, x, y;
                int la = 0, sw = 0;
                if (!parse_float_token(&p, end, &rx) || !parse_float_token(&p, end, &ry) ||
                    !parse_float_token(&p, end, &rot) ||
                    !parse_arc_flag(&p, end, &la) || !parse_arc_flag(&p, end, &sw) ||
                    !parse_float_token(&p, end, &x) || !parse_float_token(&p, end, &y)) goto done;
                if (cmd == 'a') { x += cx; y += cy; }
                motion_path_add_arc(mp, cx, cy, rx, ry, rot, la, sw, x, y);
                cx = x; cy = y;
                prev_cmd = cmd;
                break;
            }
            case 'Z': case 'z': {
                cx = sx; cy = sy;
                motion_path_add_pt(mp, cx, cy);
                prev_cmd = cmd;
                cmd = 0;
                break;
            }
            default:
                goto done;
        }
    }
done:
    return mp->pt_count > 0u;
}

static SVG_NOINLINE bool find_mpath_href(
    const char *p, const char *end, const char **out_id, size_t *out_len
) {
    int depth = 0;
    while (p < end) {
        const char *lt = (const char *)memchr(p, '<', (size_t)(end - p));
        if (!lt) return false;
        p = lt + 1;
        if (p >= end) return false;
        if (*p == '!' || *p == '?') {
            const char *gt = (const char *)memchr(p, '>', (size_t)(end - p));
            p = gt ? (gt + 1) : end;
            continue;
        }
        bool closing = false;
        if (*p == '/') { closing = true; p++; }
        while (p < end && isspace((unsigned char)*p)) p++;
        const char *ts = p;
        while (p < end && !cc_is_tag_end(*p)) p++;
        size_t tlen = (size_t)(p - ts);
        xml_attr_t sub_attrs[8];
        bool sc = false;
        size_t ac = 0u;
        if (!closing && depth == 0 && STREQ_CI_LIT(ts, tlen, "mpath")) {
            /* parse_tag_attrs expects MAX_TAG_ATTRS; parse lightweight here */
            while (p < end && *p != '>') {
                while (p < end && isspace((unsigned char)*p)) p++;
                if (p >= end || *p == '>') break;
                if (*p == '/' && p + 1 < end && p[1] == '>') { sc = true; p++; break; }
                const char *ns = p;
                while (p < end && !isspace((unsigned char)*p) && *p != '=' && *p != '>' && *p != '/') p++;
                size_t nl = (size_t)(p - ns);
                while (p < end && isspace((unsigned char)*p)) p++;
                if (p < end && *p == '=') {
                    p++;
                    while (p < end && isspace((unsigned char)*p)) p++;
                    if (p < end && (*p == '"' || *p == '\'')) {
                        char q = *p++;
                        const char *vs = p;
                        while (p < end && *p != q) p++;
                        size_t vl = (size_t)(p - vs);
                        if (p < end) p++;
                        if (ac < 8u) {
                            sub_attrs[ac].name = ns; sub_attrs[ac].name_len = nl;
                            sub_attrs[ac].val = vs;  sub_attrs[ac].val_len = vl;
                            ac++;
                        }
                    }
                }
            }
            if (p < end && *p == '>') p++;
            const xml_attr_t *h = find_attr(sub_attrs, ac, "href");
            if (!h) h = find_attr(sub_attrs, ac, "xlink:href");
            if (h && h->val_len > 1u && h->val[0] == '#') {
                *out_id = h->val + 1;
                *out_len = h->val_len - 1u;
                return true;
            }
            if (!sc) depth++;
            continue;
        }
        while (p < end && *p != '>') {
            if (*p == '"' || *p == '\'') {
                char q = *p++;
                while (p < end && *p != q) p++;
                if (p < end) p++;
                continue;
            }
            if (*p == '/' && p + 1 < end && p[1] == '>') { sc = true; p++; break; }
            p++;
        }
        if (p < end && *p == '>') p++;
        if (closing) {
            if (depth == 0) return false;
            depth--;
        } else if (!sc) {
            depth++;
        }
    }
    return false;
}

static SVG_NOINLINE bool extract_path_d_from_def(
    const svg_def_elem_t *def, const char **out_d, size_t *out_len
) {
    if (!def || !def->elem_start || def->elem_len < 6u) return false;
    const char *p = def->elem_start;
    const char *end = def->elem_start + def->elem_len;
    if (*p == '<') p++;
    while (p < end && !cc_is_tag_end(*p)) p++;
    while (p < end && *p != '>') {
        while (p < end && isspace((unsigned char)*p)) p++;
        if (p >= end || *p == '>' || *p == '/') break;
        const char *ns = p;
        while (p < end && !isspace((unsigned char)*p) && *p != '=' && *p != '>' && *p != '/') p++;
        size_t nl = (size_t)(p - ns);
        while (p < end && isspace((unsigned char)*p)) p++;
        if (p < end && *p == '=') {
            p++;
            while (p < end && isspace((unsigned char)*p)) p++;
            if (p < end && (*p == '"' || *p == '\'')) {
                char q = *p++;
                const char *vs = p;
                while (p < end && *p != q) p++;
                size_t vl = (size_t)(p - vs);
                if (p < end) p++;
                if (nl == 1u && (ns[0] == 'd' || ns[0] == 'D')) {
                    *out_d = vs;
                    *out_len = vl;
                    return vl > 0u;
                }
            }
        }
    }
    return false;
}

typedef struct {
    const char *s;
    size_t      len;
} str_span_t;

static str_span_t span_trim(const char *s, size_t len) {
    while (len > 0u && cc_is_ws(*s)) { s++; len--; }
    while (len > 0u && cc_is_ws(s[len - 1u])) len--;
    str_span_t r = { s, len };
    return r;
}

/* d / points のアニメーションが書いている値を順に取り出す。戻り値は個数 (0 = 使えない書き方)。
 * from を省いた to は、最初の値が元の形なので s = NULL で表す。 */
static uint8_t collect_shape_values(const xml_attr_t *attrs, size_t n, bool is_set, str_span_t out[SVG_ANIM_MAX_KEYS]) {
    const xml_attr_t *vals = find_attr(attrs, n, "values");
    const xml_attr_t *from = find_attr(attrs, n, "from");
    const xml_attr_t *to   = find_attr(attrs, n, "to");
    if (!is_set && vals && vals->val_len > 0u) {
        uint8_t cnt = 0u;
        const char *p = vals->val, *e = vals->val + vals->val_len;
        while (p < e) {
            const char *semi = (const char *)memchr(p, ';', (size_t)(e - p));
            str_span_t v = span_trim(p, (size_t)((semi ? semi : e) - p));
            if (v.len > 0u) {
                if (cnt >= SVG_ANIM_MAX_KEYS) return 0u;
                out[cnt++] = v;
            }
            p = semi ? (semi + 1) : e;
        }
        return cnt;
    }
    if (!to) return 0u;
    str_span_t vt = span_trim(to->val, to->val_len);
    if (vt.len == 0u) return 0u;
    if (is_set) {
        out[0] = vt;
        return 1u;
    }
    out[0].s = NULL;
    out[0].len = 0u;
    if (from) out[0] = span_trim(from->val, from->val_len);
    out[1] = vt;
    return 2u;
}

static int geom_attr_index(const char *s, size_t len) {
    static const char *const k_names[SVG_ANIM_GEOM_ATTRS] = { "x1", "y1", "x2", "y2", "rx", "ry" };
    if (len != 2u) return -1;
    for (int i = 0; i < (int)SVG_ANIM_GEOM_ATTRS; ++i) {
        if (streq_ci(s, len, k_names[i])) return i;
    }
    return -1;
}

/* この図形を動かす <animate>/<set> を、直下の子、続いて後方の href="#id" の順に 1 つずつ返す */
typedef struct {
    const char *p;
    const char *end;
    const char *id;     /* NULL なら href は見ない */
    size_t      id_len;
    int         depth;
    bool        children;
} shape_anim_iter_t;

static bool next_shape_anim(shape_anim_iter_t *it, xml_attr_t *attrs, size_t *out_n, bool *out_is_set) {
    while (it->p < it->end) {
        if (!it->children && !it->id) return false;
        const char *p = scan_char(it->p, it->end, '<');
        if (p + 1 >= it->end) return false;
        p++;
        if (*p == '!' || *p == '?') {
            if (it->end - p > 2 && p[0] == '!' && p[1] == '-' && p[2] == '-') {
                it->p = scan_comment_end(p + 3, it->end);
            } else {
                it->p = scan_char(p, it->end, '>');
            }
            continue;
        }
        if (*p == '/') {
            it->p = scan_char(p, it->end, '>');
            if (it->children && --it->depth < 0) it->children = false;
            continue;
        }
        const char *ts = p;
        while (p < it->end && !cc_is_tag_end(*p)) p++;
        size_t tl = (size_t)(p - ts);
        bool self_closing = false;
        size_t n = parse_tag_attrs(&p, it->end, attrs, &self_closing);
        it->p = p;
        bool is_set = STREQ_CI_LIT(ts, tl, "set");
        bool hit = is_set || STREQ_CI_LIT(ts, tl, "animate");
        const xml_attr_t *href = find_attr(attrs, n, "href");
        if (!href) href = find_attr(attrs, n, "xlink:href");
        if (it->children) {
            hit = hit && it->depth == 0 && !href;
            if (!self_closing) it->depth++;
        } else {
            hit = hit && href && href->val_len == it->id_len + 1u && href->val[0] == '#' &&
                  memcmp(href->val + 1, it->id, it->id_len) == 0;
        }
        if (hit) {
            *out_n = n;
            *out_is_set = is_set;
            return true;
        }
    }
    return false;
}

typedef struct {
    str_span_t uniq[SVG_ANIM_MAX_MORPH_KEYS];      /* 元の形とも互いとも違う d / points */
    uint8_t    uniq_key[SVG_ANIM_MAX_MORPH_KEYS];  /* 差分の番号 (0xFF = 命令の並びが元と違う) */
    uint8_t    uniq_count;
    uint8_t    map[SVG_ANIM_MAX_MORPH_KEYS];       /* 出現順の値 -> uniq の番号 + 1 (0 = 元の形) */
    uint16_t   src[SVG_ANIM_MAX_MORPH_KEYS];
    uint8_t    map_count;
    uint8_t    attr_mask;                          /* geom_attr_index のビット */
    bool       dash_offset;
} shape_anim_plan_t;

static SVG_NOINLINE void plan_shape_anims(shape_anim_iter_t it, const shape_geom_t *sg, shape_anim_plan_t *plan) {
    xml_attr_t attrs[MAX_TAG_ATTRS];
    str_span_t vals[SVG_ANIM_MAX_KEYS];
    size_t n = 0u;
    bool is_set = false;
    memset(plan, 0, sizeof(*plan));
    str_span_t base = { NULL, 0u };
    if (sg->str) base = span_trim(sg->str, sg->len);
    while (next_shape_anim(&it, attrs, &n, &is_set)) {
        const xml_attr_t *an = find_attr(attrs, n, "attributeName");
        if (!an) continue;
        if (STREQ_CI_LIT(an->val, an->val_len, "stroke-dashoffset")) {
            plan->dash_offset = true;
            continue;
        }
        int gi = geom_attr_index(an->val, an->val_len);
        if ((sg->kind == GEOM_LINE && gi >= 0 && gi < 4) || (sg->kind == GEOM_ELLIPSE && gi >= 4)) {
            plan->attr_mask |= (uint8_t)(1u << gi);
            continue;
        }
        if (sg->kind == GEOM_CIRCLE && STREQ_CI_LIT(an->val, an->val_len, "r")) {
            plan->attr_mask |= (uint8_t)(1u << 4);
            continue;
        }
        bool is_shape = (sg->kind == GEOM_PATH && STREQ_CI_LIT(an->val, an->val_len, "d")) ||
                        ((sg->kind == GEOM_POLYLINE || sg->kind == GEOM_POLYGON) &&
                         STREQ_CI_LIT(an->val, an->val_len, "points"));
        if (!is_shape) continue;
        uint8_t vc = collect_shape_values(attrs, n, is_set, vals);
        if ((size_t)plan->map_count + vc > SVG_ANIM_MAX_MORPH_KEYS) continue;
        for (uint8_t i = 0u; i < vc; ++i) {
            if (!vals[i].s) continue;
            uint8_t u = 0u;
            if (!(vals[i].len == base.len && memcmp(vals[i].s, base.s, base.len) == 0)) {
                for (u = 1u; u <= plan->uniq_count; ++u) {
                    const str_span_t *q = &plan->uniq[u - 1u];
                    if (q->len == vals[i].len && memcmp(q->s, vals[i].s, q->len) == 0) break;
                }
                if (u > plan->uniq_count) plan->uniq[plan->uniq_count++] = vals[i];
            }
            plan->src[plan->map_count] = (uint16_t)(uintptr_t)vals[i].s;
            plan->map[plan->map_count++] = u;
        }
    }
}

/* [a, a_end) と [b, b_end) の命令の並びが同じなら、点の差の最大 (Q16.16) を *io_max に畳み込む。
 * out があれば差分を shift だけ落として書く。 */
static bool diff_geom(const uint8_t *ir, size_t a, size_t a_end, size_t b, size_t b_end,
                      int64_t *io_max, uint8_t shift, uint8_t *out) {
    if (a_end - a != b_end - b) return false;
    while (a < a_end) {
        uint8_t op = ir[a++];
        int n = geom_op_points(op);
        if (ir[b++] != op || n < 0) return false;
        for (int i = 0; i < n * 2; ++i, a += 4u, b += 4u) {
            q16_16_t qa, qb;
            memcpy(&qa, ir + a, 4u);
            memcpy(&qb, ir + b, 4u);
            int64_t d = (int64_t)qb - (int64_t)qa;
            int64_t ad = (d < 0) ? -d : d;
            if (io_max && ad > *io_max) *io_max = ad;
            if (out) {
                int64_t half = (shift > 0u) ? ((int64_t)1 << (shift - 1u)) : 0;
                int64_t q = (ad + half) / ((int64_t)1 << shift);
                if (q > 32767) q = 32767;
                int16_t v = (int16_t)((d < 0) ? -q : q);
                memcpy(out, &v, 2u);
                out += 2;
            }
        }
    }
    return true;
}

/* 差分の表を出力する。後に続く元の形も IR に入りきることまで確かめ、だめなら何も出さずに 0 を返す。 */
static SVG_NOINLINE uint8_t emit_morph_table(
    svg_interpreter_ctx_t *ctx, const fmat2d_t *m, const shape_geom_t *sg,
    shape_anim_plan_t *plan, uint8_t geom_key[SVG_ANIM_GEOM_ATTRS]
) {
    const size_t start = ctx->out_len;
    const size_t total = (size_t)plan->uniq_count + SVG_ANIM_GEOM_ATTRS;
    size_t base_len = 0u, table = 0u;
    uint32_t pts = 0u;
    uint8_t keys = 0u, shift = 0u;
    int64_t max_d = 0;
    svg_compile_error_t saved_err = ctx->last_error;

    /* 1 周目: 命令の並びを確かめ、共通の桁落としを決める。2 周目: 表の後ろを作業場所にして書き込む */
    for (int pass = 0; pass < 2; ++pass) {
        size_t base = start + table;
        ctx->out_len = base;
        if (base > ctx->out_cap || !emit_shape_geom(ctx, m, sg)) goto fail;
        size_t base_end = ctx->out_len;
        if (pass == 0) {
            base_len = base_end - base;
            for (size_t q = base; q < base_end;) {
                int n = geom_op_points(ctx->out_buf[q]);
                if (n < 0) goto fail;
                pts += (uint32_t)n;
                q += 1u + (size_t)n * 8u;
            }
            if (pts == 0u || pts > 0xFFFFu) goto fail;
        }
        for (size_t k = 0u; k < total; ++k) {
            shape_geom_t sk = *sg;
            uint8_t *slot;
            if (k < plan->uniq_count) {
                sk.str = plan->uniq[k].s;
                sk.len = plan->uniq[k].len;
                slot = &plan->uniq_key[k];
            } else {
                size_t gi = k - plan->uniq_count;
                if (!(plan->attr_mask & (1u << gi))) continue;
                sk.g[gi] += 1.0f;
                slot = &geom_key[gi];
            }
            if (pass == 1 && *slot == 0xFFu) continue;
            ctx->out_len = base_end;
            if (!emit_shape_geom(ctx, m, &sk)) goto fail;
            if (pass == 0) {
                *slot = diff_geom(ctx->out_buf, base, base_end, base_end, ctx->out_len, &max_d, 0u, NULL)
                        ? ++keys : 0xFFu;
            } else {
                (void)diff_geom(ctx->out_buf, base, base_end, base_end, ctx->out_len, NULL, shift,
                                ctx->out_buf + start + 5u + (size_t)(*slot - 1u) * pts * 4u);
            }
        }
        if (keys == 0u) {
            ctx->out_len = start;
            return 0u;
        }
        while (shift < 16u && (max_d >> shift) > 32767) shift++;
        table = 5u + (size_t)keys * pts * 4u;
    }
    ctx->out_buf[start] = IR_OP_PATH_MORPH;
    ctx->out_buf[start + 1u] = keys;
    ctx->out_buf[start + 2u] = shift;
    {
        uint16_t p16 = (uint16_t)pts;
        memcpy(ctx->out_buf + start + 3u, &p16, 2u);
    }
    ctx->out_len = start + table;
    (void)base_len;
    return keys;

fail:
    ctx->out_len = start;
    ctx->last_error = saved_err;
    for (uint8_t k = 0u; k < plan->uniq_count; ++k) plan->uniq_key[k] = 0xFFu;
    memset(geom_key, 0, SVG_ANIM_GEOM_ATTRS);
    return 0u;
}

/* 図形の色の後・ジオメトリの前に呼ぶ。アニメーションが形や破線位相を動かす場合だけ修飾命令を出す。 */
static SVG_NOINLINE bool emit_path_modifiers(
    svg_interpreter_ctx_t *ctx, svg_state_t *cur, const shape_geom_t *sg, float stroke_scale,
    const char *after_tag, const char *frag_end, bool self_closing,
    const xml_attr_t *id_attr, const char *root_xml, size_t root_xml_len
) {
    svg_anim_timeline_t *tl = ctx->anim_timeline;
    svg_anim_node_t *nd = NULL;
    for (size_t i = 0u; tl && cur->emitted_begin_node && i < tl->node_count; ++i) {
        if (tl->nodes[i].node_id == cur->node_id) { nd = &tl->nodes[i]; break; }
    }
    if (!nd) return true;

    shape_anim_plan_t plan;
    shape_anim_iter_t it;
    memset(&it, 0, sizeof(it));
    it.p = after_tag;
    it.children = !self_closing;
    it.end = frag_end;
    if (id_attr && id_attr->val_len > 0u) {
        it.id = id_attr->val;
        it.id_len = id_attr->val_len;
        it.end = root_xml + root_xml_len;
    }
    plan_shape_anims(it, sg, &plan);

    uint8_t geom_key[SVG_ANIM_GEOM_ATTRS];
    memset(geom_key, 0, sizeof(geom_key));
    uint8_t keys = 0u;
    if (plan.uniq_count > 0u || plan.attr_mask != 0u) {
        ctx->arc_fixed_segs = true; /* 呼び出し側が元の形を出し終えたら戻す */
        keys = emit_morph_table(ctx, &cur->xform, sg, &plan, geom_key);
    }
    /* 同じノードが二度出力される場合 (clipPath の共用など) も内容は同じなので、そのまま書き直してよい */
    for (uint8_t i = 0u; i < plan.map_count; ++i) {
        nd->morph_src[i] = plan.src[i];
        nd->morph_map[i] = (plan.map[i] == 0u) ? 0u : plan.uniq_key[plan.map[i] - 1u];
    }
    nd->morph_count = plan.map_count;
    for (size_t i = 0u; i < SVG_ANIM_GEOM_ATTRS; ++i) {
        nd->geom_key[i] = (geom_key[i] == 0xFFu) ? 0u : geom_key[i];
    }
    memcpy(nd->base_geom, sg->g, sizeof(nd->base_geom));

    if (cur->has_stroke && cur->dash_count > 0u && !cur->clip_geom_only && (plan.dash_offset || keys > 0u)) {
        /* 破線の切れ目が動くので、コンパイル時に刻まず描画側で刻む */
        size_t at = ctx->out_len;
        if (cur->path_length > 0.0f && !emit_shape_geom(ctx, &cur->xform, sg)) return false;
        float ds = dash_unit_scale(ctx, cur, stroke_scale, at, ctx->out_len);
        ctx->out_len = at;
        uint8_t n = cur->dash_count;
        uint8_t eff = (n & 1u) ? (uint8_t)(n * 2u) : n;
        if (!emit_u8(ctx, IR_OP_PATH_DASH) || !emit_u8(ctx, eff) ||
            !emit_q16(ctx, clamp_f_to_q16(cur->dash_offset * ds))) return false;
        for (uint8_t i = 0u; i < eff; ++i) {
            if (!emit_q16(ctx, clamp_f_to_q16(cur->dash_array[i % n] * ds))) return false;
        }
        nd->has_dash = plan.dash_offset;
        nd->base_dash_offset = cur->dash_offset;
        nd->dash_scale = ds;
        cur->dash_count = 0u;
    }
    return true;
}

/* <filter> の部品の、動かせる値 */
static const char *const k_fx_anim_attr[SVG_FX_ANIM_ATTRS] = { "stdDeviation", "dx", "dy", "scale", "baseFrequency", "seed" };

static SVG_NOINLINE void parse_anim_element(
    svg_interpreter_ctx_t *ctx,
    const svg_state_t *parent_st,
    const svg_grad_table_t *grads,
    const svg_def_table_t *defs,
    const char *tag_start,
    size_t tag_len,
    const xml_attr_t *attrs,
    size_t attr_count,
    const char *body_p,
    const char *body_end,
    bool self_closing,
    float vb_w,
    float vb_h,
    float vb_diag
) {
    svg_anim_timeline_t *tl = ctx->anim_timeline;
    if (!tl) return;

    const uint8_t *const fx_key = ctx->fx.anim_key;
    int16_t node_idx = fx_key ? ctx->fx.anim_node : parent_st->anim_node_idx;
    /* href="#id" / xlink:href="#id" 指定があれば該当登録ノードを優先検索 */
    const xml_attr_t *href = find_attr(attrs, attr_count, "href");
    if (!href) href = find_attr(attrs, attr_count, "xlink:href");
    if (href && href->val_len > 1 && href->val[0] == '#') {
        char id_buf[SVG_MAX_ID_NAME_LEN];
        size_t n = href->val_len - 1u;
        if (n >= sizeof(id_buf)) n = sizeof(id_buf) - 1u;
        memcpy(id_buf, href->val + 1, n);
        id_buf[n] = '\0';
        uint16_t ref_nid = svg_interpreter_find_node_id(ctx, id_buf);
        if (ref_nid > 0u) {
            node_idx = -1;
            for (size_t i = 0; i < tl->node_count; ++i) {
                if (tl->nodes[i].node_id == ref_nid) {
                    node_idx = (int16_t)i;
                    break;
                }
            }
            if (node_idx < 0 && tl->dropped_nodes > 0u) {
                node_idx = -2;
            }
        }
    }
    if (node_idx == -2) {
        tl->dropped_tracks++;
        return;
    }
    if (node_idx < 0 || (size_t)node_idx >= tl->node_count) return;
    if (tl->track_count >= SVG_ANIM_MAX_TRACKS) {
        tl->dropped_tracks++;
        return;
    }
    svg_anim_node_t *nd = &tl->nodes[node_idx];

    bool is_xform_tag  = STREQ_CI_LIT(tag_start, tag_len, "animateTransform");
    bool is_motion_tag = STREQ_CI_LIT(tag_start, tag_len, "animateMotion");
    bool is_set_tag    = STREQ_CI_LIT(tag_start, tag_len, "set");

    svg_anim_prop_t prop = SVG_ANIM_PROP_NONE;
    float vb_ref = vb_w;

    uint8_t filter_key = 0u;
    if (fx_key) {
        const xml_attr_t *an = find_attr(attrs, attr_count, "attributeName");
        for (uint32_t i = 0u; an && i < SVG_FX_ANIM_ATTRS; ++i) {
            if (streq_ci(an->val, an->val_len, k_fx_anim_attr[i])) filter_key = fx_key[i];
        }
        if (filter_key == 0u || is_motion_tag || is_xform_tag) {
            tl->dropped_tracks++;
            return;
        }
        prop = SVG_ANIM_FILTER_PARAM;
    } else if (is_motion_tag) {
        prop = SVG_ANIM_MOTION;
    } else if (is_xform_tag) {
        const xml_attr_t *t_attr = find_attr(attrs, attr_count, "type");
        if (!t_attr || STREQ_CI_LIT(t_attr->val, t_attr->val_len, "translate")) {
            prop = SVG_ANIM_XFORM_TRANSLATE;
        } else if (STREQ_CI_LIT(t_attr->val, t_attr->val_len, "rotate")) {
            prop = SVG_ANIM_XFORM_ROTATE;
        } else if (STREQ_CI_LIT(t_attr->val, t_attr->val_len, "scale")) {
            prop = SVG_ANIM_XFORM_SCALE;
        } else if (STREQ_CI_LIT(t_attr->val, t_attr->val_len, "skewX")) {
            prop = SVG_ANIM_XFORM_SKEWX;
        } else if (STREQ_CI_LIT(t_attr->val, t_attr->val_len, "skewY")) {
            prop = SVG_ANIM_XFORM_SKEWY;
        }
    } else {
        const xml_attr_t *an = find_attr(attrs, attr_count, "attributeName");
        if (!an) return;
        if (STREQ_CI_LIT(an->val, an->val_len, "x") || STREQ_CI_LIT(an->val, an->val_len, "cx")) {
            prop = SVG_ANIM_ATTR_X; vb_ref = vb_w;
        } else if (STREQ_CI_LIT(an->val, an->val_len, "y") || STREQ_CI_LIT(an->val, an->val_len, "cy")) {
            prop = SVG_ANIM_ATTR_Y; vb_ref = vb_h;
        } else if (STREQ_CI_LIT(an->val, an->val_len, "r")) {
            /* 線のある円は形を動かす (拡大縮小では線の太さまで変わってしまう) */
            prop = (nd->geom_key[4] != 0u) ? SVG_ANIM_PATH_RX : SVG_ANIM_ATTR_R;
            vb_ref = vb_diag;
        } else if (STREQ_CI_LIT(an->val, an->val_len, "width")) {
            prop = SVG_ANIM_ATTR_WIDTH; vb_ref = vb_w;
        } else if (STREQ_CI_LIT(an->val, an->val_len, "height")) {
            prop = SVG_ANIM_ATTR_HEIGHT; vb_ref = vb_h;
        } else if (STREQ_CI_LIT(an->val, an->val_len, "fill")) {
            prop = SVG_ANIM_ATTR_FILL;
        } else if (STREQ_CI_LIT(an->val, an->val_len, "stroke")) {
            prop = SVG_ANIM_ATTR_STROKE;
        } else if (STREQ_CI_LIT(an->val, an->val_len, "stroke-width")) {
            prop = SVG_ANIM_ATTR_STROKE_WIDTH;
        } else if (STREQ_CI_LIT(an->val, an->val_len, "opacity")) {
            prop = SVG_ANIM_ATTR_OPACITY;
        } else if (STREQ_CI_LIT(an->val, an->val_len, "fill-opacity")) {
            prop = SVG_ANIM_ATTR_FILL_OPACITY;
        } else if (STREQ_CI_LIT(an->val, an->val_len, "stroke-opacity")) {
            prop = SVG_ANIM_ATTR_STROKE_OPACITY;
        } else if (STREQ_CI_LIT(an->val, an->val_len, "visibility") || STREQ_CI_LIT(an->val, an->val_len, "display")) {
            prop = SVG_ANIM_ATTR_VISIBILITY;
        } else if (STREQ_CI_LIT(an->val, an->val_len, "d") || STREQ_CI_LIT(an->val, an->val_len, "points")) {
            prop = SVG_ANIM_PATH_SHAPE;
        } else if (STREQ_CI_LIT(an->val, an->val_len, "stroke-dashoffset")) {
            prop = SVG_ANIM_PATH_DASHOFFSET; vb_ref = vb_diag;
        } else {
            int gi = geom_attr_index(an->val, an->val_len);
            if (gi >= 0) {
                prop = (svg_anim_prop_t)(SVG_ANIM_PATH_X1 + gi);
                vb_ref = (gi & 1) ? vb_h : vb_w;
            }
        }
    }
    if (prop == SVG_ANIM_PROP_NONE) return;
    /* 図形の出力時に用意した形・破線がなければ動かしようがない (要素が違う、命令の並びが違う、IR 不足) */
    if ((prop == SVG_ANIM_PATH_SHAPE && nd->morph_count == 0u) ||
        (prop == SVG_ANIM_PATH_DASHOFFSET && !nd->has_dash) ||
        (prop >= SVG_ANIM_PATH_X1 && prop <= SVG_ANIM_PATH_RY && nd->geom_key[prop - SVG_ANIM_PATH_X1] == 0u)) {
        tl->dropped_tracks++;
        return;
    }

    svg_anim_track_t tr;
    memset(&tr, 0, sizeof(tr));
    tr.node_idx = (uint16_t)node_idx;
    tr.prop = prop;
    tr.filter_key = filter_key;
    tr.is_set = is_set_tag;
    tr.motion_path_idx = -1;
    tr.calc_mode = (prop == SVG_ANIM_ATTR_VISIBILITY || is_set_tag)
                   ? SVG_ANIM_CALC_DISCRETE : SVG_ANIM_CALC_LINEAR;
    tr.repeat_count = 1.0f;

    const xml_attr_t *a_id = find_attr(attrs, attr_count, "id");
    if (a_id && a_id->val_len > 0) {
        tr.anim_id = a_id->val;
        tr.anim_id_len = (uint16_t)((a_id->val_len > 0xFFFFu) ? 0xFFFFu : a_id->val_len);
    }

    const xml_attr_t *a_begin = find_attr(attrs, attr_count, "begin");
    if (a_begin && a_begin->val_len > 0) {
        /* Issue #41: 複数開始時刻・id.begin/end 連鎖はコンパイル後の resolve_anim_begins で解決 */
        tr.begin_str = a_begin->val;
        tr.begin_str_len = (uint16_t)((a_begin->val_len > 0xFFFFu) ? 0xFFFFu : a_begin->val_len);
        tr.begin_count = 0u;
    } else {
        tr.begin_times[0] = 0.0f;
        tr.begin_count = 1u;
    }

    const xml_attr_t *a_dur = find_attr(attrs, attr_count, "dur");
    if (a_dur) {
        if (STREQ_CI_LIT(a_dur->val, a_dur->val_len, "indefinite")) {
            tr.dur_ms = 0.0f;
        } else {
            (void)parse_anim_time_ms(a_dur->val, a_dur->val_len, &tr.dur_ms);
        }
    }

    const xml_attr_t *a_rep = find_attr(attrs, attr_count, "repeatCount");
    if (a_rep) {
        tr.has_repeat_count = true;
        if (STREQ_CI_LIT(a_rep->val, a_rep->val_len, "indefinite")) {
            tr.repeat_indefinite = true;
        } else {
            const char *rp = a_rep->val;
            float rv = 1.0f;
            if (parse_float_token(&rp, a_rep->val + a_rep->val_len, &rv) && rv >= 0.0f) {
                tr.repeat_count = rv;
            }
        }
    }

    const xml_attr_t *a_rdur = find_attr(attrs, attr_count, "repeatDur");
    if (a_rdur) {
        if (STREQ_CI_LIT(a_rdur->val, a_rdur->val_len, "indefinite")) {
            tr.repeat_dur_ms = -1.0f;
        } else {
            float rd_ms = 0.0f;
            if (parse_anim_time_ms(a_rdur->val, a_rdur->val_len, &rd_ms) && rd_ms > 0.0f) {
                tr.repeat_dur_ms = rd_ms;
            }
        }
    }

    const xml_attr_t *a_fill = find_attr(attrs, attr_count, "fill");
    if (a_fill && STREQ_CI_LIT(a_fill->val, a_fill->val_len, "freeze")) {
        tr.fill_freeze = true;
    }

    const xml_attr_t *a_add = find_attr(attrs, attr_count, "additive");
    if (a_add && STREQ_CI_LIT(a_add->val, a_add->val_len, "sum")) {
        tr.additive_sum = true;
    }

    const xml_attr_t *a_acc = find_attr(attrs, attr_count, "accumulate");
    if (a_acc && STREQ_CI_LIT(a_acc->val, a_acc->val_len, "sum")) {
        tr.accumulate_sum = true;
    }

    const xml_attr_t *a_cm = find_attr(attrs, attr_count, "calcMode");
    if (a_cm && !is_set_tag) {
        if (STREQ_CI_LIT(a_cm->val, a_cm->val_len, "discrete")) tr.calc_mode = SVG_ANIM_CALC_DISCRETE;
        else if (STREQ_CI_LIT(a_cm->val, a_cm->val_len, "spline")) tr.calc_mode = SVG_ANIM_CALC_SPLINE;
        else if (STREQ_CI_LIT(a_cm->val, a_cm->val_len, "linear")) tr.calc_mode = SVG_ANIM_CALC_LINEAR;
    }

    /* キーフレーム値パース (values 優先、次に from/to/by) */
    const xml_attr_t *a_vals = find_attr(attrs, attr_count, "values");
    const xml_attr_t *a_from = find_attr(attrs, attr_count, "from");
    const xml_attr_t *a_to   = find_attr(attrs, attr_count, "to");
    const xml_attr_t *a_by   = find_attr(attrs, attr_count, "by");

    if (is_motion_tag) {
        if (tl->motion_path_count >= SVG_ANIM_MAX_MOTION_PATHS) {
            tl->dropped_tracks++;
            return;
        }
        svg_anim_motion_path_t *mp = &tl->motion_paths[tl->motion_path_count];
        memset(mp, 0, sizeof(*mp));
        bool parsed_path = false;
        /* Priority 1: <mpath href="#id"/> 子要素 */
        if (!self_closing && body_p && body_end && body_p < body_end) {
            const char *ref_id = NULL;
            size_t ref_len = 0u;
            if (find_mpath_href(body_p, body_end, &ref_id, &ref_len)) {
                const svg_def_elem_t *def = find_def_elem(defs, ref_id, ref_len);
                const char *d_str = NULL;
                size_t d_len = 0u;
                if (def && extract_path_d_from_def(def, &d_str, &d_len)) {
                    parsed_path = parse_motion_path_d(mp, d_str, d_len);
                }
            }
        }
        /* Priority 2: path="..." 属性 */
        if (!parsed_path) {
            const xml_attr_t *a_path = find_attr(attrs, attr_count, "path");
            if (a_path && a_path->val_len > 0u) {
                parsed_path = parse_motion_path_d(mp, a_path->val, a_path->val_len);
            }
        }
        /* Priority 3: values / from+to / by の (x, y) 座標対 */
        if (!parsed_path) {
            if (a_vals && a_vals->val_len > 0u) {
                const char *vp = a_vals->val;
                const char *ve = a_vals->val + a_vals->val_len;
                while (vp < ve) {
                    const char *semi = (const char *)memchr(vp, ';', (size_t)(ve - vp));
                    const char *se = semi ? semi : ve;
                    const char *tp = vp;
                    float px = 0.0f, py = 0.0f;
                    if (parse_float_token(&tp, se, &px)) {
                        if (!parse_float_token(&tp, se, &py)) py = 0.0f;
                        motion_path_add_pt(mp, px, py);
                    }
                    vp = semi ? (semi + 1) : ve;
                }
                parsed_path = (mp->pt_count > 0u);
            } else if (a_to || a_by) {
                float x0 = 0.0f, y0 = 0.0f, x1 = 0.0f, y1 = 0.0f;
                if (a_from) {
                    const char *tp = a_from->val;
                    const char *te = a_from->val + a_from->val_len;
                    if (parse_float_token(&tp, te, &x0)) {
                        if (!parse_float_token(&tp, te, &y0)) y0 = 0.0f;
                    }
                }
                if (a_to) {
                    const char *tp = a_to->val;
                    const char *te = a_to->val + a_to->val_len;
                    if (parse_float_token(&tp, te, &x1)) {
                        if (!parse_float_token(&tp, te, &y1)) y1 = 0.0f;
                        motion_path_add_pt(mp, x0, y0);
                        motion_path_add_pt(mp, x1, y1);
                        parsed_path = true;
                    }
                } else if (a_by) {
                    const char *tp = a_by->val;
                    const char *te = a_by->val + a_by->val_len;
                    float dx = 0.0f, dy = 0.0f;
                    if (parse_float_token(&tp, te, &dx)) {
                        if (!parse_float_token(&tp, te, &dy)) dy = 0.0f;
                        motion_path_add_pt(mp, x0, y0);
                        motion_path_add_pt(mp, x0 + dx, y0 + dy);
                        parsed_path = true;
                    }
                }
            }
        }
        if (!parsed_path || mp->pt_count == 0u) return;
        tr.motion_path_idx = (int8_t)tl->motion_path_count++;

        /* rotate 属性: auto / auto-reverse / 固定角(deg) */
        const xml_attr_t *a_rot = find_attr(attrs, attr_count, "rotate");
        if (a_rot && a_rot->val_len > 0u) {
            if (STREQ_CI_LIT(a_rot->val, a_rot->val_len, "auto")) {
                tr.motion_rot_mode = SVG_ANIM_ROT_AUTO;
            } else if (STREQ_CI_LIT(a_rot->val, a_rot->val_len, "auto-reverse")) {
                tr.motion_rot_mode = SVG_ANIM_ROT_AUTO_REVERSE;
            } else {
                const char *rp = a_rot->val;
                float rdeg = 0.0f;
                if (parse_float_token(&rp, a_rot->val + a_rot->val_len, &rdeg) && fabsf(rdeg) > 1e-6f) {
                    tr.motion_rot_mode = SVG_ANIM_ROT_FIXED;
                    tr.motion_rot_deg = rdeg;
                }
            }
        }

        /* keyPoints 属性 (省略時は 0.0 -> 1.0) */
        const xml_attr_t *a_kp = find_attr(attrs, attr_count, "keyPoints");
        if (a_kp && a_kp->val_len > 0u) {
            const char *kp = a_kp->val;
            const char *ke = a_kp->val + a_kp->val_len;
            while (kp < ke && tr.key_count < SVG_ANIM_MAX_KEYS) {
                const char *semi = (const char *)memchr(kp, ';', (size_t)(ke - kp));
                const char *se = semi ? semi : ke;
                const char *tp = kp;
                float kv = 0.0f;
                if (parse_float_token(&tp, se, &kv)) {
                    tr.vals[tr.key_count++][0] = kv;
                }
                kp = semi ? (semi + 1) : ke;
            }
            tr.val_arity = 1u;
        }
        if (tr.key_count == 0u) {
            tr.vals[0][0] = 0.0f;
            tr.vals[1][0] = 1.0f;
            tr.key_count = 2u;
            tr.val_arity = 1u;
        }
    } else if (prop == SVG_ANIM_PATH_SHAPE) {
        str_span_t sv[SVG_ANIM_MAX_KEYS];
        tr.key_count = collect_shape_values(attrs, attr_count, is_set_tag, sv);
        for (uint8_t i = 0u; i < tr.key_count; ++i) {
            uint8_t key = sv[i].s ? 0xFFu : 0u;
            for (uint8_t k = 0u; sv[i].s && k < nd->morph_count; ++k) {
                if (nd->morph_src[k] == (uint16_t)(uintptr_t)sv[i].s) { key = nd->morph_map[k]; break; }
            }
            if (key == 0xFFu) tr.key_count = 0u; /* 形が使えない値が 1 つでもあればトラックごと破棄 */
            tr.vals[i][0] = (float)i;
            tr.vals[i][1] = (float)key;
        }
        if (tr.key_count == 0u) {
            tl->dropped_tracks++;
            return;
        }
        tr.val_arity = 2u;
        tr.additive_sum = false;    /* SVG 1.1: パスデータは加算できない */
        tr.accumulate_sum = false;
    } else if (is_set_tag) {
        if (!a_to) return;
        uint8_t ar = 1u;
        if (!parse_anim_key_value(a_to->val, a_to->val_len, prop, grads, vb_ref, tr.vals[0], &ar)) return;
        tr.key_count = 1u;
        tr.val_arity = ar;
    } else if (a_vals && a_vals->val_len > 0) {
        const char *vp = a_vals->val;
        const char *ve = a_vals->val + a_vals->val_len;
        uint8_t max_ar = 0u;
        bool overflow_keys = false;
        while (vp < ve) {
            const char *semi = (const char *)memchr(vp, ';', (size_t)(ve - vp));
            const char *seg_end = semi ? semi : ve;
            float tmp_v[4] = {0};
            uint8_t ar = 0u;
            if (parse_anim_key_value(vp, (size_t)(seg_end - vp), prop, grads, vb_ref, tmp_v, &ar)) {
                if (tr.key_count < SVG_ANIM_MAX_KEYS) {
                    memcpy(tr.vals[tr.key_count], tmp_v, sizeof(tmp_v));
                    if (ar > max_ar) max_ar = ar;
                    tr.key_count++;
                } else {
                    overflow_keys = true;
                    tl->dropped_keys++;
                }
            }
            vp = semi ? (semi + 1) : ve;
        }
        if (overflow_keys) {
            /* Issue #43: 上限超過の values は途中切り詰めで全区間がずれるためトラックごと破棄 */
            tl->dropped_tracks++;
            return;
        }
        if (tr.key_count == 0u) return;
        tr.val_arity = max_ar;
    } else {
        float v0[4] = {0}, v1[4] = {0};
        uint8_t ar0 = 0u, ar1 = 0u;
        if (a_from) {
            if (!parse_anim_key_value(a_from->val, a_from->val_len, prop, grads, vb_ref, v0, &ar0)) return;
        } else {
            get_anim_base_value(nd, prop, v0, &ar0);
            if (filter_key) v0[0] = ctx->fx.param[filter_key - 1u];
        }
        if (a_to) {
            if (!parse_anim_key_value(a_to->val, a_to->val_len, prop, grads, vb_ref, v1, &ar1)) return;
        } else if (a_by) {
            float dv[4] = {0};
            if (!parse_anim_key_value(a_by->val, a_by->val_len, prop, grads, vb_ref, dv, &ar1)) return;
            for (int k = 0; k < 4; ++k) v1[k] = v0[k] + dv[k];
        } else {
            return;
        }
        memcpy(tr.vals[0], v0, sizeof(v0));
        memcpy(tr.vals[1], v1, sizeof(v1));
        tr.key_count = 2u;
        tr.val_arity = (ar1 > ar0) ? ar1 : ar0;
    }

    if (filter_key && tr.additive_sum) {
        for (uint8_t i = 0u; i < tr.key_count; ++i) tr.vals[i][0] += ctx->fx.param[filter_key - 1u];
        tr.additive_sum = false;
    }

    /* keyTimes パース（省略時は等間隔） */
    bool has_kt = false;
    const xml_attr_t *a_kt = find_attr(attrs, attr_count, "keyTimes");
    if (a_kt && tr.key_count > 1u) {
        const char *kp = a_kt->val;
        const char *ke = a_kt->val + a_kt->val_len;
        uint8_t kc = 0u;
        while (kp < ke && kc <= tr.key_count) {
            const char *semi = (const char *)memchr(kp, ';', (size_t)(ke - kp));
            const char *seg_end = semi ? semi : ke;
            const char *tp = kp;
            float tv = 0.0f;
            if (parse_float_token(&tp, seg_end, &tv)) {
                if (kc < tr.key_count) tr.key_times[kc] = tv;
                kc++;
            }
            kp = semi ? (semi + 1) : ke;
        }
        if (kc == tr.key_count) has_kt = true;
        /* 値と個数が違えば、その動きは無効 (SVG 1.1)。paced では keyTimes を見ない。
         * keyPoints のない animateMotion は、道のりの点の数と比べる決まりなので、等間隔のままにする */
        const bool paced = a_cm && STREQ_CI_LIT(a_cm->val, a_cm->val_len, "paced");
        const bool free_motion = prop == SVG_ANIM_MOTION && !find_attr(attrs, attr_count, "keyPoints");
        if (!has_kt && !paced && !free_motion) {
            tl->dropped_tracks++;
            return;
        }
    }
    if (!has_kt && tr.key_count > 1u) {
        if (tr.calc_mode == SVG_ANIM_CALC_DISCRETE) {
            for (uint8_t i = 0; i < tr.key_count; ++i) {
                tr.key_times[i] = (float)i / (float)tr.key_count;
            }
        } else {
            for (uint8_t i = 0; i < tr.key_count; ++i) {
                tr.key_times[i] = (float)i / (float)(tr.key_count - 1u);
            }
        }
    }

    /* keySplines パース（calcMode="spline" 時、省略時は線形 0 0 1 1） */
    for (uint8_t i = 0; i + 1u < tr.key_count; ++i) {
        tr.splines[i][0] = 0.0f; tr.splines[i][1] = 0.0f;
        tr.splines[i][2] = 1.0f; tr.splines[i][3] = 1.0f;
    }
    const xml_attr_t *a_ks = find_attr(attrs, attr_count, "keySplines");
    if (a_ks && tr.key_count > 1u) {
        const char *kp = a_ks->val;
        const char *ke = a_ks->val + a_ks->val_len;
        uint8_t sc = 0u;
        while (kp < ke && sc + 1u < tr.key_count) {
            const char *semi = (const char *)memchr(kp, ';', (size_t)(ke - kp));
            const char *seg_end = semi ? semi : ke;
            const char *tp = kp;
            float s0, s1, s2, s3;
            if (parse_float_token(&tp, seg_end, &s0) &&
                parse_float_token(&tp, seg_end, &s1) &&
                parse_float_token(&tp, seg_end, &s2) &&
                parse_float_token(&tp, seg_end, &s3)) {
                tr.splines[sc][0] = s0; tr.splines[sc][1] = s1;
                tr.splines[sc][2] = s2; tr.splines[sc][3] = s3;
                sc++;
            }
            kp = semi ? (semi + 1) : ke;
        }
    }

    if (prop >= SVG_ANIM_XFORM_TRANSLATE && prop <= SVG_ANIM_MOTION) {
        nd->has_xform_anim = true;
    } else if (prop >= SVG_ANIM_PATH_SHAPE) {
        nd->has_path_anim = true;
    } else {
        nd->has_style_anim = true;
        switch (prop) {
            case SVG_ANIM_ATTR_FILL:
            case SVG_ANIM_ATTR_FILL_OPACITY:
                nd->anim_style_mask |= IR_STYLE_MASK_FILL;
                if (nd->is_group) nd->anim_style_mask |= IR_STYLE_MASK_FILL_INHERIT;
                break;
            case SVG_ANIM_ATTR_STROKE:
            case SVG_ANIM_ATTR_STROKE_OPACITY:
                nd->anim_style_mask |= IR_STYLE_MASK_STROKE;
                if (nd->is_group) nd->anim_style_mask |= IR_STYLE_MASK_STROKE_INHERIT;
                break;
            case SVG_ANIM_ATTR_STROKE_WIDTH:
                nd->anim_style_mask |= IR_STYLE_MASK_STROKE_WIDTH;
                if (nd->is_group) nd->anim_style_mask |= IR_STYLE_MASK_STROKE_INHERIT;
                break;
            case SVG_ANIM_ATTR_OPACITY:
                nd->anim_style_mask |= IR_STYLE_MASK_OPACITY;
                break;
            case SVG_ANIM_ATTR_VISIBILITY:
                nd->anim_style_mask |= IR_STYLE_MASK_VISIBILITY;
                break;
            default:
                break;
        }
    }
    tl->tracks[tl->track_count++] = tr;
}

static void track_add_begin_time(svg_anim_track_t *tr, float t_ms) {
    for (uint8_t i = 0u; i < tr->begin_count; ++i) {
        if (fabsf(tr->begin_times[i] - t_ms) < 1e-3f) return;
    }
    if (tr->begin_count >= SVG_ANIM_MAX_BEGINS) return;
    uint8_t pos = tr->begin_count++;
    while (pos > 0u && tr->begin_times[pos - 1u] > t_ms) {
        tr->begin_times[pos] = tr->begin_times[pos - 1u];
        pos--;
    }
    tr->begin_times[pos] = t_ms;
}

static float interp_track_active_dur(const svg_anim_track_t *tr) {
    if (tr->is_set) return (tr->dur_ms > 0.0f) ? tr->dur_ms : -1.0f;
    if (tr->dur_ms <= 0.0f) return 0.0f;
    float rc_dur = tr->repeat_indefinite ? -1.0f : (tr->dur_ms * tr->repeat_count);
    float rd_dur = tr->repeat_dur_ms;
    if (rd_dur == 0.0f) return rc_dur;
    if (rd_dur < 0.0f) return (tr->has_repeat_count && !tr->repeat_indefinite) ? rc_dur : -1.0f;
    if (tr->has_repeat_count && !tr->repeat_indefinite && rc_dur < rd_dur) return rc_dur;
    return rd_dur;
}

/* Issue #41: 全トラックの begin リスト・id.begin/end±offset (前方参照・循環防止) を解決 */
static SVG_NOINLINE void resolve_anim_begins(svg_anim_timeline_t *tl) {
    if (!tl || tl->track_count == 0u) return;

    /* Pass 0: 絶対時刻 (数値・時計表記) のみ先に抽出 */
    for (size_t i = 0u; i < tl->track_count; ++i) {
        svg_anim_track_t *tr = &tl->tracks[i];
        if (!tr->begin_str || tr->begin_str_len == 0u) continue;
        const char *p = tr->begin_str;
        const char *e = tr->begin_str + tr->begin_str_len;
        while (p < e) {
            const char *semi = (const char *)memchr(p, ';', (size_t)(e - p));
            const char *se = semi ? semi : e;
            const char *ts = p, *te = se;
            while (ts < te && isspace((unsigned char)*ts)) ts++;
            while (te > ts && isspace((unsigned char)te[-1])) te--;
            float ms = 0.0f;
            if (te > ts && parse_anim_time_ms(ts, (size_t)(te - ts), &ms)) {
                /* 数値トークンの後ろにゴミがないことも確認 (id.end 等を誤認識しない) */
                const char *dot = (const char *)memchr(ts, '.', (size_t)(te - ts));
                bool looks_sync = false;
                if (dot && dot + 1 < te && isalpha((unsigned char)dot[1])) looks_sync = true;
                if (!looks_sync && (isdigit((unsigned char)*ts) || *ts == '+' || *ts == '-' || *ts == '.')) {
                    track_add_begin_time(tr, ms);
                }
            }
            p = semi ? (semi + 1) : e;
        }
    }

    /* Pass 1..N: id.begin / id.end (+ / - offset) を不動点反復で解決 (循環は未解決のまま開始しない) */
    for (size_t pass = 0u; pass < tl->track_count; ++pass) {
        bool changed = false;
        for (size_t i = 0u; i < tl->track_count; ++i) {
            svg_anim_track_t *tr = &tl->tracks[i];
            if (!tr->begin_str || tr->begin_str_len == 0u) continue;
            const char *p = tr->begin_str;
            const char *e = tr->begin_str + tr->begin_str_len;
            while (p < e) {
                const char *semi = (const char *)memchr(p, ';', (size_t)(e - p));
                const char *se = semi ? semi : e;
                const char *ts = p, *te = se;
                while (ts < te && isspace((unsigned char)*ts)) ts++;
                while (te > ts && isspace((unsigned char)te[-1])) te--;
                const char *dot = (const char *)memchr(ts, '.', (size_t)(te - ts));
                if (dot && dot > ts && dot + 1 < te) {
                    const char *ref_id = ts;
                    size_t ref_len = (size_t)(dot - ts);
                    const char *ev = dot + 1;
                    bool is_end = false;
                    const char *rest = NULL;
                    if ((size_t)(te - ev) >= 5u && STREQ_CI_LIT(ev, 5u, "begin")) {
                        is_end = false;
                        rest = ev + 5u;
                    } else if ((size_t)(te - ev) >= 3u && STREQ_CI_LIT(ev, 3u, "end")) {
                        is_end = true;
                        rest = ev + 3u;
                    }
                    if (rest) {
                        while (rest < te && isspace((unsigned char)*rest)) rest++;
                        float off_ms = 0.0f;
                        bool off_ok = true;
                        if (rest < te) {
                            float sign = 1.0f;
                            if (*rest == '+') { rest++; }
                            else if (*rest == '-') { sign = -1.0f; rest++; }
                            else { off_ok = false; }
                            while (rest < te && isspace((unsigned char)*rest)) rest++;
                            float mag = 0.0f;
                            if (off_ok && parse_anim_time_ms(rest, (size_t)(te - rest), &mag)) {
                                off_ms = sign * mag;
                            } else {
                                off_ok = false;
                            }
                        }
                        if (off_ok) {
                            for (size_t j = 0u; j < tl->track_count; ++j) {
                                if (i == j) continue;
                                const svg_anim_track_t *src = &tl->tracks[j];
                                if (!src->anim_id || src->anim_id_len != ref_len ||
                                    memcmp(src->anim_id, ref_id, ref_len) != 0) continue;
                                if (src->begin_count == 0u) continue;
                                float adur = is_end ? interp_track_active_dur(src) : 0.0f;
                                if (is_end && adur <= 0.0f) continue;
                                for (uint8_t k = 0u; k < src->begin_count; ++k) {
                                    uint8_t prev_cnt = tr->begin_count;
                                    track_add_begin_time(tr, src->begin_times[k] + adur + off_ms);
                                    if (tr->begin_count != prev_cnt) changed = true;
                                }
                            }
                        }
                    }
                }
                p = semi ? (semi + 1) : e;
            }
        }
        if (!changed) break;
    }

    /* 一時 XML 参照ポインタをクリア (呼び出し側が svg_xml を解放しても安全) */
    for (size_t i = 0u; i < tl->track_count; ++i) {
        tl->tracks[i].anim_id = NULL;
        tl->tracks[i].anim_id_len = 0u;
        tl->tracks[i].begin_str = NULL;
        tl->tracks[i].begin_str_len = 0u;
    }
}

/* Issue #19: clip-path="url(#id)" から id 部分を抽出 */
static bool extract_url_ref_id(const char *v, size_t len, const char **out_id, size_t *out_len) {
    while (len > 0 && isspace((unsigned char)*v)) { v++; len--; }
    if (len < 6u) return false;
    if (!((v[0] == 'u' || v[0] == 'U') &&
          (v[1] == 'r' || v[1] == 'R') &&
          (v[2] == 'l' || v[2] == 'L') && v[3] == '(')) {
        return false;
    }
    const char *p = v + 4;
    const char *e = v + len;
    while (p < e && (isspace((unsigned char)*p) || *p == '\'' || *p == '"')) p++;
    if (p >= e || *p != '#') return false;
    p++;
    const char *id_s = p;
    while (p < e && *p != ')' && *p != '\'' && *p != '"' && !isspace((unsigned char)*p)) p++;
    if (p == id_s) return false;
    *out_id = id_s;
    *out_len = (size_t)(p - id_s);
    return true;
}


/* =========================================================================
 * Issue #51: <marker> (marker-start / marker-mid / marker-end) 展開
 * ========================================================================= */
#define SVG_MAX_MARKER_MIDS 30u

typedef struct {
    float x, y;
    float in_ang;
    float out_ang;
    bool  has_in;
    bool  has_out;
} svg_marker_vtx_t;

typedef struct {
    svg_marker_vtx_t start;
    svg_marker_vtx_t end;
    svg_marker_vtx_t mids[SVG_MAX_MARKER_MIDS];
    uint16_t         mid_count;
    uint16_t         vtx_count;
} svg_marker_geom_t;

static float marker_bisect_angle(float a_in, float a_out) {
    float vx = cosf(a_in) + cosf(a_out);
    float vy = sinf(a_in) + sinf(a_out);
    if (vx * vx + vy * vy < 1e-10f) return a_in + (float)(M_PI * 0.5);
    return atan2f(vy, vx);
}

static void marker_geom_add_seg(
    svg_marker_geom_t *mg,
    float x0, float y0, float x1, float y1,
    float in_ang, float out_ang, bool has_dir
) {
    if (mg->vtx_count == 0u) {
        mg->start.x = x0; mg->start.y = y0;
        mg->start.has_in = false;
        mg->start.has_out = has_dir;
        mg->start.out_ang = in_ang;
        mg->end.x = x1; mg->end.y = y1;
        mg->end.has_in = has_dir;
        mg->end.in_ang = out_ang;
        mg->end.has_out = false;
        mg->vtx_count = 2u;
        return;
    }
    if (mg->mid_count < SVG_MAX_MARKER_MIDS) {
        svg_marker_vtx_t mid = mg->end;
        mid.has_out = has_dir;
        mid.out_ang = in_ang;
        mg->mids[mg->mid_count++] = mid;
    }
    mg->end.x = x1; mg->end.y = y1;
    mg->end.has_in = has_dir;
    mg->end.in_ang = out_ang;
    mg->end.has_out = false;
    mg->vtx_count++;
}

static void collect_path_marker_geom(const char *d, size_t d_len, svg_marker_geom_t *mg) {
    memset(mg, 0, sizeof(*mg));
    if (!d || d_len == 0u) return;
    const char *p = d;
    const char *end = d + d_len;
    char cmd = 0, prev_cmd = 0;
    float cx = 0.0f, cy = 0.0f, sx = 0.0f, sy = 0.0f;
    float last_cp_x = 0.0f, last_cp_y = 0.0f;

    while (p < end) {
        skip_ws_comma(&p, end);
        if (p >= end) break;
        if (cc_is_alpha(*p)) cmd = *p++;
        else if (cmd == 0) break;

        switch (cmd) {
            case 'M': case 'm': {
                float x, y;
                if (!parse_float_token(&p, end, &x) || !parse_float_token(&p, end, &y)) return;
                if (cmd == 'm') { x += cx; y += cy; }
                cx = sx = x; cy = sy = y;
                if (mg->vtx_count == 0u) {
                    mg->start.x = cx; mg->start.y = cy;
                    mg->end.x = cx; mg->end.y = cy;
                    mg->vtx_count = 1u;
                }
                prev_cmd = cmd;
                cmd = (cmd == 'M') ? 'L' : 'l';
                break;
            }
            case 'L': case 'l': case 'H': case 'h': case 'V': case 'v': {
                float nx = cx, ny = cy;
                if (cmd == 'H' || cmd == 'h') {
                    float x; if (!parse_float_token(&p, end, &x)) return;
                    nx = (cmd == 'h') ? (cx + x) : x;
                } else if (cmd == 'V' || cmd == 'v') {
                    float y; if (!parse_float_token(&p, end, &y)) return;
                    ny = (cmd == 'v') ? (cy + y) : y;
                } else {
                    float x, y;
                    if (!parse_float_token(&p, end, &x) || !parse_float_token(&p, end, &y)) return;
                    if (cmd == 'l') { x += cx; y += cy; }
                    nx = x; ny = y;
                }
                float dx = nx - cx, dy = ny - cy;
                bool hd = (dx * dx + dy * dy > 1e-10f);
                float ang = hd ? atan2f(dy, dx) : 0.0f;
                marker_geom_add_seg(mg, cx, cy, nx, ny, ang, ang, hd);
                cx = nx; cy = ny;
                prev_cmd = cmd;
                break;
            }
            case 'C': case 'c': case 'S': case 's': {
                float x1, y1, x2, y2, x, y;
                if (cmd == 'C' || cmd == 'c') {
                    if (!parse_float_token(&p, end, &x1) || !parse_float_token(&p, end, &y1) ||
                        !parse_float_token(&p, end, &x2) || !parse_float_token(&p, end, &y2) ||
                        !parse_float_token(&p, end, &x)  || !parse_float_token(&p, end, &y)) return;
                    if (cmd == 'c') { x1 += cx; y1 += cy; x2 += cx; y2 += cy; x += cx; y += cy; }
                } else {
                    if (!parse_float_token(&p, end, &x2) || !parse_float_token(&p, end, &y2) ||
                        !parse_float_token(&p, end, &x)  || !parse_float_token(&p, end, &y)) return;
                    x1 = cx; y1 = cy;
                    if (prev_cmd == 'C' || prev_cmd == 'c' || prev_cmd == 'S' || prev_cmd == 's') {
                        x1 = 2.0f * cx - last_cp_x;
                        y1 = 2.0f * cy - last_cp_y;
                    }
                    if (cmd == 's') { x2 += cx; y2 += cy; x += cx; y += cy; }
                }
                float dx0 = x1 - cx, dy0 = y1 - cy;
                if (dx0 * dx0 + dy0 * dy0 <= 1e-10f) { dx0 = x2 - cx; dy0 = y2 - cy; }
                if (dx0 * dx0 + dy0 * dy0 <= 1e-10f) { dx0 = x - cx; dy0 = y - cy; }
                float dx1 = x - x2, dy1 = y - y2;
                if (dx1 * dx1 + dy1 * dy1 <= 1e-10f) { dx1 = x - x1; dy1 = y - y1; }
                if (dx1 * dx1 + dy1 * dy1 <= 1e-10f) { dx1 = x - cx; dy1 = y - cy; }
                bool hd = (dx0 * dx0 + dy0 * dy0 > 1e-10f) || (dx1 * dx1 + dy1 * dy1 > 1e-10f);
                marker_geom_add_seg(mg, cx, cy, x, y, atan2f(dy0, dx0), atan2f(dy1, dx1), hd);
                last_cp_x = x2; last_cp_y = y2;
                cx = x; cy = y;
                prev_cmd = cmd;
                break;
            }
            case 'Q': case 'q': case 'T': case 't': {
                float qx, qy, x, y;
                if (cmd == 'Q' || cmd == 'q') {
                    if (!parse_float_token(&p, end, &qx) || !parse_float_token(&p, end, &qy) ||
                        !parse_float_token(&p, end, &x)  || !parse_float_token(&p, end, &y)) return;
                    if (cmd == 'q') { qx += cx; qy += cy; x += cx; y += cy; }
                } else {
                    if (!parse_float_token(&p, end, &x) || !parse_float_token(&p, end, &y)) return;
                    qx = cx; qy = cy;
                    if (prev_cmd == 'Q' || prev_cmd == 'q' || prev_cmd == 'T' || prev_cmd == 't') {
                        qx = 2.0f * cx - last_cp_x;
                        qy = 2.0f * cy - last_cp_y;
                    }
                    if (cmd == 't') { x += cx; y += cy; }
                }
                float dx0 = qx - cx, dy0 = qy - cy;
                if (dx0 * dx0 + dy0 * dy0 <= 1e-10f) { dx0 = x - cx; dy0 = y - cy; }
                float dx1 = x - qx, dy1 = y - qy;
                if (dx1 * dx1 + dy1 * dy1 <= 1e-10f) { dx1 = x - cx; dy1 = y - cy; }
                bool hd = (dx0 * dx0 + dy0 * dy0 > 1e-10f);
                marker_geom_add_seg(mg, cx, cy, x, y, atan2f(dy0, dx0), atan2f(dy1, dx1), hd);
                last_cp_x = qx; last_cp_y = qy;
                cx = x; cy = y;
                prev_cmd = cmd;
                break;
            }
            case 'A': case 'a': {
                float rx, ry, rot, x, y;
                int la = 0, sw = 0;
                if (!parse_float_token(&p, end, &rx) || !parse_float_token(&p, end, &ry) ||
                    !parse_float_token(&p, end, &rot) ||
                    !parse_arc_flag(&p, end, &la) || !parse_arc_flag(&p, end, &sw) ||
                    !parse_float_token(&p, end, &x) || !parse_float_token(&p, end, &y)) return;
                if (cmd == 'a') { x += cx; y += cy; }
                float dx = x - cx, dy = y - cy;
                bool hd = (dx * dx + dy * dy > 1e-10f);
                float ang = hd ? atan2f(dy, dx) : 0.0f;
                marker_geom_add_seg(mg, cx, cy, x, y, ang, ang, hd);
                cx = x; cy = y;
                prev_cmd = cmd;
                break;
            }
            case 'Z': case 'z': {
                float dx = sx - cx, dy = sy - cy;
                bool hd = (dx * dx + dy * dy > 1e-10f);
                float ang = hd ? atan2f(dy, dx) : 0.0f;
                marker_geom_add_seg(mg, cx, cy, sx, sy, ang, ang, hd);
                cx = sx; cy = sy;
                prev_cmd = cmd;
                cmd = 0;
                break;
            }
            default:
                return;
        }
    }
}

static void collect_points_marker_geom(
    const char *pts, size_t pts_len, bool is_polygon, svg_marker_geom_t *mg
) {
    memset(mg, 0, sizeof(*mg));
    if (!pts || pts_len == 0u) return;
    const char *p = pts;
    const char *end = pts + pts_len;
    float x0 = 0.0f, y0 = 0.0f, px = 0.0f, py = 0.0f;
    bool first = true;
    while (parse_float_token(&p, end, &px) && parse_float_token(&p, end, &py)) {
        if (first) {
            x0 = px; y0 = py;
            mg->start.x = px; mg->start.y = py;
            mg->end.x = px; mg->end.y = py;
            mg->vtx_count = 1u;
            first = false;
        } else {
            float dx = px - mg->end.x, dy = py - mg->end.y;
            bool hd = (dx * dx + dy * dy > 1e-10f);
            float ang = hd ? atan2f(dy, dx) : 0.0f;
            marker_geom_add_seg(mg, mg->end.x, mg->end.y, px, py, ang, ang, hd);
        }
    }
    if (is_polygon && mg->vtx_count >= 2u) {
        float dx = x0 - mg->end.x, dy = y0 - mg->end.y;
        bool hd = (dx * dx + dy * dy > 1e-10f);
        float ang = hd ? atan2f(dy, dx) : 0.0f;
        marker_geom_add_seg(mg, mg->end.x, mg->end.y, x0, y0, ang, ang, hd);
    }
}

static SVG_NOINLINE bool find_prop_url(
    const svg_def_table_t *defs, const char *tag, size_t tag_len,
    const xml_attr_t *attrs, size_t attr_count, const char *prop_name,
    const char **out_id, size_t *out_len
) {
    const char *val = NULL;
    size_t vlen = 0u;
    return find_prop(defs, tag, tag_len, attrs, attr_count, prop_name, &val, &vlen) &&
           extract_url_ref_id(val, vlen, out_id, out_len);
}

/* =========================================================================
 * filter="url(#id)" / filter: blur() drop-shadow() opacity()
 *
 * <filter> の部品のつながりを、「元の絵を、違う見せ方で何枚か重ねる」形 (ir_filter_layer_t の並び) に直す。
 * ぼかし・ずらし・1 色で塗る・濃さの変更・ゆがみは 1 枚の見せ方で表せるので、
 * 影、光、ネオン、にじみ、手描き風のゆれは、途中の絵を持たずに描ける。
 * 表せない部品は、入力をそのまま通す (絵が消えるより、効果が弱いほうがよい)。
 * ========================================================================= */
static uint8_t fx_param(svg_filter_work_t *w, float v, bool keep) {
    if ((v == 0.0f && !keep) || w->param_count >= IR_MAX_FILTER_PARAMS) return 0u;
    w->param[w->param_count++] = v;
    return w->param_count;
}

static float fx_value(const svg_filter_work_t *w, uint8_t key, float def) {
    return key ? w->param[key - 1u] : def;
}

/* 2 つのぼかしを続けると、分散が足し算になる */
static uint8_t fx_join_blur(svg_filter_work_t *w, uint8_t a, uint8_t b) {
    if (a == 0u || b == 0u) return a ? a : b;
    const float x = fx_value(w, a, 0.0f), y = fx_value(w, b, 0.0f);
    return fx_param(w, sqrtf(x * x + y * y), false);
}

static uint8_t fx_join_sum(svg_filter_work_t *w, uint8_t a, uint8_t b) {
    if (a == 0u || b == 0u) return a ? a : b;
    return fx_param(w, fx_value(w, a, 0.0f) + fx_value(w, b, 0.0f), false);
}

static void fx_blur(svg_filter_work_t *w, svg_filter_result_t *r, uint8_t sx, uint8_t sy, bool linear) {
    for (uint32_t i = 0u; i < r->count; ++i) {
        r->layer[i].sx = fx_join_blur(w, r->layer[i].sx, sx);
        r->layer[i].sy = fx_join_blur(w, r->layer[i].sy, sy);
        if (linear) r->layer[i].flags |= IR_FILTER_LINEAR_RGB;
    }
}

static void fx_offset(svg_filter_work_t *w, svg_filter_result_t *r, uint8_t dx, uint8_t dy) {
    for (uint32_t i = 0u; i < r->count; ++i) {
        r->layer[i].dx = fx_join_sum(w, r->layer[i].dx, dx);
        r->layer[i].dy = fx_join_sum(w, r->layer[i].dy, dy);
    }
}

/* 濃さ = gain * 濃さ + bias */
static void fx_alpha(svg_filter_work_t *w, svg_filter_result_t *r, float gain, float bias) {
    if (gain == 1.0f && bias == 0.0f) return;
    for (uint32_t i = 0u; i < r->count; ++i) {
        ir_filter_layer_t *l = &r->layer[i];
        const float g = fx_value(w, l->gain, 1.0f), b = fx_value(w, l->bias, 0.0f);
        l->gain = fx_param(w, g * gain, true);
        l->bias = fx_param(w, b * gain + bias, false);
    }
}

static void fx_color(svg_filter_result_t *r, uint32_t rgba) {
    for (uint32_t i = 0u; i < r->count; ++i) {
        ir_filter_layer_t *l = &r->layer[i];
        uint32_t a = rgba & 0xFFu;
        if (l->flags & (IR_FILTER_SOLID | IR_FILTER_FLOOD)) a = (a * (l->rgba & 0xFFu) + 127u) / 255u;
        else l->flags |= IR_FILTER_SOLID;
        l->rgba = (rgba & 0xFFFFFF00u) | a;
    }
}

/* top を上に重ねる。多すぎれば下のものから捨てる */
static void fx_over(svg_filter_result_t *r, const svg_filter_result_t *top) {
    for (uint32_t i = 0u; i < top->count; ++i) {
        if (r->count == IR_MAX_FILTER_LAYERS) {
            memmove(&r->layer[0], &r->layer[1], (IR_MAX_FILTER_LAYERS - 1u) * sizeof(r->layer[0]));
            r->count--;
        }
        r->layer[r->count++] = top->layer[i];
    }
}

static void fx_source(svg_filter_result_t *r, bool alpha_only) {
    memset(r, 0, sizeof(*r));
    r->count = 1u;
    if (alpha_only) {
        r->layer[0].flags = IR_FILTER_SOLID;
        r->layer[0].rgba = 0x000000FFu;
    }
}

static void fx_shadow(svg_filter_work_t *w, svg_filter_result_t *r, uint8_t dx, uint8_t dy, uint8_t sx, uint8_t sy,
                      uint32_t rgba, bool linear) {
    svg_filter_result_t below = *r;
    fx_color(&below, rgba);
    fx_blur(w, &below, sx, sy, linear);
    fx_offset(w, &below, dx, dy);
    fx_over(&below, r);
    *r = below;
}

/* in="..." の指すもの。なければ直前の結果 */
static void fx_input(const svg_filter_work_t *w, const xml_attr_t *a, svg_filter_result_t *out) {
    if (a && STREQ_CI_LIT(a->val, a->val_len, "SourceGraphic")) {
        fx_source(out, false);
        return;
    }
    if (a && STREQ_CI_LIT(a->val, a->val_len, "SourceAlpha")) {
        fx_source(out, true);
        return;
    }
    if (a) {
        for (uint32_t i = w->result_count; i-- > 0u;) {
            if (w->result[i].name_len == a->val_len && a->val_len > 0u && memcmp(w->result[i].name, a->val, a->val_len) == 0) {
                *out = w->result[i];
                return;
            }
        }
    }
    *out = w->last;
}

/* 次の開きタグ。中身へは入らず、閉じタグは depth で数える。p は属性の後ろへ進む */
static bool fx_next_tag(const char **io_p, const char *end, int *io_depth, const char **tag, size_t *tag_len,
                        xml_attr_t *attrs, size_t *attr_count, bool *self_closing) {
    const char *p = *io_p;
    while (p < end) {
        p = scan_char(p, end, '<');
        if (p + 1 >= end) break;
        p++;
        if (*p == '!' || *p == '?') {
            p = (end - p >= 3 && p[1] == '-' && p[2] == '-') ? scan_comment_end(p + 3, end) : skip_tag_body(p, end);
            continue;
        }
        if (*p == '/') {
            p = skip_tag_body(p, end);
            if (--*io_depth < 0) break;
            continue;
        }
        *tag = p;
        while (p < end && !cc_is_tag_end(*p)) p++;
        *tag_len = (size_t)(p - *tag);
        *attr_count = parse_tag_attrs(&p, end, attrs, self_closing);
        if (!*self_closing) ++*io_depth;
        *io_p = p;
        return true;
    }
    *io_p = end;
    return false;
}

static float fx_number(const xml_attr_t *attrs, size_t n, const char *name, float def) {
    const xml_attr_t *a = find_attr(attrs, n, name);
    float v = def;
    if (a) {
        const char *p = a->val;
        if (!parse_float_token(&p, a->val + a->val_len, &v)) v = def;
    }
    return v;
}

/* "a" または "a b"。1 つだけなら、2 つとも同じ番号になる (動かすときも一緒に動く) */
static void fx_pair(svg_filter_work_t *w, const xml_attr_t *attrs, size_t n, const char *name, float def, bool keep,
                    uint8_t *out_x, uint8_t *out_y) {
    const xml_attr_t *a = find_attr(attrs, n, name);
    float x = def, y = def;
    bool two = false;
    if (a) {
        const char *p = a->val, *e = a->val + a->val_len;
        if (!parse_float_token(&p, e, &x)) x = def;
        else two = parse_float_token(&p, e, &y);
    }
    if (x < 0.0f) x = 0.0f;
    if (y < 0.0f) y = 0.0f;
    *out_x = fx_param(w, x, keep);
    *out_y = two ? fx_param(w, y, keep) : *out_x;
}

static uint32_t fx_flood(const svg_def_table_t *defs, const char *tag, size_t tag_len, const xml_attr_t *attrs, size_t n) {
    const char *v;
    size_t vl;
    uint32_t rgba = 0x000000FFu;
    bool none = false;
    if (find_prop(defs, tag, tag_len, attrs, n, "flood-color", &v, &vl)) {
        uint32_t c;
        if (parse_solid_color(v, vl, &c, &none)) rgba = c;
    }
    float o = 1.0f;
    if (find_prop(defs, tag, tag_len, attrs, n, "flood-opacity", &v, &vl)) {
        const char *p = v;
        if (!parse_float_token(&p, v + vl, &o)) o = 1.0f;
        else if (p < v + vl && *p == '%') o *= 0.01f;
    }
    return apply_alpha_scale(rgba, o);
}

static uint32_t fx_srgb8(float v, bool linear) {
    v = (v < 0.0f) ? 0.0f : (v > 1.0f) ? 1.0f : v;
    if (linear) v = (v <= 0.0031308f) ? v * 12.92f : 1.055f * powf(v, 1.0f / 2.4f) - 0.055f;
    return (uint32_t)(v * 255.0f + 0.5f);
}

static void fx_matrix(svg_filter_work_t *w, svg_filter_result_t *r, const xml_attr_t *values, bool linear) {
    float m[20];
    const char *p = values->val, *e = values->val + values->val_len;
    for (uint32_t i = 0u; i < 20u; ++i) if (!parse_float_token(&p, e, &m[i])) return;
    bool constant = true;
    for (uint32_t row = 0u; row < 3u; ++row) {
        for (uint32_t c = 0u; c < 3u; ++c) if (fabsf(m[row * 5u + c]) > 0.01f) constant = false;
    }
    if (constant) { /* 元の色を使わない: 影や光の色づけ */
        fx_color(r, (fx_srgb8(m[3] + m[4], linear) << 24) | (fx_srgb8(m[8] + m[9], linear) << 16) |
                    (fx_srgb8(m[13] + m[14], linear) << 8) | 0xFFu);
    }
    fx_alpha(w, r, m[18], m[19]);
}

/* <feMerge> と <feComponentTransfer> の子。body は開きタグの直後 */
static SVG_NOINLINE void fx_children(svg_filter_work_t *w, const char *body, const char *end, bool merge, svg_filter_result_t *r) {
    xml_attr_t attrs[MAX_TAG_ATTRS];
    const char *tag;
    size_t tag_len, n;
    int depth = 0;
    bool sc;
    if (merge) r->count = 0u;
    while (fx_next_tag(&body, end, &depth, &tag, &tag_len, attrs, &n, &sc)) {
        if (merge && STREQ_CI_LIT(tag, tag_len, "feMergeNode")) {
            svg_filter_result_t in;
            fx_input(w, find_attr(attrs, n, "in"), &in);
            fx_over(r, &in);
        } else if (!merge && STREQ_CI_LIT(tag, tag_len, "feFuncA")) {
            const xml_attr_t *t = find_attr(attrs, n, "type"), *tv = find_attr(attrs, n, "tableValues");
            if (t && STREQ_CI_LIT(t->val, t->val_len, "linear")) {
                fx_alpha(w, r, fx_number(attrs, n, "slope", 1.0f), fx_number(attrs, n, "intercept", 0.0f));
            } else if (t && tv && STREQ_CI_LIT(t->val, t->val_len, "table")) {
                const char *p = tv->val, *e = tv->val + tv->val_len;
                float a, b;
                if (parse_float_token(&p, e, &a) && parse_float_token(&p, e, &b)) fx_alpha(w, r, b - a, a);
            }
        }
    }
}

static uint8_t fx_channel(const xml_attr_t *a) {
    if (a && a->val_len == 1u) {
        if (a->val[0] == 'R') return 0u;
        if (a->val[0] == 'G') return 1u;
        if (a->val[0] == 'B') return 2u;
    }
    return 3u;
}

static bool fx_is_source(const svg_filter_result_t *r) {
    if (r->count != 1u) return false;
    const ir_filter_layer_t *l = &r->layer[0];
    return !(l->flags & IR_FILTER_FLOOD) && (l->sx | l->sy | l->dx | l->dy | l->octaves | l->gain | l->bias) == 0u;
}

static bool fx_is_flood(const svg_filter_result_t *r) {
    return r->count == 1u && (r->layer[0].flags & IR_FILTER_FLOOD) != 0u;
}

static SVG_NOINLINE void fx_primitives(svg_interpreter_ctx_t *ctx, const svg_def_table_t *defs, const char *p, const char *end, bool linear_all) {
    svg_filter_work_t *w = &ctx->fx;
    xml_attr_t attrs[MAX_TAG_ATTRS];
    const char *tag;
    size_t tag_len, n;
    bool sc;
    int depth = 0;
    while (fx_next_tag(&p, end, &depth, &tag, &tag_len, attrs, &n, &sc)) {
        if (depth > (sc ? 0 : 1)) continue; /* 部品の中の子は、部品ごとに読む */
        if (tag_len < 3u || (tag[0] != 'f' && tag[0] != 'F') || (tag[1] != 'e' && tag[1] != 'E')) continue;
        bool linear = linear_all;
        const char *v;
        size_t vl;
        if (find_prop(defs, tag, tag_len, attrs, n, "color-interpolation-filters", &v, &vl)) linear = !STREQ_CI_LIT(v, vl, "sRGB");
        const bool moves = !sc && ctx->anim_timeline != NULL && element_has_direct_anim_child(p, end, NULL);
        uint8_t key[SVG_FX_ANIM_ATTRS] = { 0u }; /* k_fx_anim_attr の順 */
        svg_filter_result_t r, b;
        fx_input(w, find_attr(attrs, n, "in"), &r);
        const xml_attr_t *in2 = find_attr(attrs, n, "in2");

        if (STREQ_CI_LIT(tag, tag_len, "feGaussianBlur")) {
            uint8_t sx, sy;
            fx_pair(w, attrs, n, "stdDeviation", 0.0f, moves, &sx, &sy);
            fx_blur(w, &r, sx, sy, linear);
            key[0] = sx;
        } else if (STREQ_CI_LIT(tag, tag_len, "feOffset")) {
            key[1] = fx_param(w, fx_number(attrs, n, "dx", 0.0f), moves);
            key[2] = fx_param(w, fx_number(attrs, n, "dy", 0.0f), moves);
            fx_offset(w, &r, key[1], key[2]);
        } else if (STREQ_CI_LIT(tag, tag_len, "feDropShadow")) {
            uint8_t sx, sy;
            fx_pair(w, attrs, n, "stdDeviation", 2.0f, moves, &sx, &sy);
            key[0] = sx;
            key[1] = fx_param(w, fx_number(attrs, n, "dx", 2.0f), moves);
            key[2] = fx_param(w, fx_number(attrs, n, "dy", 2.0f), moves);
            fx_shadow(w, &r, key[1], key[2], sx, sy, fx_flood(defs, tag, tag_len, attrs, n), linear);
        } else if (STREQ_CI_LIT(tag, tag_len, "feFlood")) {
            memset(&r, 0, sizeof(r));
            r.count = 1u;
            r.layer[0].flags = IR_FILTER_FLOOD;
            r.layer[0].rgba = fx_flood(defs, tag, tag_len, attrs, n);
        } else if (STREQ_CI_LIT(tag, tag_len, "feMerge")) {
            fx_children(w, p, sc ? p : end, true, &r);
        } else if (STREQ_CI_LIT(tag, tag_len, "feBlend")) {
            fx_input(w, in2, &b);
            fx_over(&b, &r);
            r = b;
        } else if (STREQ_CI_LIT(tag, tag_len, "feComposite")) {
            fx_input(w, in2, &b);
            const xml_attr_t *op = find_attr(attrs, n, "operator");
            if (!op || STREQ_CI_LIT(op->val, op->val_len, "over")) {
                fx_over(&b, &r);
                r = b;
            } else if (STREQ_CI_LIT(op->val, op->val_len, "arithmetic")) {
                const float k2 = fx_number(attrs, n, "k2", 0.0f), k3 = fx_number(attrs, n, "k3", 0.0f);
                if (fx_number(attrs, n, "k1", 0.0f) != 0.0f) r.count = 0u;
                fx_alpha(w, &r, k2, 0.0f);
                fx_alpha(w, &b, k3, 0.0f);
                if (k2 == 0.0f) r.count = 0u;
                if (k3 == 0.0f) b.count = 0u;
                fx_over(&b, &r);
                r = b;
            } else if (STREQ_CI_LIT(op->val, op->val_len, "in") && fx_is_flood(&r)) {
                const uint32_t rgba = r.layer[0].rgba;
                r = b;
                fx_color(&r, rgba);
            } else if (!(STREQ_CI_LIT(op->val, op->val_len, "in") && (fx_is_flood(&b) || (fx_is_source(&b) && fx_is_source(&r))))) {
                r.count = 0u; /* 形どうしの切り抜きは表せない */
            }
        } else if (STREQ_CI_LIT(tag, tag_len, "feColorMatrix")) {
            const xml_attr_t *t = find_attr(attrs, n, "type"), *vals = find_attr(attrs, n, "values");
            if (vals && (!t || STREQ_CI_LIT(t->val, t->val_len, "matrix"))) fx_matrix(w, &r, vals, linear);
        } else if (STREQ_CI_LIT(tag, tag_len, "feComponentTransfer")) {
            fx_children(w, p, sc ? p : end, false, &r);
        } else if (STREQ_CI_LIT(tag, tag_len, "feTurbulence")) {
            memset(&r, 0, sizeof(r));
            r.noise = true;
            ir_filter_layer_t *l = &r.layer[0];
            const float oct = fx_number(attrs, n, "numOctaves", 1.0f);
            l->octaves = (uint8_t)((oct < 1.0f) ? 0.0f : (oct > 6.0f) ? 6.0f : oct);
            const xml_attr_t *t = find_attr(attrs, n, "type");
            l->noise = (t && STREQ_CI_LIT(t->val, t->val_len, "fractalNoise")) ? 0u : 1u;
            fx_pair(w, attrs, n, "baseFrequency", 0.0f, moves, &l->fx, &l->fy);
            l->seed = fx_param(w, fx_number(attrs, n, "seed", 0.0f), moves);
            key[4] = l->fx;
            key[5] = l->seed;
        } else if (STREQ_CI_LIT(tag, tag_len, "feDisplacementMap")) {
            fx_input(w, in2, &b);
            const uint8_t scale = fx_param(w, fx_number(attrs, n, "scale", 0.0f), moves);
            if (b.noise) {
                const ir_filter_layer_t *t = &b.layer[0];
                const uint8_t cx = fx_channel(find_attr(attrs, n, "xChannelSelector"));
                const uint8_t cy = fx_channel(find_attr(attrs, n, "yChannelSelector"));
                for (uint32_t i = 0u; i < r.count; ++i) {
                    ir_filter_layer_t *l = &r.layer[i];
                    l->octaves = t->octaves;
                    l->noise = (uint8_t)(t->noise | (cx << 1) | (cy << 3));
                    l->fx = t->fx;
                    l->fy = t->fy;
                    l->seed = t->seed;
                    l->scale = scale;
                }
                key[3] = scale;
            }
        }
        if (moves && w->anim_count < SVG_FX_MAX_ANIMS) {
            w->anim[w->anim_count].body = p;
            memcpy(w->anim[w->anim_count].key, key, sizeof(key));
            w->anim_count++;
        }
        const xml_attr_t *name = find_attr(attrs, n, "result");
        r.name = name ? name->val : NULL;
        r.name_len = name ? (uint16_t)name->val_len : 0u;
        w->last = r;
        if (name && w->result_count < SVG_FX_MAX_RESULTS) w->result[w->result_count++] = r;
    }
}

/* CSS の関数の並び。p は名前の先頭 */
static SVG_NOINLINE void fx_functions(svg_filter_work_t *w, const char *p, const char *end, float font_size) {
    svg_filter_result_t *r = &w->last;
    while (p < end) {
        while (p < end && cc_is_ws(*p)) p++;
        const char *name = p;
        while (p < end && *p != '(' && !cc_is_ws(*p)) p++;
        const size_t name_len = (size_t)(p - name);
        if (p >= end || *p != '(') return;
        const char *a = ++p;
        int depth = 1;
        while (p < end && depth > 0) {
            if (*p == '(') depth++;
            else if (*p == ')') depth--;
            p++;
        }
        const char *e = p - 1;
        float v[3] = { 0.0f, 0.0f, 0.0f };
        uint32_t nv = 0u, rgba = 0x000000FFu;
        while (a < e) { /* 長さ 3 つまでと、色 1 つ */
            while (a < e && cc_is_ws(*a)) a++;
            const char *t = a;
            depth = 0;
            while (a < e && (depth > 0 || !cc_is_ws(*a))) {
                if (*a == '(') depth++;
                else if (*a == ')') depth--;
                a++;
            }
            if (a == t) break;
            const char *q = t;
            uint32_t c;
            bool none = false;
            if ((isdigit((unsigned char)*t) || *t == '.' || *t == '-' || *t == '+') && nv < 3u) {
                if (parse_length_em(&q, a, 1.0f, font_size, &v[nv])) nv++;
            } else if (parse_solid_color(t, (size_t)(a - t), &c, &none)) {
                rgba = c;
            }
        }
        if (STREQ_CI_LIT(name, name_len, "blur")) {
            const uint8_t s = fx_param(w, (v[0] < 0.0f) ? 0.0f : v[0], false);
            fx_blur(w, r, s, s, false);
        } else if (STREQ_CI_LIT(name, name_len, "drop-shadow")) {
            const uint8_t s = fx_param(w, (v[2] < 0.0f) ? 0.0f : v[2], false);
            const uint8_t dx = fx_param(w, v[0], false), dy = fx_param(w, v[1], false);
            fx_shadow(w, r, dx, dy, s, s, rgba, false);
        } else if (STREQ_CI_LIT(name, name_len, "opacity") && nv > 0u) {
            fx_alpha(w, r, (v[0] < 0.0f) ? 0.0f : (v[0] > 1.0f) ? 1.0f : v[0], 0.0f);
        }
    }
}

/* 部品の中の <animate> を、フィルター専用のノードへ登録する */
static SVG_NOINLINE void fx_register_anims(svg_interpreter_ctx_t *ctx, const svg_state_t *st, const svg_grad_table_t *grads,
                                           const svg_def_table_t *defs, uint16_t nid, const char *end) {
    svg_filter_work_t *w = &ctx->fx;
    const fmat2d_t ident = fmat_identity();
    const int16_t node = register_anim_node(ctx->anim_timeline, nid, &ident, &ident, st, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, true, false);
    if (node < 0) return;
    ctx->anim_timeline->nodes[node].is_filter = true;
    for (uint32_t i = 0u; i < w->anim_count; ++i) {
        const char *p = w->anim[i].body, *tag;
        xml_attr_t attrs[MAX_TAG_ATTRS];
        size_t tag_len, n;
        bool sc;
        int depth = 0;
        w->anim_node = node;
        w->anim_key = w->anim[i].key;
        while (fx_next_tag(&p, end, &depth, &tag, &tag_len, attrs, &n, &sc)) {
            if (is_anim_tag(tag, tag_len)) {
                parse_anim_element(ctx, st, grads, defs, tag, tag_len, attrs, n, p, end, sc, 1.0f, 1.0f, 1.0f);
            }
        }
        w->anim_key = NULL;
    }
}

/* グループかフィルターを開く要素のために、今の線の端の形を覚える */
static bool push_effect(svg_interpreter_ctx_t *ctx) {
    if (ctx->effect_count >= IR_MAX_PATH_DEPTH) return false;
    const uint8_t i = ctx->effect_count++;
    ctx->effects[i].cap = ctx->last_stroke_cap;
    ctx->effects[i].join = ctx->last_stroke_join;
    ctx->effects[i].miter = ctx->last_miter_limit;
    return true;
}

/* 要素に付いたフィルターを読み、IR_OP_FILTER を書く。書いたら cur に印を付ける */
static SVG_NOINLINE bool open_filter(svg_interpreter_ctx_t *ctx, svg_state_t *cur, const svg_grad_table_t *grads, const svg_def_table_t *defs,
                                     const char *el, size_t el_len, const xml_attr_t *el_attrs, size_t el_attr_count,
                                     float vb_w, float vb_h) {
    const char *value;
    size_t value_len;
    if (cur->clip_geom_only || cur->filter_depth >= IR_MAX_FILTER_DEPTH || ctx->filter_count >= SVG_MAX_FILTERS ||
        STREQ_CI_LIT(el, el_len, "tspan") ||
        !find_prop(defs, el, el_len, el_attrs, el_attr_count, "filter", &value, &value_len)) return true;
    svg_filter_work_t *w = &ctx->fx;
    memset(w, 0, sizeof(*w));
    fx_source(&w->last, false);
    ir_filter_head_t head;
    memset(&head, 0, sizeof(head));
    const char *id, *end = NULL;
    size_t id_len;
    if (extract_url_ref_id(value, value_len, &id, &id_len)) {
        const svg_def_elem_t *def = find_def_elem(defs, id, id_len);
        if (!def || def->elem_len < 8u) return true;
        const char *p = def->elem_start + 1, *tag = p;
        end = def->elem_start + def->elem_len;
        while (p < end && !cc_is_tag_end(*p)) p++;
        const size_t tag_len = (size_t)(p - tag);
        if (!STREQ_CI_LIT(tag, tag_len, "filter")) return true;
        xml_attr_t attrs[MAX_TAG_ATTRS];
        bool sc;
        const size_t n = parse_tag_attrs(&p, end, attrs, &sc);
        if (sc) return true;
        const char *v;
        size_t vl;
        const bool linear = !(find_prop(defs, tag, tag_len, attrs, n, "color-interpolation-filters", &v, &vl) && STREQ_CI_LIT(v, vl, "sRGB"));
        const xml_attr_t *u = find_attr(attrs, n, "filterUnits");
        const bool user = u && STREQ_CI_LIT(u->val, u->val_len, "userSpaceOnUse");
        static const char *const names[4] = { "x", "y", "width", "height" };
        for (uint32_t i = 0u; i < 4u; ++i) {
            const float ref = user ? ((i & 1u) ? vb_h : vb_w) : 1.0f;
            head.region[i] = clamp_f_to_q16(attr_length(attrs, n, names[i], ref, ((i < 2u) ? -0.1f : 1.2f) * ref));
        }
        head.flags = (uint8_t)(IR_FILTER_REGION | (user ? IR_FILTER_REGION_USER : 0u));
        fx_primitives(ctx, defs, p, end, linear);
    } else {
        fx_functions(w, value, value + value_len, cur->font_size);
    }
    const svg_filter_result_t *r = &w->last;
    if (r->count == 0u || (fx_is_source(r) && !(r->layer[0].flags & IR_FILTER_SOLID))) return true; /* 変わらない */

    if (w->anim_count > 0u && ctx->next_node_id < IR_MAX_NODES) {
        const uint16_t nid = ctx->next_node_id++;
        const ir_matrix2d_t one = fmat_to_ir(fmat_identity());
        if (!emit_u8(ctx, IR_OP_BEGIN_NODE) || !emit_u16(ctx, nid) || !emit_bytes(ctx, &one, sizeof(one))) return false;
        cur->emitted_filter_node = true;
        fx_register_anims(ctx, cur, grads, defs, nid, end);
    }
    if (!cur->emitted_group && !push_effect(ctx)) return false;
    head.layer_count = r->count;
    head.param_count = w->param_count;
    head.matrix = fmat_to_ir(cur->xform);
    if (!emit_u8(ctx, IR_OP_FILTER) || !emit_bytes(ctx, &head, sizeof(head))) return false;
    const size_t len_off = ctx->out_len - sizeof(head) + offsetof(ir_filter_head_t, byte_len);
    for (uint32_t i = 0u; i < w->param_count; ++i) if (!emit_q16(ctx, clamp_f_to_q16(w->param[i]))) return false;
    if (!emit_bytes(ctx, r->layer, r->count * sizeof(r->layer[0]))) return false;
    ctx->effects[ctx->effect_count - 1u].filter_body = (uint32_t)ctx->out_len;
    ctx->effects[ctx->effect_count - 1u].filter_len_back = (uint8_t)(ctx->out_len - len_off);
    cur->emitted_filter = true;
    cur->filter_depth++;
    ctx->filter_count++;
    ctx->last_stroke_cap = IR_LINECAP_BUTT;
    ctx->last_stroke_join = IR_LINEJOIN_MITER;
    ctx->last_miter_limit = FLOAT_TO_Q16_16(4.0f);
    return true;
}

/* 開きタグで出した命令を、逆の順に閉じる */
static SVG_NOINLINE bool close_element(svg_interpreter_ctx_t *ctx, const svg_state_t *st) {
    const bool effect = st->emitted_group || st->emitted_filter;
    const size_t top = effect ? (size_t)--ctx->effect_count : 0u;
    if (st->emitted_filter) {
        const uint32_t body = ctx->effects[top].filter_body;
        const uint16_t len = (uint16_t)(ctx->out_len - body);
        if (!emit_u8(ctx, IR_OP_END_FILTER)) return false;
        memcpy(ctx->out_buf + body - ctx->effects[top].filter_len_back, &len, 2u);
        ctx->last_stroke_cap = ctx->effects[top].cap;
        ctx->last_stroke_join = ctx->effects[top].join;
        ctx->last_miter_limit = ctx->effects[top].miter;
    }
    if (st->emitted_filter_node && !emit_u8(ctx, IR_OP_END_NODE)) return false;
    if (st->emitted_push_mask && !emit_u8(ctx, IR_OP_POP_MASK)) return false;
    if (st->emitted_push_clip && !emit_u8(ctx, IR_OP_POP_CLIP)) return false;
    if (st->emitted_group) {
        const uint32_t body = ctx->effects[top].group_body;
        const uint16_t len = (uint16_t)(ctx->out_len - body);
        if (!emit_u8(ctx, IR_OP_POP_GROUP)) return false;
        memcpy(ctx->out_buf + body - 2u, &len, 2u);
        /* 中身は飛ばされることがあるので、中で変えた線の端の形は、次の線で書き直す */
        if (ctx->last_stroke_cap != ctx->effects[top].cap || ctx->last_stroke_join != ctx->effects[top].join ||
            ctx->last_miter_limit != ctx->effects[top].miter) ctx->last_stroke_cap = 0xFFu;
    }
    if (st->emitted_begin_node && !emit_u8(ctx, IR_OP_END_NODE)) return false;
    return true;
}

static void clear_emitted(svg_state_t *st) {
    st->emitted_begin_node = false;
    st->emitted_push_clip = false;
    st->emitted_push_mask = false;
    st->emitted_group = false;
    st->emitted_filter = false;
    st->emitted_filter_node = false;
}

/*
 * 中身を 1 枚の絵として重ねる不透明度か。図形 1 つを塗りか線の片方で描くだけなら、色に掛ければ同じになる。
 * 文字は、字どうしがほとんど重ならないので、塗りだけなら色に掛ける。
 */
static bool needs_group(const svg_state_t *cur, const svg_def_table_t *defs, const char *tag, size_t tag_len,
                        const xml_attr_t *attrs, size_t attr_count, bool moves) {
    if (!(cur->opacity < 0.999f) && !moves) return false;
    if (STREQ_CI_LIT(tag, tag_len, "tspan")) return false;
    const bool drawn = STREQ_CI_LIT(tag, tag_len, "text") || STREQ_CI_LIT(tag, tag_len, "rect") || STREQ_CI_LIT(tag, tag_len, "circle") ||
                       STREQ_CI_LIT(tag, tag_len, "ellipse") || STREQ_CI_LIT(tag, tag_len, "line") ||
                       STREQ_CI_LIT(tag, tag_len, "polyline") || STREQ_CI_LIT(tag, tag_len, "polygon") || STREQ_CI_LIT(tag, tag_len, "path");
    if (!drawn || (cur->has_fill && cur->has_stroke && !STREQ_CI_LIT(tag, tag_len, "line"))) return true;
    static const char *const marks[4] = { "marker-end", "marker-start", "marker-mid", "marker" };
    const char *v;
    size_t vl;
    for (uint32_t i = 0u; i < 4u; ++i) {
        if (find_prop(defs, tag, tag_len, attrs, attr_count, marks[i], &v, &vl)) return true;
    }
    return false;
}

/* moving: 動く不透明度の始めの値。動かないなら負 */
static SVG_NOINLINE bool open_group(svg_interpreter_ctx_t *ctx, svg_state_t *cur, const svg_def_table_t *defs, const char *tag, size_t tag_len,
                                    const xml_attr_t *attrs, size_t attr_count, float moving) {
    const bool moves = moving >= 0.0f;
    const float opacity = moves ? moving : cur->opacity;
    if (cur->clip_geom_only || !needs_group(cur, defs, tag, tag_len, attrs, attr_count, moves)) return true;
    if (!push_effect(ctx)) return false;
    if (!emit_u8(ctx, IR_OP_PUSH_GROUP) || !emit_u8(ctx, (uint8_t)(opacity * 255.0f + 0.5f)) ||
        !emit_u8(ctx, moves ? IR_GROUP_NODE_OPACITY : 0u) || !emit_u16(ctx, 0u)) return false;
    ctx->effects[ctx->effect_count - 1u].group_body = (uint32_t)ctx->out_len;
    ctx->last_stroke_cap = 0xFFu; /* 中身は何度か描かれることがあるので、線の端の形も中で指定し直す */
    cur->emitted_group = true;
    cur->opacity = 1.0f;
    return true;
}

static bool compile_xml_fragment(
    svg_interpreter_ctx_t *ctx,
    const svg_grad_table_t *grads,
    const svg_def_table_t *defs,
    const char *root_xml,
    size_t root_xml_len,
    const char *xml,
    size_t xml_len,
    svg_state_t *stack,
    size_t base_sp,
    float *io_vb_w,
    float *io_vb_h,
    float *io_vb_diag,
    uint8_t use_depth,
    const char **active_use_ids,
    uint8_t active_use_count
);

static SVG_NOINLINE bool emit_marker_at_vertex(
    svg_interpreter_ctx_t *ctx,
    const svg_grad_table_t *grads,
    const svg_def_table_t *defs,
    const char *root_xml,
    size_t root_xml_len,
    const svg_state_t *parent_st,
    svg_state_t *stack,
    size_t base_sp,
    const svg_def_elem_t *mk_def,
    float px, float py, float path_ang_rad, bool is_start,
    float vb_w, float vb_h, float vb_diag,
    uint8_t use_depth, const char **active_use_ids, uint8_t active_use_count
) {
    if (!mk_def || !mk_def->elem_start || mk_def->elem_len < 8u) return true;
    if (use_depth >= SVG_MAX_USE_DEPTH || base_sp + 1 >= IR_MAX_PATH_DEPTH) return true;

    const char *p = mk_def->elem_start + 1;
    const char *end = mk_def->elem_start + mk_def->elem_len;
    while (p < end && !cc_is_tag_end(*p)) p++;
    xml_attr_t mk_attrs[MAX_TAG_ATTRS];
    bool sc = false;
    size_t ac = parse_tag_attrs(&p, end, mk_attrs, &sc);

    float mw = attr_length(mk_attrs, ac, "markerWidth", vb_w, 3.0f);
    float mh = attr_length(mk_attrs, ac, "markerHeight", vb_h, 3.0f);
    if (mw <= 0.0f || mh <= 0.0f) return true;

    float ref_x = attr_length(mk_attrs, ac, "refX", mw, 0.0f);
    float ref_y = attr_length(mk_attrs, ac, "refY", mh, 0.0f);

    float unit_scale = parent_st->stroke_width;
    const xml_attr_t *a_mu = find_attr(mk_attrs, ac, "markerUnits");
    if (a_mu && STREQ_CI_LIT(a_mu->val, a_mu->val_len, "userSpaceOnUse")) {
        unit_scale = 1.0f;
    }
    if (unit_scale <= 0.0f) return true;

    float vx = 0.0f, vy = 0.0f, vw = mw, vh = mh;
    const xml_attr_t *a_vb = find_attr(mk_attrs, ac, "viewBox");
    if (a_vb) {
        const char *vp = a_vb->val, *ve = a_vb->val + a_vb->val_len;
        float tvx, tvy, tvw, tvh;
        if (parse_float_token(&vp, ve, &tvx) && parse_float_token(&vp, ve, &tvy) &&
            parse_float_token(&vp, ve, &tvw) && parse_float_token(&vp, ve, &tvh) &&
            tvw > 0.0f && tvh > 0.0f) {
            vx = tvx; vy = tvy; vw = tvw; vh = tvh;
        }
    }

    float sx = mw / vw, sy = mh / vh;
    const xml_attr_t *a_par = find_attr(mk_attrs, ac, "preserveAspectRatio");
    float s_x = sx, s_y = sy;
    if (!a_par || !STREQ_CI_LIT(a_par->val, a_par->val_len, "none")) {
        float s = (sx < sy) ? sx : sy;
        s_x = s; s_y = s;
    }

    float ang = 0.0f;
    const xml_attr_t *a_or = find_attr(mk_attrs, ac, "orient");
    if (a_or) {
        if (STREQ_CI_LIT(a_or->val, a_or->val_len, "auto")) {
            ang = path_ang_rad;
        } else if (STREQ_CI_LIT(a_or->val, a_or->val_len, "auto-start-reverse")) {
            ang = is_start ? (path_ang_rad + (float)M_PI) : path_ang_rad;
        } else {
            const char *op = a_or->val;
            float deg = 0.0f;
            if (parse_float_token(&op, a_or->val + a_or->val_len, &deg)) {
                ang = deg * (float)(M_PI / 180.0);
            }
        }
    }

    float ca = cosf(ang), sa = sinf(ang);
    float gs_x = unit_scale * s_x;
    float gs_y = unit_scale * s_y;
    fmat2d_t mk_m;
    mk_m.a = ca * gs_x;
    mk_m.b = sa * gs_x;
    mk_m.c = -sa * gs_y;
    mk_m.d = ca * gs_y;
    mk_m.tx = px - (mk_m.a * ref_x + mk_m.c * ref_y);
    mk_m.ty = py - (mk_m.b * ref_x + mk_m.d * ref_y);
    (void)vx; (void)vy;

    svg_state_t mst;
    memset(&mst, 0, sizeof(mst));
    mst.xform = fmat_mul(parent_st->xform, mk_m);
    mst.fill_rgba = 0x000000FFu;
    mst.has_fill = true;
    mst.fill_grad_idx = -1;
    mst.stroke_width = 1.0f;
    mst.opacity = parent_st->opacity;
    mst.fill_opacity = 1.0f;
    mst.stroke_opacity = 1.0f;
    mst.stroke_miterlimit = 4.0f;
    mst.anim_node_idx = -1;
    stack[base_sp + 1] = mst;

    float sub_w = vw, sub_h = vh, sub_diag = sqrtf((vw * vw + vh * vh) * 0.5f);
    if (sub_diag <= 0.0f) sub_diag = vb_diag;
    return compile_xml_fragment(ctx, grads, defs, root_xml, root_xml_len,
                                mk_def->elem_start, mk_def->elem_len,
                                stack, base_sp + 1,
                                &sub_w, &sub_h, &sub_diag,
                                (uint8_t)(use_depth + 1u),
                                active_use_ids, active_use_count);
}

static bool emit_shape_markers_geom(
    svg_interpreter_ctx_t *ctx,
    const svg_grad_table_t *grads,
    const svg_def_table_t *defs,
    const char *root_xml,
    size_t root_xml_len,
    const svg_state_t *st,
    svg_state_t *stack,
    size_t base_sp,
    const xml_attr_t *attrs,
    size_t attr_count,
    const svg_marker_geom_t *mg,
    float vb_w, float vb_h, float vb_diag,
    uint8_t use_depth, const char **active_use_ids, uint8_t active_use_count
) {
    if (!mg || mg->vtx_count < 2u || st->clip_geom_only) return true;
    const char *id_s = NULL, *id_m = NULL, *id_e = NULL;
    size_t len_s = 0u, len_m = 0u, len_e = 0u;
    bool has_s = find_prop_url(defs, NULL, 0u, attrs, attr_count, "marker-start", &id_s, &len_s);
    bool has_m = find_prop_url(defs, NULL, 0u, attrs, attr_count, "marker-mid", &id_m, &len_m);
    bool has_e = find_prop_url(defs, NULL, 0u, attrs, attr_count, "marker-end", &id_e, &len_e);
    if (!has_s && !has_m && !has_e) return true;

    if (has_s) {
        const svg_def_elem_t *def = find_def_elem(defs, id_s, len_s);
        if (def && !emit_marker_at_vertex(ctx, grads, defs, root_xml, root_xml_len,
                                         st, stack, base_sp, def,
                                         mg->start.x, mg->start.y, mg->start.out_ang, true,
                                         vb_w, vb_h, vb_diag, use_depth, active_use_ids, active_use_count)) {
            return false;
        }
    }
    if (has_m) {
        const svg_def_elem_t *def = find_def_elem(defs, id_m, len_m);
        if (def) {
            for (uint16_t i = 0u; i < mg->mid_count; ++i) {
                float ang = marker_bisect_angle(mg->mids[i].in_ang, mg->mids[i].out_ang);
                if (!emit_marker_at_vertex(ctx, grads, defs, root_xml, root_xml_len,
                                          st, stack, base_sp, def,
                                          mg->mids[i].x, mg->mids[i].y, ang, false,
                                          vb_w, vb_h, vb_diag, use_depth, active_use_ids, active_use_count)) {
                    return false;
                }
            }
        }
    }
    if (has_e) {
        const svg_def_elem_t *def = find_def_elem(defs, id_e, len_e);
        if (def && !emit_marker_at_vertex(ctx, grads, defs, root_xml, root_xml_len,
                                         st, stack, base_sp, def,
                                         mg->end.x, mg->end.y, mg->end.in_ang, false,
                                         vb_w, vb_h, vb_diag, use_depth, active_use_ids, active_use_count)) {
            return false;
        }
    }
    return true;
}

static SVG_NOINLINE bool emit_markers_for_line(
    svg_interpreter_ctx_t *ctx, const svg_grad_table_t *grads, const svg_def_table_t *defs,
    const char *root_xml, size_t root_xml_len, const svg_state_t *st, svg_state_t *stack, size_t base_sp,
    const xml_attr_t *attrs, size_t attr_count, float x1, float y1, float x2, float y2,
    float vb_w, float vb_h, float vb_diag, uint8_t use_depth, const char **active_use_ids, uint8_t active_use_count
) {
    svg_marker_geom_t mg;
    memset(&mg, 0, sizeof(mg));
    float dx = x2 - x1, dy = y2 - y1;
    bool hd = (dx * dx + dy * dy > 1e-10f);
    float ang = hd ? atan2f(dy, dx) : 0.0f;
    marker_geom_add_seg(&mg, x1, y1, x2, y2, ang, ang, hd);
    return emit_shape_markers_geom(ctx, grads, defs, root_xml, root_xml_len, st, stack, base_sp,
                                   attrs, attr_count, &mg, vb_w, vb_h, vb_diag,
                                   use_depth, active_use_ids, active_use_count);
}

static SVG_NOINLINE bool emit_markers_for_points(
    svg_interpreter_ctx_t *ctx, const svg_grad_table_t *grads, const svg_def_table_t *defs,
    const char *root_xml, size_t root_xml_len, const svg_state_t *st, svg_state_t *stack, size_t base_sp,
    const xml_attr_t *attrs, size_t attr_count, const char *pts, size_t pts_len, bool is_poly,
    float vb_w, float vb_h, float vb_diag, uint8_t use_depth, const char **active_use_ids, uint8_t active_use_count
) {
    svg_marker_geom_t mg;
    collect_points_marker_geom(pts, pts_len, is_poly, &mg);
    return emit_shape_markers_geom(ctx, grads, defs, root_xml, root_xml_len, st, stack, base_sp,
                                   attrs, attr_count, &mg, vb_w, vb_h, vb_diag,
                                   use_depth, active_use_ids, active_use_count);
}

static SVG_NOINLINE bool emit_markers_for_path(
    svg_interpreter_ctx_t *ctx, const svg_grad_table_t *grads, const svg_def_table_t *defs,
    const char *root_xml, size_t root_xml_len, const svg_state_t *st, svg_state_t *stack, size_t base_sp,
    const xml_attr_t *attrs, size_t attr_count, const char *d, size_t d_len,
    float vb_w, float vb_h, float vb_diag, uint8_t use_depth, const char **active_use_ids, uint8_t active_use_count
) {
    svg_marker_geom_t mg;
    collect_path_marker_geom(d, d_len, &mg);
    return emit_shape_markers_geom(ctx, grads, defs, root_xml, root_xml_len, st, stack, base_sp,
                                   attrs, attr_count, &mg, vb_w, vb_h, vb_diag,
                                   use_depth, active_use_ids, active_use_count);
}


/* 属性 → <style> の規則 (詳細度の低い順、同じなら後のもの) → style 属性 の順に重ねる */
static SVG_NOINLINE void apply_element_style(
    svg_state_t *st, const svg_state_t *parent, const svg_grad_table_t *grads, const svg_def_table_t *defs,
    const char *tag, size_t tag_len, const xml_attr_t *attrs, size_t attr_count
) {
    /* em の基準になる font-size は先に決める */
    const char *fv = NULL;
    size_t fv_len = 0u;
    bool has_fs = find_prop(defs, tag, tag_len, attrs, attr_count, "font-size", &fv, &fv_len);
    if (has_fs) apply_style_kv(st, parent, grads, "font-size", 9u, fv, fv_len);

    const xml_attr_t *style = NULL;
    for (size_t i = 0; i < attr_count; ++i) {
        if (streq_ci(attrs[i].name, attrs[i].name_len, "style")) style = &attrs[i];
        else apply_style_kv(st, parent, grads, attrs[i].name, attrs[i].name_len, attrs[i].val, attrs[i].val_len);
    }
    int done = 0;
    for (;;) {
        css_iter_t it = css_iter(defs, tag, tag_len, attrs, attr_count);
        const char *body = NULL;
        size_t blen = 0u;
        int spec = 0, next = 0;
        while (css_next_rule(&it, &body, &blen, &spec)) {
            if (spec > done && (next == 0 || spec < next)) next = spec;
        }
        if (next == 0) break;
        it = css_iter(defs, tag, tag_len, attrs, attr_count);
        while (css_next_rule(&it, &body, &blen, &spec)) {
            if (spec == next) parse_inline_style(st, parent, grads, body, blen);
        }
        done = next;
    }
    if (style) parse_inline_style(st, parent, grads, style->val, style->val_len);
    if (has_fs) apply_style_kv(st, parent, grads, "font-size", 9u, fv, fv_len);
}

/* transform-origin: "x y" / center / left top / 50% 50%。viewBox を基準にする (transform-box の既定値) */
static SVG_NOINLINE void parse_transform_origin(const char *s, size_t len, float vb_x, float vb_y, float vb_w, float vb_h,
                                   float em, float *ox, float *oy) {
    const char *p = s, *end = s + len;
    float v[2] = { vb_x + vb_w * 0.5f, vb_y + vb_h * 0.5f };
    int axis = 0;
    while (p < end && axis < 2) {
        while (p < end && cc_is_ws_comma(*p)) p++;
        const char *w = p;
        while (w < end && !cc_is_ws_comma(*w)) w++;
        size_t wl = (size_t)(w - p);
        if (wl == 0u) break;
        if (STREQ_CI_LIT(p, wl, "left"))        v[0] = vb_x;
        else if (STREQ_CI_LIT(p, wl, "right"))  v[0] = vb_x + vb_w;
        else if (STREQ_CI_LIT(p, wl, "top"))    v[1] = vb_y;
        else if (STREQ_CI_LIT(p, wl, "bottom")) v[1] = vb_y + vb_h;
        else if (!STREQ_CI_LIT(p, wl, "center")) {
            const char *q = p;
            float n = 0.0f;
            if (!parse_length_em(&q, w, axis == 0 ? vb_w : vb_h, em, &n)) break;
            if (w[-1] == '%') n += (axis == 0) ? vb_x : vb_y;
            v[axis] = n;
        }
        axis++;
        p = w;
    }
    *ox = v[0];
    *oy = v[1];
}

static SVG_NOINLINE bool read_viewbox(const xml_attr_t *attrs, size_t n, float *vx, float *vy, float *vw, float *vh) {
    const xml_attr_t *vb = find_attr(attrs, n, "viewBox");
    if (!vb) return false;
    const char *p = vb->val, *e = vb->val + vb->val_len;
    return parse_float_token(&p, e, vx) && parse_float_token(&p, e, vy) &&
           parse_float_token(&p, e, vw) && parse_float_token(&p, e, vh) && *vw > 0.0f && *vh > 0.0f;
}

/* viewBox を持つ <symbol>・入れ子の <svg> の座標変換を *m に掛ける。viewBox がなければ何もせず false。
 * 大きさは forced_w/h (<use> の width/height)、要素の width/height、viewBox の大きさの順に決める */
static SVG_NOINLINE bool enter_viewport(const xml_attr_t *attrs, size_t n, float ref_w, float ref_h,
                                        float forced_w, float forced_h, fmat2d_t *m, float *out_vw, float *out_vh) {
    float vx = 0.0f, vy = 0.0f, vw = 0.0f, vh = 0.0f;
    if (!read_viewbox(attrs, n, &vx, &vy, &vw, &vh)) return false;
    *out_vw = vw;
    *out_vh = vh;
    float dw = (forced_w > 0.0f) ? forced_w : attr_length(attrs, n, "width", ref_w, vw);
    float dh = (forced_h > 0.0f) ? forced_h : attr_length(attrs, n, "height", ref_h, vh);
    if (dw <= 0.0f || dh <= 0.0f) return true;
    float sx = dw / vw, sy = dh / vh;
    float ax = 0.5f, ay = 0.5f; /* 余りの振り分け (xMidYMid) */
    const xml_attr_t *par = find_attr(attrs, n, "preserveAspectRatio");
    if (!par || !STREQ_CI_LIT(par->val, par->val_len, "none")) {
        bool slice = false;
        if (par && par->val_len >= 8u) {
            if (streq_ci(par->val, 4u, "xMin")) ax = 0.0f;
            if (streq_ci(par->val, 4u, "xMax")) ax = 1.0f;
            if (streq_ci(par->val + 4, 4u, "YMin")) ay = 0.0f;
            if (streq_ci(par->val + 4, 4u, "YMax")) ay = 1.0f;
            slice = par->val_len >= 5u && streq_ci(par->val + par->val_len - 5u, 5u, "slice");
        }
        float u = ((sx < sy) != slice) ? sx : sy;
        sx = sy = u;
    }
    fmat2d_t v = { sx, 0.0f, 0.0f, sy, (dw - vw * sx) * ax - vx * sx, (dh - vh * sy) * ay - vy * sy };
    *m = fmat_mul(*m, v);
    return true;
}

/* m ← m · T(x, y) */
static SVG_NOINLINE void fmat_shift(fmat2d_t *m, float x, float y) {
    float tx, ty;
    fmat_apply(m, x, y, &tx, &ty);
    m->tx = tx;
    m->ty = ty;
}

static SVG_NOINLINE bool open_svg(svg_interpreter_ctx_t *ctx, const xml_attr_t *attrs, size_t n, bool nested,
                                  fmat2d_t *m, float *io_vb_w, float *io_vb_h, float *io_vb_diag) {
    float vx = 0.0f, vy = 0.0f, vw = 0.0f, vh = 0.0f;
    if (nested) {
        /* 入れ子の <svg>: x/y/width/height の場所に viewBox を合わせる (はみ出しは切らない) */
        fmat_shift(m, attr_length(attrs, n, "x", *io_vb_w, 0.0f), attr_length(attrs, n, "y", *io_vb_h, 0.0f));
        (void)enter_viewport(attrs, n, *io_vb_w, *io_vb_h, 0.0f, 0.0f, m, &vw, &vh);
        return true;
    }
    if (!read_viewbox(attrs, n, &vx, &vy, &vw, &vh)) {
        vx = vy = 0.0f;
        vw = attr_length(attrs, n, "width", 0.0f, 0.0f);
        vh = attr_length(attrs, n, "height", 0.0f, 0.0f);
        if (vw <= 0.0f || vh <= 0.0f) return true;
    }
    ctx->vb_x = vx;
    ctx->vb_y = vy;
    *io_vb_w = vw;
    *io_vb_h = vh;
    *io_vb_diag = sqrtf((vw * vw + vh * vh) * 0.5f);
    return emit_u8(ctx, IR_OP_SET_VIEWBOX) && emit_q16(ctx, clamp_f_to_q16(vx)) && emit_q16(ctx, clamp_f_to_q16(vy)) &&
           emit_q16(ctx, clamp_f_to_q16(vw)) && emit_q16(ctx, clamp_f_to_q16(vh));
}

static SVG_NOINLINE bool emit_rect_geom(svg_interpreter_ctx_t *ctx, const fmat2d_t *m,
                                        float x, float y, float w, float h, float rx, float ry) {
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
    return emit_u8(ctx, IR_OP_CLOSE_PATH);
}

static SVG_NOINLINE void resolve_transform(
    const svg_interpreter_ctx_t *ctx, const svg_def_table_t *defs, const char *tag, size_t tag_len,
    const xml_attr_t *attrs, size_t attr_count, float vb_w, float vb_h, float em,
    fmat2d_t *out_m, float *out_ox, float *out_oy
) {
    const char *v = NULL;
    size_t len = 0u;
    *out_m = find_prop(defs, tag, tag_len, attrs, attr_count, "transform", &v, &len)
             ? parse_transform(v, len) : fmat_identity();
    if (find_prop(defs, tag, tag_len, attrs, attr_count, "transform-origin", &v, &len)) {
        parse_transform_origin(v, len, ctx->vb_x, ctx->vb_y, vb_w, vb_h, em, out_ox, out_oy);
    }
}

/* text-anchor の単位 (次に x か y を持つ <tspan> か </text> まで) の幅を測る。前後の空白は数えない */
static SVG_NOINLINE float measure_text_chunk(const svg_interpreter_ctx_t *ctx, const svg_state_t *st,
                                             const svg_def_table_t *defs, const char *p, const char *end) {
    struct { float fs, ls; } lv[8];
    size_t depth = 0u;
    float w = 0.0f, pending = 0.0f;
    bool any = false, space = true;
    lv[0].fs = st->font_size;
    lv[0].ls = st->letter_spacing;
    while (p < end) {
        const char *lt = scan_char(p, end, '<');
        uint32_t cp = 0u;
        while (p < lt && decode_next_xml_codepoint(&p, lt, &cp)) {
            bool ws = cp == ' ' || cp == '\t' || cp == '\n' || cp == '\r';
            if (ws && space) continue;
            space = ws;
            float adv = 0.0f;
            if (!ctx->glyph_provider(ws ? ' ' : cp, lv[depth].fs, NULL, NULL, &adv, ctx->glyph_user_arg)) continue;
            adv += lv[depth].ls;
            if (ws) { pending += adv; continue; }
            w += adv + pending;
            pending = 0.0f;
            any = true;
        }
        if (lt >= end) break;
        p = lt + 1;
        if (p < end && *p == '!') {
            p = (end - p >= 3 && p[1] == '-' && p[2] == '-') ? scan_comment_end(p + 3, end) : skip_tag_body(p, end);
            continue;
        }
        if (p < end && *p == '/') {
            if (depth == 0u) break;
            depth--;
            p = skip_tag_body(p, end);
            continue;
        }
        const char *tag = p;
        while (p < end && !cc_is_tag_end(*p)) p++;
        size_t tag_len = (size_t)(p - tag);
        xml_attr_t attrs[MAX_TAG_ATTRS];
        bool self_closing = false;
        size_t n = parse_tag_attrs(&p, end, attrs, &self_closing);
        if (find_attr(attrs, n, "x") || find_attr(attrs, n, "y")) break;
        const char *dx = NULL;
        size_t dx_len = 0u;
        if (STREQ_CI_LIT(tag, tag_len, "tspan") && find_prop(NULL, tag, tag_len, attrs, n, "dx", &dx, &dx_len)) {
            float d = 0.0f;
            if (parse_length_em(&dx, dx + dx_len, 0.0f, lv[depth].fs, &d)) pending += d;
        }
        if (self_closing) continue;
        if (depth + 1u >= sizeof(lv) / sizeof(lv[0])) break;
        lv[depth + 1u] = lv[depth];
        depth++;
        const char *v = NULL;
        size_t vl = 0u;
        if (find_prop(defs, tag, tag_len, attrs, n, "font-size", &v, &vl)) {
            float fs = 0.0f;
            if (parse_length_em(&v, v + vl, lv[depth].fs, lv[depth].fs, &fs) && fs > 0.0f) lv[depth].fs = fs;
        }
        if (find_prop(defs, tag, tag_len, attrs, n, "letter-spacing", &v, &vl)) {
            float ls = 0.0f;
            if (parse_length_em(&v, v + vl, 0.0f, lv[depth].fs, &ls)) lv[depth].ls = ls;
        }
    }
    return any ? w : 0.0f;
}

static SVG_NOINLINE void begin_text(svg_interpreter_ctx_t *ctx, svg_state_t *cur, const svg_def_table_t *defs,
                                    bool is_root, const xml_attr_t *attrs, size_t n, float vb_w, float vb_h,
                                    const char *body, const char *end) {
    const bool new_chunk = is_root || find_attr(attrs, n, "x") || find_attr(attrs, n, "y");
    cur->in_text = true;
    cur->text_x = attr_length_em(attrs, n, "x", vb_w, cur->font_size, is_root ? 0.0f : cur->text_x);
    cur->text_y = attr_length_em(attrs, n, "y", vb_h, cur->font_size, is_root ? 0.0f : cur->text_y);
    if (is_root) {
        cur->text_origin_x = cur->text_x;
    }
    cur->text_x += attr_length_em(attrs, n, "dx", vb_w, cur->font_size, 0.0f);
    cur->text_y += attr_length_em(attrs, n, "dy", vb_h, cur->font_size, 0.0f);
    if (!new_chunk) return;
    cur->text_space = true;
    float w = cur->text_inline_size;
    const bool wants_box = cur->fill_grad_idx >= 0 || cur->stroke_grad_idx >= 0;
    if (w <= 0.0f && ctx->glyph_provider && (wants_box || cur->text_anchor != SVG_ANCHOR_START)) {
        w = measure_text_chunk(ctx, cur, defs, body, end);
        if (cur->text_anchor != SVG_ANCHOR_START) {
            cur->text_x -= (cur->text_anchor == SVG_ANCHOR_MIDDLE) ? w * 0.5f : w;
        }
    }
    ctx->text_box[0] = cur->text_x;
    ctx->text_box[1] = cur->text_y - 0.88f * cur->font_size;
    ctx->text_box[2] = cur->text_x + w;
    ctx->text_box[3] = cur->text_y + 0.12f * cur->font_size;
}

/* m ← T(x, y) · m · T(-x, -y) · T(inner の平行移動) */
static SVG_NOINLINE void fmat_around(fmat2d_t *m, float x, float y, const fmat2d_t *shift) {
    fmat_shift(m, shift->tx - x, shift->ty - y);
    m->tx += x;
    m->ty += y;
}


static bool compile_xml_fragment(
    svg_interpreter_ctx_t *ctx,
    const svg_grad_table_t *grads,
    const svg_def_table_t *defs,
    const char *root_xml,
    size_t root_xml_len,
    const char *xml,
    size_t xml_len,
    svg_state_t *stack,
    size_t base_sp,
    float *io_vb_w,
    float *io_vb_h,
    float *io_vb_diag,
    uint8_t use_depth,
    const char **active_use_ids,
    uint8_t active_use_count
) {
    size_t sp = base_sp;
    const char *p = xml;
    const char *end = xml + xml_len;
    bool is_use_root = (use_depth > 0);

    while (p < end) {
        const char *txt_start = p;
        p = scan_char(p, end, '<');
        if (p > txt_start && stack[sp].in_text && !stack[sp].skip_render) {
            if (!emit_text_run(ctx, grads, &stack[sp], txt_start, (size_t)(p - txt_start))) {
                return false;
            }
        }
        if (p >= end) break;
        p++;
        if (p >= end) break;

        if (*p == '!' || *p == '?') {
            if (p + 2 < end && p[0] == '!' && p[1] == '-' && p[2] == '-') {
                p = scan_comment_end(p + 3, end);
            } else {
                p = scan_char(p, end, '>');
                if (p < end) p++;
            }
            continue;
        }

        if (*p == '/') {
            p = scan_char(p, end, '>');
            if (p < end) p++;
            if (sp > base_sp) {
                float child_tx = stack[sp].text_x;
                float child_ty = stack[sp].text_y;
                bool was_in_text = stack[sp].in_text;
                bool child_space = stack[sp].text_space;
                if (!close_element(ctx, &stack[sp])) return false;
                sp--;
                if (was_in_text && stack[sp].in_text) {
                    stack[sp].text_x = child_tx;
                    stack[sp].text_y = child_ty;
                    stack[sp].text_space = child_space;
                }
            }
            continue;
        }

        const char *tag_start = p;
        while (p < end && !cc_is_tag_end(*p)) p++;
        size_t tag_len = (size_t)(p - tag_start);

        xml_attr_t attrs[MAX_TAG_ATTRS];
        bool self_closing = false;
        size_t attr_count = parse_tag_attrs(&p, end, attrs, &self_closing);

        svg_state_t cur = stack[sp];
        clear_emitted(&cur);
        bool was_use_root = is_use_root;
        is_use_root = false;

        if (is_non_rendering_container(tag_start, tag_len) &&
            !(was_use_root && STREQ_CI_LIT(tag_start, tag_len, "symbol")) &&
            !(was_use_root && STREQ_CI_LIT(tag_start, tag_len, "marker")) &&
            !(cur.clip_geom_only && STREQ_CI_LIT(tag_start, tag_len, "clipPath")) &&
            !(cur.in_mask_def && STREQ_CI_LIT(tag_start, tag_len, "mask"))) {
            cur.skip_render = true;
            if (!self_closing && STREQ_CI_LIT(tag_start, tag_len, "style")) p = scan_style_end(p, end);
            if (!self_closing && sp + 1 < IR_MAX_PATH_DEPTH) {
                stack[++sp] = cur;
            }
            continue;
        }

        if (cur.skip_render || (cur.in_use_body && !is_anim_tag(tag_start, tag_len))) {
            if (!self_closing && sp + 1 < IR_MAX_PATH_DEPTH) {
                stack[++sp] = cur;
            }
            continue;
        }

        /* Issue #29: <animate> / <animateTransform> / <set> はスタイル適用前にタイムラインへ抽出 */
        if (is_anim_tag(tag_start, tag_len)) {
            if (ctx->anim_timeline) {
                parse_anim_element(ctx, &stack[sp], grads, defs, tag_start, tag_len,
                                   attrs, attr_count, p, end, self_closing,
                                   *io_vb_w, *io_vb_h, *io_vb_diag);
            }
            if (!self_closing && sp + 1 < IR_MAX_PATH_DEPTH) {
                cur.skip_render = true;
                stack[++sp] = cur;
            }
            continue;
        }

        bool allow_anim = (use_depth == 0) || cur.clip_geom_only || cur.in_mask_def;
        bool is_clip_or_mask_root =
            (cur.clip_geom_only && STREQ_CI_LIT(tag_start, tag_len, "clipPath")) ||
            (cur.in_mask_def && STREQ_CI_LIT(tag_start, tag_len, "mask"));
        bool has_opacity_anim = false;
        /* Issue #69: <use> で写した中の要素も、直下に動きがあれば写しごとに専用ノードを作って動かす */
        bool has_anim_child = (ctx->anim_timeline != NULL && !self_closing && !is_clip_or_mask_root)
                              ? element_has_direct_anim_child(p, end, &has_opacity_anim)
                              : false;
        float parent_opacity = cur.opacity;

        apply_element_style(&cur, &stack[sp], grads, defs, tag_start, tag_len, attrs, attr_count);

        bool anim_initially_hidden = false;
        if (cur.skip_render || cur.hidden) {
            if (has_anim_child) {
                anim_initially_hidden = true;
                cur.skip_render = false;
                cur.hidden = false;
            } else if (cur.skip_render) {
                if (!self_closing && sp + 1 < IR_MAX_PATH_DEPTH) {
                    stack[++sp] = cur;
                }
                continue;
            }
        }

        float vb_w = *io_vb_w;
        float vb_h = *io_vb_h;
        float vb_diag = *io_vb_diag;

        /* transform-origin: 静的な transform には T(o)·M·T(-o) を、動く要素には親と内側に分けて掛ける */
        fmat2d_t local_xf;
        float org_x = 0.0f, org_y = 0.0f;
        resolve_transform(ctx, defs, tag_start, tag_len, attrs, attr_count, vb_w, vb_h, cur.font_size,
                          &local_xf, &org_x, &org_y);
        float moving_opacity = -1.0f;
        bool opened_anim_node = false;        /* この要素自身がアニメーションの対象か (親は含めない) */
        fmat2d_t use_shift = fmat_identity(); /* <use x y>。transform の内側に掛かる */
        if (STREQ_CI_LIT(tag_start, tag_len, "use")) {
            float ux = attr_length(attrs, attr_count, "x", vb_w, 0.0f);
            float uy = attr_length(attrs, attr_count, "y", vb_h, 0.0f);
            cur.use_w = attr_length(attrs, attr_count, "width", vb_w, 0.0f);
            cur.use_h = attr_length(attrs, attr_count, "height", vb_h, 0.0f);
            if (ux != 0.0f || uy != 0.0f) {
                use_shift.tx = ux;
                use_shift.ty = uy;
            }
        }
        const xml_attr_t *id_attr = (allow_anim && !is_clip_or_mask_root) ? find_attr(attrs, attr_count, "id") : NULL;

        if (STREQ_CI_LIT(tag_start, tag_len, "svg")) {
            if (!open_svg(ctx, attrs, attr_count, use_depth > 0 || sp > 0u, &cur.xform,
                          io_vb_w, io_vb_h, io_vb_diag)) return false;
            if (!self_closing && sp + 1 < IR_MAX_PATH_DEPTH) {
                stack[++sp] = cur;
            }
            continue;
        }

        fmat2d_t anim_parent_xf = cur.xform;
        /* 同じ文書の中を指す <a> は、触った所を返せるようにノードにする */
        const xml_attr_t *link_href = NULL;
        if (allow_anim && !is_clip_or_mask_root && use_depth == 0 && STREQ_CI_LIT(tag_start, tag_len, "a")) {
            link_href = find_attr(attrs, attr_count, "href");
            if (!link_href) link_href = find_attr(attrs, attr_count, "xlink:href");
            if (link_href && (link_href->val_len < 2 || link_href->val[0] != '#')) link_href = NULL;
        }
        if ((id_attr && id_attr->val_len > 0) || has_anim_child || link_href) {
            uint16_t nid = 0u;
            if (id_attr && id_attr->val_len > 0) {
                if (use_depth > 0) {
                    for (size_t ii = 0; ii < ctx->id_count; ++ii) {
                        if (strlen(ctx->id_table[ii].name) == id_attr->val_len &&
                            memcmp(ctx->id_table[ii].name, id_attr->val, id_attr->val_len) == 0) {
                            nid = ctx->id_table[ii].node_id;
                            break;
                        }
                    }
                }
                if (nid == 0u) {
                    nid = register_node_id(ctx, id_attr->val, id_attr->val_len);
                }
            } else if (ctx->next_node_id < IR_MAX_NODES) {
                nid = ctx->next_node_id++;
            }
            if (link_href && ctx->link_count < SVG_MAX_LINKS) ctx->link_node[ctx->link_count++] = nid;
            if (nid > 0) {
                bool href_has_op = false;
                bool is_anim_target = (ctx->anim_timeline != NULL) &&
                    (has_anim_child ||
                     (id_attr && id_attr->val_len > 0 &&
                      svg_has_anim_href_for_id(root_xml, root_xml_len, id_attr->val, id_attr->val_len, &href_has_op)));
                /* Issue #69: animateTransform は transform を置き換えるので、<use> の x/y はノードの内側に残す。
                 * 動かさないノードの行列には従来どおり含める (外から NODE_XFORM で動かす利用者のため) */
                if (is_anim_target) {
                    fmat_shift(&cur.xform, org_x, org_y);
                    anim_parent_xf = cur.xform;
                    use_shift.tx -= org_x;
                    use_shift.ty -= org_y;
                } else {
                    fmat_around(&local_xf, org_x, org_y, &use_shift);
                    use_shift = fmat_identity();
                }
                fmat2d_t node_base;
                fmat_mul_to(&node_base, &cur.xform, &local_xf);
                ir_matrix2d_t ir_m = fmat_to_ir(node_base);
                if (!emit_u8(ctx, IR_OP_BEGIN_NODE) ||
                    !emit_u16(ctx, nid) ||
                    !emit_bytes(ctx, &ir_m, sizeof(ir_m))) {
                    return false;
                }
                cur.node_id = nid;
                cur.xform = use_shift;
                cur.emitted_begin_node = true;
                opened_anim_node = is_anim_target;
                bool is_group_elem = STREQ_CI_LIT(tag_start, tag_len, "g") ||
                                     STREQ_CI_LIT(tag_start, tag_len, "use") ||
                                     STREQ_CI_LIT(tag_start, tag_len, "symbol");
                bool already_registered_in_tl = false;
                if (is_anim_target && use_depth > 0 && id_attr && id_attr->val_len > 0) {
                    for (size_t ti = 0; ti < ctx->anim_timeline->node_count; ++ti) {
                        if (ctx->anim_timeline->nodes[ti].node_id == nid) {
                            already_registered_in_tl = true;
                            break;
                        }
                    }
                }
                if (is_anim_target && !already_registered_in_tl) {
                    float bx = 0.0f, by = 0.0f;
                    if (STREQ_CI_LIT(tag_start, tag_len, "circle") || STREQ_CI_LIT(tag_start, tag_len, "ellipse")) {
                        bx = attr_length(attrs, attr_count, "cx", vb_w, 0.0f);
                        by = attr_length(attrs, attr_count, "cy", vb_h, 0.0f);
                    } else {
                        bx = attr_length(attrs, attr_count, "x", vb_w, 0.0f);
                        by = attr_length(attrs, attr_count, "y", vb_h, 0.0f);
                    }
                    float own_opacity = (parent_opacity > 1e-6f) ? (cur.opacity / parent_opacity) : 1.0f;
                    float s_scale = fmat_avg_scale(&cur.xform);
                    if (s_scale < 1e-4f) s_scale = 1.0f;
                    cur.anim_node_idx = register_anim_node(
                        ctx->anim_timeline, nid, &anim_parent_xf, &local_xf,
                        &cur, parent_opacity, own_opacity, s_scale, bx, by,
                        !anim_initially_hidden, is_group_elem);
                    if (has_opacity_anim || href_has_op) { /* この要素の NODE_STYLE で届く */
                        moving_opacity = parent_opacity * own_opacity;
                        cur.opacity = 1.0f;
                    }
                    if (is_group_elem) {
                        cur.fill_explicit = false;
                        cur.stroke_explicit = false;
                    }
                }
            }
        } else {
            fmat_around(&local_xf, org_x, org_y, &use_shift);
            fmat_mul_to(&cur.xform, &cur.xform, &local_xf);
        }

        if (!is_clip_or_mask_root &&
            !open_group(ctx, &cur, defs, tag_start, tag_len, attrs, attr_count, moving_opacity)) return false;

        /* Issue #19: clip-path="url(#id)" 解決 (属性または style 内) */
        if (!cur.clip_geom_only && use_depth < SVG_MAX_USE_DEPTH && sp + 1 < IR_MAX_PATH_DEPTH) {
            const char *ref_id = NULL;
            size_t ref_len = 0;
            if (find_prop_url(defs, tag_start, tag_len, attrs, attr_count, "clip-path", &ref_id, &ref_len)) {
                const svg_def_elem_t *cp_def = find_def_elem(defs, ref_id, ref_len);
                if (cp_def) {
                    stack[sp + 1] = cur;
                    stack[sp + 1].clip_geom_only = true;
                    stack[sp + 1].clip_rule = IR_FILL_NONZERO;
                    stack[sp + 1].anim_node_idx = -1;
                    clear_emitted(&stack[sp + 1]);
                    stack[sp + 1].skip_render = false;
                    stack[sp + 1].hidden = false;
                    size_t before_clip_len = ctx->out_len;
                    if (!compile_xml_fragment(ctx, grads, defs, root_xml, root_xml_len,
                                              cp_def->elem_start, cp_def->elem_len,
                                              stack, sp + 1,
                                              io_vb_w, io_vb_h, io_vb_diag,
                                              (uint8_t)(use_depth + 1u),
                                              active_use_ids, active_use_count)) {
                        return false;
                    }
                    if (ctx->out_len > before_clip_len) {
                        if (!emit_u8(ctx, IR_OP_PUSH_CLIP) ||
                            !emit_u8(ctx, stack[sp + 1].clip_rule)) {
                            return false;
                        }
                        cur.emitted_push_clip = true;
                    }
                }
            }
        }

        /* 任意図形マスク: mask="url(#id)" 解決 (属性または style 内) */
        if (!cur.clip_geom_only && use_depth < SVG_MAX_USE_DEPTH && sp + 1 < IR_MAX_PATH_DEPTH) {
            const char *mref_id = NULL;
            size_t mref_len = 0;
            if (find_prop_url(defs, tag_start, tag_len, attrs, attr_count, "mask", &mref_id, &mref_len)) {
                const svg_def_elem_t *mk_def = find_def_elem(defs, mref_id, mref_len);
                if (mk_def) {
                    size_t mask_hdr_off = ctx->out_len;
                    if (!emit_u8(ctx, IR_OP_PUSH_MASK) || !emit_u16(ctx, 0u)) return false;
                    size_t mask_body_start = ctx->out_len;

                    stack[sp + 1] = cur;
                    stack[sp + 1].fill_rgba = 0x000000FFu;
                    stack[sp + 1].has_fill = true;
                    stack[sp + 1].fill_grad_idx = -1;
                    stack[sp + 1].stroke_grad_idx = -1;
                    stack[sp + 1].stroke_rgba = 0u;
                    stack[sp + 1].has_stroke = false;
                    stack[sp + 1].opacity = 1.0f;
                    stack[sp + 1].fill_opacity = 1.0f;
                    stack[sp + 1].stroke_opacity = 1.0f;
                    stack[sp + 1].anim_node_idx = -1;
                    clear_emitted(&stack[sp + 1]);
                    stack[sp + 1].clip_geom_only = false;
                    stack[sp + 1].in_mask_def = true;
                    stack[sp + 1].skip_render = false;
                    stack[sp + 1].hidden = false;

                    uint8_t saved_cap = ctx->last_stroke_cap;
                    uint8_t saved_join = ctx->last_stroke_join;
                    q16_16_t saved_ml = ctx->last_miter_limit;
                    ctx->last_stroke_cap = IR_LINECAP_BUTT;
                    ctx->last_stroke_join = IR_LINEJOIN_MITER;
                    ctx->last_miter_limit = FLOAT_TO_Q16_16(4.0f);

                    if (!compile_xml_fragment(ctx, grads, defs, root_xml, root_xml_len,
                                              mk_def->elem_start, mk_def->elem_len,
                                              stack, sp + 1,
                                              io_vb_w, io_vb_h, io_vb_diag,
                                              (uint8_t)(use_depth + 1u),
                                              active_use_ids, active_use_count)) {
                        return false;
                    }
                    ctx->last_stroke_cap = saved_cap;
                    ctx->last_stroke_join = saved_join;
                    ctx->last_miter_limit = saved_ml;

                    size_t mask_body_len = ctx->out_len - mask_body_start;
                    if (mask_body_len > 0u && mask_body_len <= 0xFFFFu) {
                        uint16_t ml16 = (uint16_t)mask_body_len;
                        memcpy(ctx->out_buf + mask_hdr_off + 1u, &ml16, 2u);
                        cur.emitted_push_mask = true;
                    } else {
                        ctx->out_len = mask_hdr_off;
                    }
                }
            }
        }

        if (!is_clip_or_mask_root &&
            !open_filter(ctx, &cur, grads, defs, tag_start, tag_len, attrs, attr_count, vb_w, vb_h)) return false;

        /* 初期非表示でも IR_STYLE_MASK_VISIBILITY で制御するため子の色/透明度は保持する */
        float saved_opacity = cur.opacity;

        /* Issue #18: <use href="#id" x=".." y=".."/> */
        if (STREQ_CI_LIT(tag_start, tag_len, "use")) {
            const xml_attr_t *href = find_attr(attrs, attr_count, "href");
            if (!href) href = find_attr(attrs, attr_count, "xlink:href");
            if (href && href->val_len > 1 && href->val[0] == '#' &&
                use_depth < SVG_MAX_USE_DEPTH && sp + 1 < IR_MAX_PATH_DEPTH) {
                const char *ref_id = href->val + 1;
                size_t ref_len = href->val_len - 1;
                const svg_def_elem_t *target = find_def_elem(defs, ref_id, ref_len);
                if (target) {
                    bool cycle = false;
                    for (uint8_t ci = 0; ci < active_use_count; ++ci) {
                        if (active_use_ids[ci] == target->id) {
                            cycle = true;
                            break;
                        }
                    }
                    if (!cycle && active_use_count < SVG_MAX_USE_DEPTH) {
                        active_use_ids[active_use_count] = target->id;
                        stack[sp + 1] = cur;
                        clear_emitted(&stack[sp + 1]);
                        float sub_vb_w = *io_vb_w;
                        float sub_vb_h = *io_vb_h;
                        float sub_vb_diag = *io_vb_diag;
                        if (!compile_xml_fragment(ctx, grads, defs, root_xml, root_xml_len,
                                                  target->elem_start, target->elem_len,
                                                  stack, sp + 1,
                                                  &sub_vb_w, &sub_vb_h, &sub_vb_diag,
                                                  (uint8_t)(use_depth + 1u),
                                                  active_use_ids, (uint8_t)(active_use_count + 1u))) {
                            return false;
                        }
                    }
                }
            }
            if (!close_element(ctx, &cur)) return false;
            if (!self_closing && sp + 1 < IR_MAX_PATH_DEPTH) {
                clear_emitted(&cur);
                cur.in_use_body = true;
                stack[++sp] = cur;
            }
            continue;
        }

        if (cur.clip_geom_only && cur.clip_rule == IR_FILL_EVENODD) {
            stack[base_sp].clip_rule = IR_FILL_EVENODD;
        }
        if (cur.clip_geom_only && STREQ_CI_LIT(tag_start, tag_len, "clipPath")) {
            if (!self_closing && sp + 1 < IR_MAX_PATH_DEPTH) {
                stack[++sp] = cur;
            }
            continue;
        }
        if (cur.in_mask_def && STREQ_CI_LIT(tag_start, tag_len, "mask")) {
            if (!self_closing && sp + 1 < IR_MAX_PATH_DEPTH) {
                stack[++sp] = cur;
            }
            continue;
        }

        if (STREQ_CI_LIT(tag_start, tag_len, "g") ||
            (was_use_root && STREQ_CI_LIT(tag_start, tag_len, "marker")) ||
            (was_use_root && STREQ_CI_LIT(tag_start, tag_len, "symbol"))) {
            if (was_use_root && STREQ_CI_LIT(tag_start, tag_len, "symbol")) {
                float vw = 0.0f, vh = 0.0f;
                if (enter_viewport(attrs, attr_count, vb_w, vb_h, cur.use_w, cur.use_h, &cur.xform, &vw, &vh)) {
                    *io_vb_w = vw;
                    *io_vb_h = vh;
                    *io_vb_diag = sqrtf((vw * vw + vh * vh) * 0.5f);
                }
                cur.use_w = 0.0f;
                cur.use_h = 0.0f;
            }
            if (self_closing) {
                if (!close_element(ctx, &cur)) return false;
            } else if (sp + 1 < IR_MAX_PATH_DEPTH) {
                stack[++sp] = cur;
            }
            continue;
        }

        if (STREQ_CI_LIT(tag_start, tag_len, "text") || STREQ_CI_LIT(tag_start, tag_len, "tspan")) {
            begin_text(ctx, &cur, defs, STREQ_CI_LIT(tag_start, tag_len, "text"), attrs, attr_count, vb_w, vb_h, p, end);

            if (self_closing) {
                if (!close_element(ctx, &cur)) return false;
            } else if (sp + 1 < IR_MAX_PATH_DEPTH) {
                stack[++sp] = cur;
            }
            continue;
        }

        bool is_shape = false;
        const fmat2d_t *m = &cur.xform;
        float stroke_scale = fmat_avg_scale(m);
        if (stroke_scale < 1e-4f) stroke_scale = 1.0f;
        cur.path_length = attr_length(attrs, attr_count, "pathLength", 0.0f, 0.0f);
        shape_geom_t sg;
        memset(&sg, 0, sizeof(sg));

        if (!cur.hidden && STREQ_CI_LIT(tag_start, tag_len, "rect")) {
            is_shape = true;
            float x = attr_length(attrs, attr_count, "x", vb_w, 0.0f);
            float y = attr_length(attrs, attr_count, "y", vb_h, 0.0f);
            float w = attr_length(attrs, attr_count, "width", vb_w, 0.0f);
            float h = attr_length(attrs, attr_count, "height", vb_h, 0.0f);
            float rx = attr_length(attrs, attr_count, "rx", vb_w, 0.0f);
            float ry = attr_length(attrs, attr_count, "ry", vb_h, 0.0f);
            if (cur.anim_node_idx >= 0 && ctx->anim_timeline &&
                (size_t)cur.anim_node_idx < ctx->anim_timeline->node_count) {
                svg_anim_node_t *and_nd = &ctx->anim_timeline->nodes[cur.anim_node_idx];
                and_nd->base_w = w;
                and_nd->base_h = h;
                if (w <= 0.0f) { w = 1.0f; and_nd->has_xform_anim = true; }
                if (h <= 0.0f) { h = 1.0f; and_nd->has_xform_anim = true; }
                and_nd->geom_ref_w = w;
                and_nd->geom_ref_h = h;
            }
            if (rx > 0.0f && ry <= 0.0f) ry = rx;
            if (ry > 0.0f && rx <= 0.0f) rx = ry;
            if (rx > w * 0.5f) rx = w * 0.5f;
            if (ry > h * 0.5f) ry = h * 0.5f;

            if (w > 0.0f && h > 0.0f) {
                size_t paint_start = ctx->out_len;
                if (!cur.clip_geom_only && !emit_paint_state(ctx, grads, &cur, stroke_scale)) return false;
                size_t geom_start = ctx->out_len;
                if (!emit_rect_geom(ctx, m, x, y, w, h, rx, ry)) return false;
                if (!cur.clip_geom_only && !finalize_shape_path(ctx, grads, &cur, stroke_scale, paint_start, geom_start)) return false;
            }
        } else if (!cur.hidden && (STREQ_CI_LIT(tag_start, tag_len, "circle") || STREQ_CI_LIT(tag_start, tag_len, "ellipse"))) {
            is_shape = true;
            float cx_v = attr_length(attrs, attr_count, "cx", vb_w, 0.0f);
            float cy_v = attr_length(attrs, attr_count, "cy", vb_h, 0.0f);
            float rx, ry;
            if (STREQ_CI_LIT(tag_start, tag_len, "circle")) {
                rx = ry = attr_length(attrs, attr_count, "r", vb_diag, 0.0f);
                if (opened_anim_node && cur.anim_node_idx >= 0 && ctx->anim_timeline &&
                    (size_t)cur.anim_node_idx < ctx->anim_timeline->node_count) {
                    svg_anim_node_t *and_nd = &ctx->anim_timeline->nodes[cur.anim_node_idx];
                    and_nd->base_r = rx;
                    /* 塗りだけの円と、外接矩形に付いて動くグラデーションの円は、従来どおり拡大縮小で動かす */
                    if (cur.has_stroke && cur.fill_grad_idx < 0) {
                        sg.kind = GEOM_CIRCLE;
                    } else {
                        if (rx <= 0.0f) { rx = ry = 1.0f; and_nd->has_xform_anim = true; }
                        and_nd->geom_ref_r = rx;
                    }
                }
            } else {
                rx = attr_length(attrs, attr_count, "rx", vb_w, 0.0f);
                ry = attr_length(attrs, attr_count, "ry", vb_h, 0.0f);
            }
            /* アニメーションの対象なら、半径 0 から育つ場合に備えて形だけは出しておく */
            if ((rx > 0.0f && ry > 0.0f) || (opened_anim_node && rx >= 0.0f && ry >= 0.0f)) {
                if (sg.kind != GEOM_CIRCLE) sg.kind = GEOM_ELLIPSE;
                sg.cx = cx_v; sg.cy = cy_v;
                sg.g[4] = rx; sg.g[5] = ry;
                size_t paint_start = ctx->out_len;
                if (!cur.clip_geom_only && !emit_paint_state(ctx, grads, &cur, stroke_scale)) return false;
                if (!emit_path_modifiers(ctx, &cur, &sg, stroke_scale, p, end, self_closing, id_attr, root_xml, root_xml_len)) return false;
                size_t geom_start = ctx->out_len;
                if (!emit_shape_geom(ctx, m, &sg)) return false;
                if (!cur.clip_geom_only && !finalize_shape_path(ctx, grads, &cur, stroke_scale, paint_start, geom_start)) return false;
            }
        } else if (!cur.hidden && STREQ_CI_LIT(tag_start, tag_len, "line")) {
            is_shape = true;
            float x1 = attr_length(attrs, attr_count, "x1", vb_w, 0.0f);
            float y1 = attr_length(attrs, attr_count, "y1", vb_h, 0.0f);
            float x2 = attr_length(attrs, attr_count, "x2", vb_w, 0.0f);
            float y2 = attr_length(attrs, attr_count, "y2", vb_h, 0.0f);
            cur.has_fill = false;
            size_t paint_start = ctx->out_len;
            if (!cur.clip_geom_only && !emit_paint_state(ctx, grads, &cur, stroke_scale)) return false;
            sg.kind = GEOM_LINE;
            sg.g[0] = x1; sg.g[1] = y1; sg.g[2] = x2; sg.g[3] = y2;
            if (!emit_path_modifiers(ctx, &cur, &sg, stroke_scale, p, end, self_closing, id_attr, root_xml, root_xml_len)) return false;
            size_t geom_start = ctx->out_len;
            if (!emit_shape_geom(ctx, m, &sg)) return false;
            if (!cur.clip_geom_only && !finalize_shape_path(ctx, grads, &cur, stroke_scale, paint_start, geom_start)) return false;
            if (!cur.clip_geom_only && sp + 1 < IR_MAX_PATH_DEPTH &&
                !emit_markers_for_line(ctx, grads, defs, root_xml, root_xml_len, &cur, stack, sp,
                                       attrs, attr_count, x1, y1, x2, y2,
                                       vb_w, vb_h, vb_diag, use_depth, active_use_ids, active_use_count)) return false;
        } else if (!cur.hidden && (STREQ_CI_LIT(tag_start, tag_len, "polygon") || STREQ_CI_LIT(tag_start, tag_len, "polyline"))) {
            is_shape = true;
            bool close_it = STREQ_CI_LIT(tag_start, tag_len, "polygon");
            const xml_attr_t *pts = find_attr(attrs, attr_count, "points");
            if (pts && pts->val_len > 0) {
                size_t paint_start = ctx->out_len;
                if (!cur.clip_geom_only && !emit_paint_state(ctx, grads, &cur, stroke_scale)) return false;
                sg.kind = close_it ? GEOM_POLYGON : GEOM_POLYLINE;
                sg.str = pts->val;
                sg.len = pts->val_len;
                if (!emit_path_modifiers(ctx, &cur, &sg, stroke_scale, p, end, self_closing, id_attr, root_xml, root_xml_len)) return false;
                size_t geom_start = ctx->out_len;
                if (!emit_shape_geom(ctx, m, &sg)) return false;
                if (ctx->out_len == geom_start) {
                    ctx->out_len = paint_start; /* 点がない: 修飾命令だけが残ると次のパスに効いてしまう */
                    ctx->last_stroke_cap = 0xFFu;
                } else {
                    if (!cur.clip_geom_only && !finalize_shape_path(ctx, grads, &cur, stroke_scale, paint_start, geom_start)) return false;
                    if (!cur.clip_geom_only && sp + 1 < IR_MAX_PATH_DEPTH &&
                        !emit_markers_for_points(ctx, grads, defs, root_xml, root_xml_len, &cur, stack, sp,
                                                 attrs, attr_count, pts->val, pts->val_len, close_it,
                                                 vb_w, vb_h, vb_diag, use_depth, active_use_ids, active_use_count)) return false;
                }
            }
        } else if (!cur.hidden && STREQ_CI_LIT(tag_start, tag_len, "path")) {
            is_shape = true;
            const xml_attr_t *d_attr = find_attr(attrs, attr_count, "d");
            if (d_attr && d_attr->val_len > 0) {
                size_t paint_start = ctx->out_len;
                if (!cur.clip_geom_only && !emit_paint_state(ctx, grads, &cur, stroke_scale)) return false;
                sg.kind = GEOM_PATH;
                sg.str = d_attr->val;
                sg.len = d_attr->val_len;
                if (!emit_path_modifiers(ctx, &cur, &sg, stroke_scale, p, end, self_closing, id_attr, root_xml, root_xml_len)) return false;
                size_t geom_start = ctx->out_len;
                bool geom_ok = emit_shape_geom(ctx, m, &sg);
                ctx->arc_fixed_segs = false;
                if (!geom_ok) return false;
                if (!cur.clip_geom_only && !finalize_shape_path(ctx, grads, &cur, stroke_scale, paint_start, geom_start)) return false;
                if (!cur.clip_geom_only && sp + 1 < IR_MAX_PATH_DEPTH &&
                    !emit_markers_for_path(ctx, grads, defs, root_xml, root_xml_len, &cur, stack, sp,
                                           attrs, attr_count, d_attr->val, d_attr->val_len,
                                           vb_w, vb_h, vb_diag, use_depth, active_use_ids, active_use_count)) return false;
            }
        }

        cur.opacity = saved_opacity;
        if (is_shape) {
            if (!close_element(ctx, &cur)) return false;
            if (!self_closing && sp + 1 < IR_MAX_PATH_DEPTH) {
                clear_emitted(&cur);
                stack[++sp] = cur;
            }
        } else if (!self_closing && sp + 1 < IR_MAX_PATH_DEPTH) {
            stack[++sp] = cur;
        } else if (self_closing) {
            if (!close_element(ctx, &cur)) return false;
        }
    }

    while (sp > base_sp) {
        if (!close_element(ctx, &stack[sp])) return false;
        sp--;
    }
    return true;
}

bool svg_interpreter_compile_svg(svg_interpreter_ctx_t *ctx, const char *svg_xml, size_t svg_len) {
    if (!ctx) return false;
    if (!ctx->out_buf || !svg_xml || svg_len == 0) {
        ctx->last_error = SVG_ERR_INVALID_ARG;
        return false;
    }
    ctx->out_len = 0;
    ctx->next_node_id = 1;
    ctx->id_count = 0;
    ctx->link_count = 0;
    ctx->glyph_cache_count = 0;
    ctx->filter_count = 0u;
    ctx->effect_count = 0u;
    ctx->fx.anim_key = NULL;
    ctx->last_error = SVG_OK;
    ctx->arc_fixed_segs = false;
    ctx->vb_x = 0.0f;
    ctx->vb_y = 0.0f;
    if (ctx->anim_timeline) {
        svg_anim_timeline_reset(ctx->anim_timeline);
    }

    /* 1st pass: グラデーション定義 (#3) と <use> 参照先要素 (#18) を事前収集 */
    svg_grad_table_t grads;
    prescan_gradients(svg_xml, svg_len, &grads);
    svg_def_table_t defs;
    prescan_def_elements(svg_xml, svg_len, &defs);

    svg_state_t stack[IR_MAX_PATH_DEPTH];
    memset(&stack[0], 0, sizeof(stack[0]));
    stack[0].xform = fmat_identity();
    stack[0].color_rgba = 0x000000FFu;
    stack[0].fill_rgba = 0x000000FFu;
    stack[0].has_fill = true;
    stack[0].fill_rule = IR_FILL_NONZERO;
    stack[0].fill_grad_idx = -1;
    stack[0].stroke_grad_idx = -1;
    stack[0].stroke_rgba = 0u;
    stack[0].has_stroke = false;
    stack[0].stroke_width = 1.0f;
    stack[0].stroke_linecap = IR_LINECAP_BUTT;
    stack[0].stroke_linejoin = IR_LINEJOIN_MITER;
    stack[0].stroke_miterlimit = 4.0f;
    stack[0].opacity = 1.0f;
    stack[0].anim_node_idx = -1;
    stack[0].fill_opacity = 1.0f;
    stack[0].stroke_opacity = 1.0f;
    stack[0].font_size = SVG_DEFAULT_FONT_SIZE;
    stack[0].text_anchor = SVG_ANCHOR_START;

    float vb_w = 0.0f, vb_h = 0.0f, vb_diag = 0.0f;
    const char *active_use_ids[SVG_MAX_USE_DEPTH];

    if (!compile_xml_fragment(ctx, &grads, &defs, svg_xml, svg_len, svg_xml, svg_len,
                              stack, 0, &vb_w, &vb_h, &vb_diag,
                              0, active_use_ids, 0)) {
        return false;
    }

    if (ctx->anim_timeline) {
        resolve_anim_begins(ctx->anim_timeline);
    }
    if (ctx->out_len == 0) {
        ctx->last_error = SVG_ERR_EMPTY_SCENE;
        return false;
    }
    return true;
}

bool svg_interpreter_compile_sample_scene(svg_interpreter_ctx_t *ctx, uint16_t target_node_id) {
    if (!ctx) return false;
    ctx->out_len = 0;
    ctx->last_error = SVG_OK;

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
    payload.opacity_u8 = 255u;
    payload.visible = 1u;
    payload.reserved = 0u;
    return ir_packet_pack(out_buf, out_cap, IR_PKT_NODE_STYLE, 0u, (const uint8_t *)&payload, sizeof(payload));
}

size_t svg_interpreter_build_frame_commit_packet(
    uint8_t *out_buf,
    size_t out_cap
) {
    return ir_packet_pack(out_buf, out_cap, IR_PKT_FRAME_COMMIT, 0u, NULL, 0u);
}
