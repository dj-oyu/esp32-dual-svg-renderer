#include "renderer_fx.h"
#include <math.h>
#include <string.h>

static inline uint16_t fx_swap(uint16_t v, bool swap) {
    return swap ? (uint16_t)((v >> 8) | (v << 8)) : v;
}

#if defined(SVG_PIE_P4)
/* 積和は QACC (8 bit なら 32 bit x 16、16 bit なら 64 bit x 8) に貯め、rhaz (四捨五入) で取り出す。
 * 読んだ値と積は 2 命令あとから使えるので、次の回の分を先に読んでおく。読みすぎた分は使わない。
 * PIE の命令が使える整数レジスタは a0-a5 と s0-s1 だけ。 */
__asm__(
    ".section .text.svg_p4_fx, \"ax\"\n"
    /* a0 out, a1 out の進み, a2 src, a3 1 つ先の係数までの進み, a4 回数, a5 係数, a6 半径 (1 以上)。src と a3 が 16 の倍数 */
    ".align 4\n"
    "svg_p4_fx_fir_u8:\n"
    "    mv t0, a4\n"
    "    mv t1, a2\n"
    "    mv t2, a5\n"
    "1:  mv a2, t1\n"
    "    mv a5, t2\n"
    "    esp.zero.qacc\n"
    "    esp.vld.128.xp q0, a2, a3\n"
    "    esp.vldbc.8.ip q1, a5, 1\n"
    "    esp.vldbc.8.ip q2, a5, 1\n"
    "    esp.vmulas.u8.qacc.ld.xp q0, a2, a3, q0, q1\n"
    "    esp.vldbc.8.ip q1, a5, 1\n"
    "    esp.lp.setup 0, a6, 2f\n"
    "    esp.vmulas.u8.qacc.ld.xp q0, a2, a3, q0, q2\n"
    "    esp.vldbc.8.ip q2, a5, 1\n"
    "    esp.vmulas.u8.qacc.ld.xp q0, a2, a3, q0, q1\n"
    "2:  esp.vldbc.8.ip q1, a5, 1\n"
    "    li a5, 8\n"
    "    addi t1, t1, 16\n"
    "    addi t0, t0, -1\n"
    "    esp.srcmb.u8.qacc q6, a5, 1, rhaz\n"
    "    nop\n"
    "    esp.vst.128.xp q6, a0, a1\n"
    "    bnez t0, 1b\n"
    "    ret\n"
    ".align 4\n"
    "svg_p4_fx_fir_u16:\n"
    "    mv t0, a4\n"
    "    mv t1, a2\n"
    "    mv t2, a5\n"
    "1:  mv a2, t1\n"
    "    mv a5, t2\n"
    "    esp.zero.qacc\n"
    "    esp.vld.128.xp q0, a2, a3\n"
    "    esp.vldbc.16.ip q1, a5, 2\n"
    "    esp.vldbc.16.ip q2, a5, 2\n"
    "    esp.vmulas.u16.qacc.ld.xp q0, a2, a3, q0, q1\n"
    "    esp.vldbc.16.ip q1, a5, 2\n"
    "    esp.lp.setup 0, a6, 2f\n"
    "    esp.vmulas.u16.qacc.ld.xp q0, a2, a3, q0, q2\n"
    "    esp.vldbc.16.ip q2, a5, 2\n"
    "    esp.vmulas.u16.qacc.ld.xp q0, a2, a3, q0, q1\n"
    "2:  esp.vldbc.16.ip q1, a5, 2\n"
    "    li a5, 15\n"
    "    addi t1, t1, 16\n"
    "    addi t0, t0, -1\n"
    "    esp.srcmb.u16.qacc q6, a5, 1, rhaz\n"
    "    nop\n"
    "    esp.vst.128.xp q6, a0, a1\n"
    "    bnez t0, 1b\n"
    "    ret\n"
    /* 同じ引数。src はどこからでもよい */
    ".align 4\n"
    "svg_p4_fx_fir_u8_any:\n"
    "    mv t0, a4\n"
    "    mv t1, a2\n"
    "    mv t2, a5\n"
    "    li a4, 16\n"
    "    addi a3, a3, -16\n"
    "    slli t3, a6, 1\n"
    "1:  mv a2, t1\n"
    "    mv a5, t2\n"
    "    esp.zero.qacc\n"
    "    esp.ld.128.usar.xp q3, a2, a4\n"
    "    esp.vld.128.xp q4, a2, a3\n"
    "    esp.vldbc.8.ip q1, a5, 1\n"
    "    esp.lp.setup 0, t3, 2f\n"
    "    esp.src.q q5, q3, q4\n"
    "    esp.ld.128.usar.xp q3, a2, a4\n"
    "    esp.vmulas.u8.qacc.ld.xp q4, a2, a3, q5, q1\n"
    "2:  esp.vldbc.8.ip q1, a5, 1\n"
    "    esp.src.q q5, q3, q4\n"
    "    li a5, 8\n"
    "    esp.vmulas.u8.qacc q5, q1\n"
    "    addi t1, t1, 16\n"
    "    addi t0, t0, -1\n"
    "    esp.srcmb.u8.qacc q6, a5, 1, rhaz\n"
    "    nop\n"
    "    esp.vst.128.xp q6, a0, a1\n"
    "    bnez t0, 1b\n"
    "    ret\n"
    ".align 4\n"
    "svg_p4_fx_fir_u16_any:\n"
    "    mv t0, a4\n"
    "    mv t1, a2\n"
    "    mv t2, a5\n"
    "    li a4, 16\n"
    "    addi a3, a3, -16\n"
    "    slli t3, a6, 1\n"
    "1:  mv a2, t1\n"
    "    mv a5, t2\n"
    "    esp.zero.qacc\n"
    "    esp.ld.128.usar.xp q3, a2, a4\n"
    "    esp.vld.128.xp q4, a2, a3\n"
    "    esp.vldbc.16.ip q1, a5, 2\n"
    "    esp.lp.setup 0, t3, 2f\n"
    "    esp.src.q q5, q3, q4\n"
    "    esp.ld.128.usar.xp q3, a2, a4\n"
    "    esp.vmulas.u16.qacc.ld.xp q4, a2, a3, q5, q1\n"
    "2:  esp.vldbc.16.ip q1, a5, 2\n"
    "    esp.src.q q5, q3, q4\n"
    "    li a5, 15\n"
    "    esp.vmulas.u16.qacc q5, q1\n"
    "    addi t1, t1, 16\n"
    "    addi t0, t0, -1\n"
    "    esp.srcmb.u16.qacc q6, a5, 1, rhaz\n"
    "    nop\n"
    "    esp.vst.128.xp q6, a0, a1\n"
    "    bnez t0, 1b\n"
    "    ret\n"
    ".align 4\n"
    /* a0 out, a1 a, a2 b, a3 重み 2 つ, a4 桁, a5 回数 */
    "svg_p4_fx_between:\n"
    "    esp.vldbc.16.ip q6, a3, 2\n"
    "    esp.vldbc.16.ip q7, a3, 2\n"
    "    esp.vld.128.ip q0, a1, 16\n"
    "    esp.vld.128.ip q1, a2, 16\n"
    "    esp.lp.setup 0, a5, 1f\n"
    "    esp.zero.qacc\n"
    "    esp.vmulas.u16.qacc.ld.ip q0, a1, 16, q0, q6\n"
    "    esp.vmulas.u16.qacc.ld.ip q1, a2, 16, q1, q7\n"
    "    nop\n"
    "    esp.srcmb.u16.qacc q2, a4, 1, rhaz\n"
    "    nop\n"
    "1:  esp.vst.128.ip q2, a0, 16\n"
    "    ret\n"
    ".align 4\n"
    /* a0 dst, a1 割合, a2 次の面までの進み, a3 ディザ, a4 回数 */
    "svg_p4_fx_mix:\n"
    "    mv t0, a4\n"
    "    mv a5, a3\n"
    "    la a4, svg_p4_fx_mix_k\n"
    "    li a3, 7\n"
    "    esp.movx.w.sar a3\n"
    "    li a3, 16\n"
    "    sub a3, a3, a2\n"
    "    sub a3, a3, a2\n"
    "    sub a3, a3, a2\n"
    "    esp.lp.setup 0, t0, 1f\n"
    "    esp.vld.128.ip q0, a0, 0\n"
    "    esp.vld.128.xp q1, a1, a2\n"
    "    esp.vld.128.ip q6, a4, 16\n"
    "    esp.vld.128.ip q4, a4, 16\n"
    "    esp.vld.128.xp q2, a1, a2\n"
    "    esp.vsub.u16 q1, q6, q1\n"
    "    esp.vld.128.ip q5, a5, 16\n"
    "    esp.andq q3, q0, q4\n"
    "    esp.vmul.u16 q3, q3, q1\n"
    "    esp.vadd.u16 q2, q2, q5\n"
    "    esp.vld.128.ip q5, a4, 16\n"
    "    esp.vadd.u16 q2, q2, q3\n"
    "    esp.vld.128.xp q6, a1, a2\n"
    "    esp.vld.128.ip q3, a5, 16\n"
    "    esp.andq q2, q2, q4\n"
    "    esp.andq q4, q0, q5\n"
    "    esp.vadd.u16 q6, q6, q3\n"
    "    esp.vmul.u16.ld.incp q3, a4, q4, q4, q1\n"
    "    esp.vld.128.xp q7, a1, a3\n"
    "    esp.vadd.u16 q6, q6, q4\n"
    "    esp.vld.128.ip q4, a4, 16\n"
    "    esp.vmin.u16 q6, q6, q3\n"
    "    esp.vld.128.ip q3, a5, -32\n"
    "    esp.andq q6, q6, q5\n"
    "    esp.vld.128.ip q5, a4, 16\n"
    "    esp.andq q0, q0, q4\n"
    "    esp.orq q2, q2, q6\n"
    "    esp.vmul.u16.ld.incp q5, a4, q1, q1, q5\n"
    "    esp.vadd.u16 q7, q7, q3\n"
    "    esp.vld.128.ip q4, a4, 16\n"
    "    esp.vmul.u16 q0, q0, q1\n"
    "    addi a4, a4, -128\n"
    "    esp.vadd.u16 q7, q7, q0\n"
    "    esp.vmin.u16 q7, q7, q5\n"
    "    esp.vmul.u16 q7, q7, q4\n"
    "    nop\n"
    "    esp.orq q2, q2, q7\n"
    "1:  esp.vst.128.ip q2, a0, 16\n"
    "    ret\n"
    ".align 4\n"
    /* a0 dst, a1 下地の写し, a2 係数 11 個, a3 ディザ, a4 回数 */
    "svg_p4_fx_fade:\n"
    "    li a5, 8\n"
    "    esp.movx.w.sar a5\n"
    "    esp.lp.setup 0, a4, 1f\n"
    "    esp.vld.128.ip q0, a0, 0\n"
    "    esp.vldbc.16.ip q2, a2, 2\n"
    "    esp.vld.128.ip q1, a1, 16\n"
    "    esp.vldbc.16.ip q6, a2, 2\n"
    "    esp.andq q3, q0, q2\n"
    "    esp.andq q4, q1, q2\n"
    "    esp.vldbc.16.ip q7, a2, 2\n"
    "    esp.vmul.u16 q3, q3, q6\n"
    "    esp.vmul.u16 q4, q4, q7\n"
    "    esp.vld.128.ip q5, a3, 16\n"
    "    esp.vldbc.16.ip q6, a2, 2\n"
    "    esp.vadd.u16 q3, q3, q4\n"
    "    esp.vldbc.16.ip q7, a2, 2\n"
    "    esp.vadd.u16 q3, q3, q5\n"
    "    esp.andq q4, q0, q6\n"
    "    esp.andq q5, q1, q6\n"
    "    esp.vmul.u16 q4, q4, q7\n"
    "    esp.vldbc.16.ip q7, a2, 2\n"
    "    esp.andq q3, q3, q2\n"
    "    esp.vmul.u16 q5, q5, q7\n"
    "    esp.vldbc.16.ip q2, a2, 2\n"
    "    esp.vld.128.ip q7, a3, 16\n"
    "    esp.vadd.u16 q4, q4, q5\n"
    "    esp.vldbc.16.ip q5, a2, 2\n"
    "    esp.vmul.u16 q4, q4, q2\n"
    "    esp.vldbc.16.ip q2, a2, 2\n"
    "    esp.andq q0, q0, q5\n"
    "    esp.vadd.u16 q4, q4, q7\n"
    "    esp.andq q1, q1, q5\n"
    "    esp.vldbc.16.ip q7, a2, 2\n"
    "    esp.vmul.u16 q0, q0, q2\n"
    "    esp.vmul.u16 q1, q1, q7\n"
    "    esp.vld.128.ip q5, a3, -32\n"
    "    esp.vldbc.16.ip q2, a2, -20\n"
    "    esp.vadd.u16 q0, q0, q1\n"
    "    esp.andq q4, q4, q6\n"
    "    esp.vadd.u16 q0, q0, q5\n"
    "    esp.vadd.u16 q0, q0, q5\n"
    "    esp.vmul.u16 q0, q0, q2\n"
    "    esp.orq q3, q3, q4\n"
    "    esp.orq q3, q3, q0\n"
    "1:  esp.vst.128.ip q3, a0, 16\n"
    "    ret\n"
    ".section .rodata.svg_p4_fx, \"a\"\n"
    ".align 4\n"
    "svg_p4_fx_mix_k:\n"
    "    .irp v, 128, 0xF800, 0x07E0, 0x07FF, 0x001F, 16384, 0x0FFF, 1\n"
    "    .rept 8\n"
    "    .half \\v\n"
    "    .endr\n"
    "    .endr\n"
    ".previous\n"
);

extern void svg_p4_fx_fir_u8(void *out, size_t out_step, const void *src, size_t step, size_t blocks, const void *w, uint32_t radius);
extern void svg_p4_fx_fir_u16(void *out, size_t out_step, const void *src, size_t step, size_t blocks, const void *w, uint32_t radius);
extern void svg_p4_fx_fir_u8_any(void *out, size_t out_step, const void *src, size_t step, size_t blocks, const void *w, uint32_t radius);
extern void svg_p4_fx_fir_u16_any(void *out, size_t out_step, const void *src, size_t step, size_t blocks, const void *w, uint32_t radius);
extern void svg_p4_fx_between(uint16_t *out, const uint16_t *a, const uint16_t *b, const uint16_t w[2], uint32_t shift, size_t blocks);
extern void svg_p4_fx_mix(uint16_t *dst, const uint16_t *plane, size_t step, const svg_dither_row_t *t, size_t blocks);
extern void svg_p4_fx_fade(uint16_t *dst, const uint16_t *back, const uint16_t k[11], const svg_dither_row_t *t, size_t blocks);
#endif

/* =========================================================================
 * まとめて掛ける不透明度
 *
 * 中身だけの層を作ると、層には色と濃さの両方が要る。下地に直接描いてから下地と混ぜれば、
 * 下地の写しだけで同じ結果になる:
 *   a * (C + (1 - A) * B) + (1 - a) * B  =  a * C + (1 - a * A) * B
 * ========================================================================= */
static void fade_c(uint16_t *dst, const uint16_t *back, size_t n, uint32_t opacity_u8,
                   uint32_t x, const svg_dither_row_t *t, bool swap) {
    const uint32_t a = opacity_u8 + (opacity_u8 >> 7); /* 0..256 */
    const uint32_t b = 256u - a;
    for (size_t i = 0u; i < n; ++i, ++x) {
        if (dst[i] == back[i]) continue;
        const uint32_t d = fx_swap(dst[i], swap), s = fx_swap(back[i], swap);
        const uint32_t k = x & 7u;
        const uint32_t r = ((d >> 11) * a + (s >> 11) * b) * 8u + t->r[k];
        const uint32_t g = ((d >> 5) & 63u) * a + ((s >> 5) & 63u) * b + t->g[k] * 8u;
        const uint32_t e = (d & 31u) * a + (s & 31u) * b + t->b[k] * 2u;
        dst[i] = fx_swap((uint16_t)((r & 0xF800u) | ((g >> 3) & 0x07E0u) | (e >> 8)), swap);
    }
}

void svg_fx_lerp_c(uint16_t *dst, const uint16_t *back, size_t n, uint32_t opacity_u8,
                   uint32_t x, uint32_t y, bool dither, bool swap) {
    fade_c(dst, back, n, opacity_u8, x, svg_pie_dither_row(y, dither), swap);
}

void svg_fx_lerp(uint16_t *dst, const uint16_t *back, size_t n, uint32_t opacity_u8,
                 uint32_t x, uint32_t y, bool dither, bool swap) {
    const svg_dither_row_t *t = svg_pie_dither_row(y, dither);
#if defined(SVG_PIE_P4)
    const size_t head = (0u - x) & 7u;
    if (!swap && n >= head + 8u && ((uintptr_t)(dst + head) & 15u) == 0u && ((uintptr_t)(back + head) & 15u) == 0u) {
        const uint32_t a = opacity_u8 + (opacity_u8 >> 7), b = 256u - a;
        if (a == 0u || b == 0u) {
            if (a == 0u) memcpy(dst, back, n * sizeof(*dst));
            return;
        }
        const uint16_t k[11] = { 0xF800u, (uint16_t)a, (uint16_t)b, 0x07E0u, (uint16_t)(a * 8u), (uint16_t)(b * 8u), 32u,
                                 0x001Fu, (uint16_t)(a * 256u), (uint16_t)(b * 256u), 1u };
        const size_t blocks = (n - head) >> 3, done = head + blocks * 8u;
        fade_c(dst, back, head, opacity_u8, x, t, false);
        svg_p4_fx_fade(dst + head, back + head, k, t, blocks);
        fade_c(dst + done, back + done, n - done, opacity_u8, x + (uint32_t)done, t, false);
        return;
    }
#endif
    fade_c(dst, back, n, opacity_u8, x, t, swap);
}

/* =========================================================================
 * ぼかし
 * ========================================================================= */
void svg_fx_kernel(svg_fx_kernel_t *k, float sigma) {
    memset(k, 0, sizeof(*k));
    if (!(sigma > 0.2f)) {
        k->w8[0] = 255u; /* 使わない。radius == 0 は写すだけ */
        k->w16[0] = 32768u;
        return;
    }
    uint32_t r = (uint32_t)ceilf(sigma * 3.0f);
    if (r > SVG_FX_MAX_RADIUS) r = SVG_FX_MAX_RADIUS;
    float w[SVG_FX_MAX_RADIUS + 1u], sum = 0.0f;
    const float c = -0.5f / (sigma * sigma);
    for (uint32_t i = 0u; i <= r; ++i) {
        w[i] = expf(c * (float)(i * i));
        sum += (i == 0u) ? w[i] : 2.0f * w[i];
    }
    k->radius = r;
    int32_t left8 = 256, left16 = 32768;
    for (uint32_t i = r; i > 0u; --i) {
        const int32_t v8 = (int32_t)(w[i] / sum * 256.0f + 0.5f), v16 = (int32_t)(w[i] / sum * 32768.0f + 0.5f);
        k->w8[r - i] = k->w8[r + i] = (uint8_t)v8;
        k->w16[r - i] = k->w16[r + i] = (uint16_t)v16;
        left8 -= 2 * v8;
        left16 -= 2 * v16;
    }
    k->w8[r] = (uint8_t)((left8 > 255) ? 255 : left8); /* 残りを真ん中に足して、合計をそろえる */
    k->w16[r] = (uint16_t)left16;
}

#define FX_FIR_C(name, type, acc_type, weights, lanes, half, shift) \
void name(type *out, size_t out_step, const type *src, size_t step, size_t blocks, const svg_fx_kernel_t *k) { \
    const uint32_t taps = 2u * k->radius + 1u; \
    for (; blocks > 0u; --blocks, out += out_step, src += lanes) { \
        acc_type acc[lanes] = { 0u }; \
        const type *s = src; \
        for (uint32_t j = 0u; j < taps; ++j, s += step) { \
            const acc_type w = k->weights[j]; \
            for (uint32_t i = 0u; i < lanes; ++i) acc[i] += w * s[i]; \
        } \
        for (uint32_t i = 0u; i < lanes; ++i) out[i] = (type)((acc[i] + half) >> shift); \
    } \
}
FX_FIR_C(svg_fx_fir_u8_c, uint8_t, uint32_t, w8, 16u, 128u, 8)
FX_FIR_C(svg_fx_fir_u16_c, uint16_t, uint32_t, w16, 8u, 16384u, 15)

void svg_fx_fir_u8(uint8_t *out, size_t out_step, const uint8_t *src, size_t step, size_t blocks, const svg_fx_kernel_t *k) {
#if defined(SVG_PIE_P4)
    if (blocks > 0u && k->radius > 0u && (((uintptr_t)out | out_step) & 15u) == 0u) {
        ((((uintptr_t)src | step) & 15u) == 0u ? svg_p4_fx_fir_u8 : svg_p4_fx_fir_u8_any)(out, out_step, src, step, blocks, k->w8, k->radius);
        return;
    }
#endif
    svg_fx_fir_u8_c(out, out_step, src, step, blocks, k);
}

void svg_fx_fir_u16(uint16_t *out, size_t out_step, const uint16_t *src, size_t step, size_t blocks, const svg_fx_kernel_t *k) {
#if defined(SVG_PIE_P4)
    if (blocks > 0u && k->radius > 0u && (((uintptr_t)out | (out_step * 2u)) & 15u) == 0u) {
        ((((uintptr_t)src | (step * 2u)) & 15u) == 0u ? svg_p4_fx_fir_u16 : svg_p4_fx_fir_u16_any)
            (out, out_step * 2u, src, step * 2u, blocks, k->w16, k->radius);
        return;
    }
#endif
    svg_fx_fir_u16_c(out, out_step, src, step, blocks, k);
}

uint16_t svg_fx_to_linear(uint8_t srgb) {
    const float v = (float)srgb * (1.0f / 255.0f);
    const float l = (v <= 0.04045f) ? v / 12.92f : powf((v + 0.055f) / 1.055f, 2.4f);
    return (uint16_t)(l * 32767.0f + 0.5f);
}

float svg_fx_to_srgb(float l) {
    return (l <= 0.0031308f) ? l * 12.92f : 1.055f * powf(l, 1.0f / 2.4f) - 0.055f;
}

/* =========================================================================
 * 小さく作った絵を重ねる
 * ========================================================================= */
void svg_fx_between_c(uint16_t *out, const uint16_t *a, const uint16_t *b, size_t blocks, uint32_t wa, uint32_t wb, uint32_t shift) {
    for (size_t i = 0u; i < blocks * 8u; ++i) out[i] = (uint16_t)((a[i] * wa + b[i] * wb + (1u << (shift - 1u))) >> shift);
}

void svg_fx_between(uint16_t *out, const uint16_t *a, const uint16_t *b, size_t blocks, uint32_t wa, uint32_t wb, uint32_t shift) {
#if defined(SVG_PIE_P4)
    if (blocks > 0u) {
        const uint16_t w[2] = { (uint16_t)wa, (uint16_t)wb };
        svg_p4_fx_between(out, a, b, w, shift, blocks);
    }
#else
    svg_fx_between_c(out, a, b, blocks, wa, wb, shift);
#endif
}

static void mix_c(uint16_t *dst, const uint16_t *plane, size_t step, uint32_t x0, uint32_t x1, const svg_dither_row_t *t, bool swap) {
    for (uint32_t x = x0; x < x1; ++x) {
        const uint32_t k = x & 7u, d = fx_swap(dst[x], swap), keep = 128u - plane[x];
        uint32_t r = (uint32_t)plane[step + x] + t->r[k] + (((d & 0xF800u) * keep) >> 7);
        uint32_t g = (uint32_t)plane[2u * step + x] + t->g[k] + (((d & 0x07E0u) * keep) >> 7);
        uint32_t b = (uint32_t)plane[3u * step + x] + t->b[k] + (d & 0x001Fu) * keep;
        if (r > 0xFFFFu) r = 0xFFFFu;
        if (g > 0x07FFu) g = 0x07FFu;
        if (b > 0x0FFFu) b = 0x0FFFu;
        dst[x] = fx_swap((uint16_t)((r & 0xF800u) | (g & 0x07E0u) | (b >> 7)), swap);
    }
}

void svg_fx_mix_c(uint16_t *dst, const uint16_t *plane, size_t step, uint32_t x0, uint32_t x1, uint32_t y, bool dither, bool swap) {
    mix_c(dst, plane, step, x0, x1, svg_pie_dither_row(y, dither), swap);
}

void svg_fx_mix(uint16_t *dst, const uint16_t *plane, size_t step, uint32_t x0, uint32_t x1, uint32_t y, bool dither, bool swap) {
    const svg_dither_row_t *t = svg_pie_dither_row(y, dither);
#if defined(SVG_PIE_P4)
    const uint32_t in = (x0 + 7u) & ~7u;
    if (!swap && in + 8u <= x1 && (((uintptr_t)dst | (uintptr_t)plane | (step * 2u)) & 15u) == 0u) {
        const uint32_t blocks = (x1 - in) >> 3;
        mix_c(dst, plane, step, x0, in, t, false); /* 半端な端は、ほかのコアが描いている画素に触れないよう 1 つずつ */
        svg_p4_fx_mix(dst + in, plane + in, step * 2u, t, blocks);
        x0 = in + blocks * 8u;
    }
#endif
    mix_c(dst, plane, step, x0, x1, t, swap);
}

/* =========================================================================
 * feTurbulence (Filter Effects Module の計算どおり。同じ seed なら同じ形になる)
 * ========================================================================= */
static int32_t noise_random(int32_t seed) {
    int32_t r = 16807 * (seed % 127773) - 2836 * (seed / 127773);
    return (r <= 0) ? r + 2147483647 : r;
}

void svg_fx_noise_init(svg_fx_noise_t *n, float seed, uint8_t channel_x, uint8_t channel_y) {
    int32_t s = (int32_t)seed;
    if (svg_fx_noise_is(n, s, channel_x, channel_y)) return;
    n->ready = true;
    n->seed = s;
    n->channel[0] = channel_x;
    n->channel[1] = channel_y;
    if (s <= 0) s = -(s % 2147483646) + 1;
    if (s > 2147483646) s = 2147483646;
    for (uint32_t ch = 0u; ch < 4u; ++ch) {
        for (uint32_t i = 0u; i < 256u; ++i) {
            float v[2];
            for (uint32_t j = 0u; j < 2u; ++j) {
                s = noise_random(s);
                v[j] = (float)((s % 512) - 256);
            }
            if (ch != channel_x && ch != channel_y) continue;
            const float len = sqrtf(v[0] * v[0] + v[1] * v[1]);
            const float k = (len > 0.0f) ? 16384.0f / len : 0.0f;
            for (uint32_t c = 0u; c < 2u; ++c) {
                if (ch != n->channel[c]) continue;
                n->grad[c][i][0] = (int16_t)(v[0] * k);
                n->grad[c][i][1] = (int16_t)(v[1] * k);
            }
        }
    }
    for (uint32_t i = 0u; i < 256u; ++i) n->lattice[i] = (uint8_t)i;
    for (uint32_t i = 255u; i > 0u; --i) {
        s = noise_random(s);
        const uint32_t j = (uint32_t)s & 255u;
        const uint8_t keep = n->lattice[i];
        n->lattice[i] = n->lattice[j];
        n->lattice[j] = keep;
    }
}

/* floorf は関数の呼び出しになる。v は int32_t に入る値 */
static inline int32_t floor_i32(float v) {
    const int32_t i = (int32_t)v;
    return i - ((float)i > v);
}

/* 整数に入らないほど遠い所では、目盛り 1 つも float で表せず、模様に意味がない。0 にしておく。数でない値も 0 になる */
static inline float noise_coord(float v) {
    return (v > -2147483648.0f && v < 2147483648.0f) ? v : 0.0f;
}

void svg_fx_noise(const svg_fx_noise_t *n, float x, float y, uint32_t octaves, bool turbulence, float out[2]) {
    float sum[2] = { 0.0f, 0.0f }, amp = 1.0f;
    for (uint32_t o = 0u; o < octaves; ++o, amp *= 0.5f, x *= 2.0f, y *= 2.0f) {
        x = noise_coord(x);
        y = noise_coord(y);
        const int32_t ix = floor_i32(x), iy = floor_i32(y);
        const float rx0 = x - (float)ix, ry0 = y - (float)iy, rx1 = rx0 - 1.0f, ry1 = ry0 - 1.0f;
        const uint32_t bx = (uint32_t)ix, by = (uint32_t)iy; /* 仕様の +4096 は、256 で割った余りには効かない */
        const uint32_t i = n->lattice[bx & 255u], j = n->lattice[(bx + 1u) & 255u];
        const uint32_t y0 = by & 255u, y1 = (by + 1u) & 255u;
        const uint32_t b00 = n->lattice[(i + y0) & 255u], b10 = n->lattice[(j + y0) & 255u];
        const uint32_t b01 = n->lattice[(i + y1) & 255u], b11 = n->lattice[(j + y1) & 255u];
        const float sx = rx0 * rx0 * (3.0f - 2.0f * rx0), sy = ry0 * ry0 * (3.0f - 2.0f * ry0);
        for (uint32_t c = 0u; c < 2u; ++c) {
            const int16_t (*g)[2] = n->grad[c];
            float u = rx0 * g[b00][0] + ry0 * g[b00][1], v = rx1 * g[b10][0] + ry0 * g[b10][1];
            const float a = u + sx * (v - u);
            u = rx0 * g[b01][0] + ry1 * g[b01][1];
            v = rx1 * g[b11][0] + ry1 * g[b11][1];
            const float b = u + sx * (v - u);
            float e = (a + sy * (b - a)) * (1.0f / 16384.0f);
            if (turbulence) e = fabsf(e);
            sum[c] += e * amp;
        }
    }
    for (uint32_t c = 0u; c < 2u; ++c) {
        float v = turbulence ? sum[c] : (sum[c] + 1.0f) * 0.5f;
        out[c] = (v < 0.0f) ? 0.0f : (v > 1.0f) ? 1.0f : v;
    }
}
