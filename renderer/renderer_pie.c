#include "renderer_pie.h"
#include <string.h>

static inline uint16_t pie_bswap16(uint16_t v) {
    return (uint16_t)((v >> 8) | (v << 8));
}

static inline uint16_t pie_encode_pixel(uint16_t native565, bool swap) {
    return swap ? pie_bswap16(native565) : native565;
}

static inline uint16_t pie_rgba_to_rgb565(uint32_t rgba) {
    uint32_t r = (rgba >> 24) & 0xFFu;
    uint32_t g = (rgba >> 16) & 0xFFu;
    uint32_t b = (rgba >> 8)  & 0xFFu;
    return (uint16_t)(((r & 0xF8u) << 8) | ((g & 0xFCu) << 3) | (b >> 3));
}

static inline uint16_t pie_blend_native_precomp(
    uint16_t dst,
    uint32_t sr_a,
    uint32_t sg_a,
    uint32_t sb_a,
    uint32_t inv
) {
    uint32_t dr = (((uint32_t)(dst >> 11) & 0x1Fu) * 16847u) >> 11;
    uint32_t dg = (((uint32_t)(dst >> 5)  & 0x3Fu) * 8290u)  >> 11;
    uint32_t db = (((uint32_t)(dst)       & 0x1Fu) * 16847u) >> 11;

    uint32_t xr = sr_a + dr * inv;
    uint32_t xg = sg_a + dg * inv;
    uint32_t xb = sb_a + db * inv;

    uint32_t or_ = ((xr >> 8) + xr + 1u) >> 8;
    uint32_t og  = ((xg >> 8) + xg + 1u) >> 8;
    uint32_t ob  = ((xb >> 8) + xb + 1u) >> 8;
    return (uint16_t)(((or_ & 0xF8u) << 8) | ((og & 0xFCu) << 3) | (ob >> 3));
}

static inline uint16_t pie_blend_native_scalar(
    uint16_t dst,
    uint32_t sr,
    uint32_t sg,
    uint32_t sb,
    uint32_t sa
) {
    if (sa == 0u) return dst;
    if (sa == 255u) {
        return (uint16_t)(((sr & 0xF8u) << 8) | ((sg & 0xFCu) << 3) | (sb >> 3));
    }
    return pie_blend_native_precomp(dst, sr * sa + 127u, sg * sa + 127u, sb * sa + 127u, 255u - sa);
}

static inline uint16_t pie_blend_pixel_scalar(
    uint16_t dst_stored,
    uint32_t sr,
    uint32_t sg,
    uint32_t sb,
    uint32_t sa,
    bool swap
) {
    if (sa == 0u) return dst_stored;
    if (sa == 255u) {
        uint16_t solid = (uint16_t)(((sr & 0xF8u) << 8) | ((sg & 0xFCu) << 3) | (sb >> 3));
        return pie_encode_pixel(solid, swap);
    }
    uint16_t dst = swap ? pie_bswap16(dst_stored) : dst_stored;
    uint16_t out = pie_blend_native_scalar(dst, sr, sg, sb, sa);
    return swap ? pie_bswap16(out) : out;
}

uint16_t svg_pie_blend_pixel_exact_math(
    uint16_t dst_native,
    uint8_t sr,
    uint8_t sg,
    uint8_t sb,
    uint8_t sa
) {
    /* Exact fixed-point algorithm executed by the ESP32-S3 PIE kernels (SAR = 11):
     *   d5_r = (dst * 1) >> 11,            dr = (d5_r * 16847) >> 11  == (d5_r * 255) / 31
     *   d6_g = ((dst & 0x07E0) * 64) >> 11, dg = (d6_g * 8290)  >> 11  == (d6_g * 255) / 63
     *   d5_b = dst & 0x001F,               db = (d5_b * 16847) >> 11  == (d5_b * 255) / 31
     *   exact /255 for x = s*a + d*(255-a) + 127 (0 <= x <= 65152) via 40-bit QACC:
     *     t = x >> 8;  out = (t + x + 1) >> 8 == floor(x / 255)
     */
    uint32_t d5_r = ((uint32_t)dst_native * 1u) >> 11;
    uint32_t dr   = (d5_r * 16847u) >> 11;
    uint32_t d6_g = (((uint32_t)dst_native & 0x07E0u) * 64u) >> 11;
    uint32_t dg   = (d6_g * 8290u) >> 11;
    uint32_t d5_b = (uint32_t)dst_native & 0x001Fu;
    uint32_t db   = (d5_b * 16847u) >> 11;

    uint32_t a    = (uint32_t)sa;
    uint32_t inv  = 255u - a;

    uint32_t xr = (uint32_t)sr * a + dr * inv + 127u;
    uint32_t or_ = ((xr >> 8) + xr + 1u) >> 8;

    uint32_t xg = (uint32_t)sg * a + dg * inv + 127u;
    uint32_t og  = ((xg >> 8) + xg + 1u) >> 8;

    uint32_t xb = (uint32_t)sb * a + db * inv + 127u;
    uint32_t ob  = ((xb >> 8) + xb + 1u) >> 8;

    uint32_t r565 = ((((or_ & 0x00F8u) * 32768u) >> 11) * 32768u) >> 11;
    uint32_t g565 = ((og & 0x00FCu) * 16384u) >> 11;
    uint32_t b565 = (ob * 256u) >> 11;
    return (uint16_t)(r565 | g565 | b565);
}

#if defined(__XTENSA__) && defined(CONFIG_IDF_TARGET_ESP32S3)

/* Constant tables for EE.VLDBC.16.IP (2-byte aligned, fits in a single 32B cache line). */
static const uint16_t SVG_PIE_ALIGN16 k_pie_const_k2[12] = {
    1u,
    16847u, 0x00F8u, 32768u,
    0x07E0u, 64u, 8290u, 0x00FCu, 16384u,
    0x001Fu, 16847u, 256u
};

static const uint16_t SVG_PIE_ALIGN16 k_pie_const_k3[14] = {
    1u, 127u,
    255u,
    16847u, 0x00F8u, 32768u,
    0x07E0u, 64u, 8290u, 0x00FCu, 16384u,
    0x001Fu, 16847u, 256u
};

/* Kernel 1: 128-bit fill (8 pixels/iteration, 3-byte loopgtz body).
 * dst MUST be 16-byte aligned and blocks > 0. */
static __attribute__((noinline)) void pie_fill_u16_blocks(
    uint16_t *dst,
    size_t blocks,
    uint16_t val
) {
    const uint16_t *vp = &val;
    __asm__ volatile (
        "EE.VLDBC.16 q0, %[vp]\n"
        "loopgtz %[blocks], 1f\n"
        "EE.VST.128.IP q0, %[dst], 16\n"
        "1:\n"
        : [dst] "+&a"(dst)
        : [vp] "a"(vp), [blocks] "a"(blocks), "m"(val)
        : "memory"
    );
}

/* Kernel 2 (native): 8-pixel constant-color RGB565 blend (162-byte loopgtz body).
 * dst MUST be 16-byte aligned and blocks > 0. */
static __attribute__((noinline)) void pie_blend_const_blocks_native(
    uint16_t *dst,
    size_t blocks,
    const uint16_t *params,
    uint16_t inv_a
) {
    const uint16_t *cptr = k_pie_const_k2;
    const uint16_t *invp = &inv_a;
    uint32_t saved_sar, tmp_sar, sh8;
    __asm__ volatile (
        "rsr.sar %[saved_sar]\n"
        "movi %[tmp_sar], 11\n"
        "wsr.sar %[tmp_sar]\n"
        "movi %[sh8], 8\n"
        "EE.VLDBC.16.IP q7, %[cptr], 2\n"
        "EE.VLDBC.16 q6, %[invp]\n"
        "EE.VLDBC.16.IP q4, %[params], 2\n"
        "EE.VLDBC.16.IP q5, %[params], 2\n"
        "loopgtz %[blocks], 1f\n"
        "EE.VLD.128.IP q1, %[dst], 0\n"
        /* Red */
        "EE.VMUL.U16 q3, q1, q7\n"
        "EE.VLDBC.16.IP q2, %[cptr], 2\n"
        "EE.VMUL.U16 q3, q3, q2\n"
        "EE.ZERO.QACC\n"
        "EE.VMULAS.U16.QACC q4, q7\n"
        "EE.VMULAS.U16.QACC q3, q6\n"
        "EE.SRCMB.S16.QACC q2, %[sh8], 0\n"
        "EE.VMULAS.U16.QACC q4, q7\n"
        "EE.VMULAS.U16.QACC q7, q7\n"
        "EE.VMULAS.U16.QACC q3, q6\n"
        "EE.SRCMB.S16.QACC q3, %[sh8], 0\n"
        "EE.VLDBC.16.IP q2, %[cptr], 2\n"
        "EE.ANDQ q3, q3, q2\n"
        "EE.VLDBC.16.IP q2, %[cptr], 2\n"
        "EE.VMUL.U16 q3, q3, q2\n"
        "EE.VMUL.U16 q3, q3, q2\n"
        /* Green */
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.ANDQ q2, q1, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q2, q2, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q2, q2, q0\n"
        "EE.ZERO.QACC\n"
        "EE.VMULAS.U16.QACC q5, q7\n"
        "EE.VMULAS.U16.QACC q2, q6\n"
        "EE.SRCMB.S16.QACC q0, %[sh8], 0\n"
        "EE.VMULAS.U16.QACC q5, q7\n"
        "EE.VMULAS.U16.QACC q7, q7\n"
        "EE.VMULAS.U16.QACC q2, q6\n"
        "EE.SRCMB.S16.QACC q2, %[sh8], 0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.ANDQ q2, q2, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q2, q2, q0\n"
        "EE.ORQ q3, q3, q2\n"
        /* Blue */
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.ANDQ q1, q1, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q1, q1, q0\n"
        "EE.VLDBC.16 q0, %[params]\n"
        "EE.ZERO.QACC\n"
        "EE.VMULAS.U16.QACC q0, q7\n"
        "EE.VMULAS.U16.QACC q1, q6\n"
        "EE.SRCMB.S16.QACC q2, %[sh8], 0\n"
        "EE.VMULAS.U16.QACC q0, q7\n"
        "EE.VMULAS.U16.QACC q7, q7\n"
        "EE.VMULAS.U16.QACC q1, q6\n"
        "EE.SRCMB.S16.QACC q1, %[sh8], 0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q1, q1, q0\n"
        "EE.ORQ q3, q3, q1\n"
        "EE.VST.128.IP q3, %[dst], 16\n"
        "addi %[cptr], %[cptr], -22\n"
        "1:\n"
        "wsr.sar %[saved_sar]\n"
        : [dst] "+&a"(dst),
          [cptr] "+&a"(cptr),
          [params] "+&a"(params),
          [saved_sar] "=&a"(saved_sar),
          [tmp_sar] "=&a"(tmp_sar),
          [sh8] "=&a"(sh8)
        : [blocks] "a"(blocks),
          [invp] "a"(invp),
          "m"(inv_a)
        : "memory"
    );
}

/* Kernel 2 (byte-swapped): 8-pixel constant-color RGB565 blend (174-byte loopgtz body).
 * dst MUST be 16-byte aligned and blocks > 0. */
static __attribute__((noinline)) void pie_blend_const_blocks_swap(
    uint16_t *dst,
    size_t blocks,
    const uint16_t *params,
    uint16_t inv_a
) {
    const uint16_t *cptr = k_pie_const_k2;
    const uint16_t *invp = &inv_a;
    uint32_t saved_sar, tmp_sar, sh8;
    __asm__ volatile (
        "rsr.sar %[saved_sar]\n"
        "movi %[tmp_sar], 11\n"
        "wsr.sar %[tmp_sar]\n"
        "movi %[sh8], 8\n"
        "EE.VLDBC.16.IP q7, %[cptr], 2\n"
        "EE.VLDBC.16 q6, %[invp]\n"
        "EE.VLDBC.16.IP q4, %[params], 2\n"
        "EE.VLDBC.16.IP q5, %[params], 2\n"
        "loopgtz %[blocks], 1f\n"
        "EE.VLD.128.IP q0, %[dst], 0\n"
        "EE.VUNZIP.8 q0, q1\n"
        "EE.VZIP.8 q1, q0\n"
        /* Red */
        "EE.VMUL.U16 q3, q1, q7\n"
        "EE.VLDBC.16.IP q2, %[cptr], 2\n"
        "EE.VMUL.U16 q3, q3, q2\n"
        "EE.ZERO.QACC\n"
        "EE.VMULAS.U16.QACC q4, q7\n"
        "EE.VMULAS.U16.QACC q3, q6\n"
        "EE.SRCMB.S16.QACC q2, %[sh8], 0\n"
        "EE.VMULAS.U16.QACC q4, q7\n"
        "EE.VMULAS.U16.QACC q7, q7\n"
        "EE.VMULAS.U16.QACC q3, q6\n"
        "EE.SRCMB.S16.QACC q3, %[sh8], 0\n"
        "EE.VLDBC.16.IP q2, %[cptr], 2\n"
        "EE.ANDQ q3, q3, q2\n"
        "EE.VLDBC.16.IP q2, %[cptr], 2\n"
        "EE.VMUL.U16 q3, q3, q2\n"
        "EE.VMUL.U16 q3, q3, q2\n"
        /* Green */
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.ANDQ q2, q1, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q2, q2, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q2, q2, q0\n"
        "EE.ZERO.QACC\n"
        "EE.VMULAS.U16.QACC q5, q7\n"
        "EE.VMULAS.U16.QACC q2, q6\n"
        "EE.SRCMB.S16.QACC q0, %[sh8], 0\n"
        "EE.VMULAS.U16.QACC q5, q7\n"
        "EE.VMULAS.U16.QACC q7, q7\n"
        "EE.VMULAS.U16.QACC q2, q6\n"
        "EE.SRCMB.S16.QACC q2, %[sh8], 0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.ANDQ q2, q2, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q2, q2, q0\n"
        "EE.ORQ q3, q3, q2\n"
        /* Blue */
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.ANDQ q1, q1, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q1, q1, q0\n"
        "EE.VLDBC.16 q0, %[params]\n"
        "EE.ZERO.QACC\n"
        "EE.VMULAS.U16.QACC q0, q7\n"
        "EE.VMULAS.U16.QACC q1, q6\n"
        "EE.SRCMB.S16.QACC q2, %[sh8], 0\n"
        "EE.VMULAS.U16.QACC q0, q7\n"
        "EE.VMULAS.U16.QACC q7, q7\n"
        "EE.VMULAS.U16.QACC q1, q6\n"
        "EE.SRCMB.S16.QACC q1, %[sh8], 0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q1, q1, q0\n"
        "EE.ORQ q3, q3, q1\n"
        "EE.VUNZIP.8 q3, q1\n"
        "EE.VZIP.8 q1, q3\n"
        "EE.VST.128.IP q1, %[dst], 16\n"
        "addi %[cptr], %[cptr], -22\n"
        "1:\n"
        "wsr.sar %[saved_sar]\n"
        : [dst] "+&a"(dst),
          [cptr] "+&a"(cptr),
          [params] "+&a"(params),
          [saved_sar] "=&a"(saved_sar),
          [tmp_sar] "=&a"(tmp_sar),
          [sh8] "=&a"(sh8)
        : [blocks] "a"(blocks),
          [invp] "a"(invp),
          "m"(inv_a)
        : "memory"
    );
}

/* Kernel 3 (native): 8-pixel per-pixel alpha RGB565 blend (207-byte loopgtz body).
 * dst MUST be 16-byte aligned, alpha MUST be 8-byte aligned, and blocks > 0. */
static __attribute__((noinline)) void pie_blend_alpha_blocks_native(
    uint16_t *dst,
    const uint8_t *alpha,
    size_t blocks,
    const uint16_t *srgb
) {
    const uint16_t *cptr = k_pie_const_k3;
    uint32_t saved_sar, tmp_sar, sh8;
    __asm__ volatile (
        "rsr.sar %[saved_sar]\n"
        "movi %[tmp_sar], 11\n"
        "wsr.sar %[tmp_sar]\n"
        "movi %[sh8], 8\n"
        "EE.VLDBC.16.IP q4, %[cptr], 2\n"
        "EE.VLDBC.16.IP q7, %[cptr], 2\n"
        "loopgtz %[blocks], 1f\n"
        "EE.VLD.128.IP q1, %[dst], 0\n"
        "EE.VLD.L.64.IP q6, %[alpha], 8\n"
        "EE.ZERO.Q q0\n"
        "EE.VZIP.8 q6, q0\n"
        "EE.VLDBC.16.IP q5, %[cptr], 2\n"
        "EE.VSUBS.S16 q5, q5, q6\n"
        /* Red */
        "EE.VMUL.U16 q3, q1, q4\n"
        "EE.VLDBC.16.IP q2, %[cptr], 2\n"
        "EE.VMUL.U16 q3, q3, q2\n"
        "EE.VLDBC.16.IP q0, %[srgb], 2\n"
        "EE.ZERO.QACC\n"
        "EE.VMULAS.U16.QACC q0, q6\n"
        "EE.VMULAS.U16.QACC q3, q5\n"
        "EE.VMULAS.U16.QACC q7, q4\n"
        "EE.SRCMB.S16.QACC q2, %[sh8], 0\n"
        "EE.VMULAS.U16.QACC q0, q6\n"
        "EE.VMULAS.U16.QACC q3, q5\n"
        "EE.VMULAS.U16.QACC q7, q4\n"
        "EE.VMULAS.U16.QACC q4, q4\n"
        "EE.SRCMB.S16.QACC q3, %[sh8], 0\n"
        "EE.VLDBC.16.IP q2, %[cptr], 2\n"
        "EE.ANDQ q3, q3, q2\n"
        "EE.VLDBC.16.IP q2, %[cptr], 2\n"
        "EE.VMUL.U16 q3, q3, q2\n"
        "EE.VMUL.U16 q3, q3, q2\n"
        /* Green */
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.ANDQ q2, q1, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q2, q2, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q2, q2, q0\n"
        "EE.VLDBC.16 q0, %[srgb]\n"
        "EE.ZERO.QACC\n"
        "EE.VMULAS.U16.QACC q0, q6\n"
        "EE.VMULAS.U16.QACC q2, q5\n"
        "EE.VMULAS.U16.QACC q7, q4\n"
        "EE.SRCMB.S16.QACC q0, %[sh8], 0\n"
        "EE.VLDBC.16.IP q0, %[srgb], 2\n"
        "EE.VMULAS.U16.QACC q0, q6\n"
        "EE.VMULAS.U16.QACC q2, q5\n"
        "EE.VMULAS.U16.QACC q7, q4\n"
        "EE.VMULAS.U16.QACC q4, q4\n"
        "EE.SRCMB.S16.QACC q2, %[sh8], 0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.ANDQ q2, q2, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q2, q2, q0\n"
        "EE.ORQ q3, q3, q2\n"
        /* Blue */
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.ANDQ q1, q1, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q1, q1, q0\n"
        "EE.VLDBC.16 q0, %[srgb]\n"
        "EE.ZERO.QACC\n"
        "EE.VMULAS.U16.QACC q0, q6\n"
        "EE.VMULAS.U16.QACC q1, q5\n"
        "EE.VMULAS.U16.QACC q7, q4\n"
        "EE.SRCMB.S16.QACC q2, %[sh8], 0\n"
        "EE.VMULAS.U16.QACC q0, q6\n"
        "EE.VMULAS.U16.QACC q1, q5\n"
        "EE.VMULAS.U16.QACC q7, q4\n"
        "EE.VMULAS.U16.QACC q4, q4\n"
        "EE.SRCMB.S16.QACC q1, %[sh8], 0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q1, q1, q0\n"
        "EE.ORQ q3, q3, q1\n"
        "EE.VST.128.IP q3, %[dst], 16\n"
        "addi %[cptr], %[cptr], -24\n"
        "addi %[srgb], %[srgb], -4\n"
        "1:\n"
        "wsr.sar %[saved_sar]\n"
        : [dst] "+&a"(dst),
          [alpha] "+&a"(alpha),
          [cptr] "+&a"(cptr),
          [srgb] "+&a"(srgb),
          [saved_sar] "=&a"(saved_sar),
          [tmp_sar] "=&a"(tmp_sar),
          [sh8] "=&a"(sh8)
        : [blocks] "a"(blocks)
        : "memory"
    );
}

/* Kernel 3 (byte-swapped): 8-pixel per-pixel alpha RGB565 blend (219-byte loopgtz body).
 * dst MUST be 16-byte aligned, alpha MUST be 8-byte aligned, and blocks > 0. */
static __attribute__((noinline)) void pie_blend_alpha_blocks_swap(
    uint16_t *dst,
    const uint8_t *alpha,
    size_t blocks,
    const uint16_t *srgb
) {
    const uint16_t *cptr = k_pie_const_k3;
    uint32_t saved_sar, tmp_sar, sh8;
    __asm__ volatile (
        "rsr.sar %[saved_sar]\n"
        "movi %[tmp_sar], 11\n"
        "wsr.sar %[tmp_sar]\n"
        "movi %[sh8], 8\n"
        "EE.VLDBC.16.IP q4, %[cptr], 2\n"
        "EE.VLDBC.16.IP q7, %[cptr], 2\n"
        "loopgtz %[blocks], 1f\n"
        "EE.VLD.128.IP q0, %[dst], 0\n"
        "EE.VUNZIP.8 q0, q1\n"
        "EE.VZIP.8 q1, q0\n"
        "EE.VLD.L.64.IP q6, %[alpha], 8\n"
        "EE.ZERO.Q q0\n"
        "EE.VZIP.8 q6, q0\n"
        "EE.VLDBC.16.IP q5, %[cptr], 2\n"
        "EE.VSUBS.S16 q5, q5, q6\n"
        /* Red */
        "EE.VMUL.U16 q3, q1, q4\n"
        "EE.VLDBC.16.IP q2, %[cptr], 2\n"
        "EE.VMUL.U16 q3, q3, q2\n"
        "EE.VLDBC.16.IP q0, %[srgb], 2\n"
        "EE.ZERO.QACC\n"
        "EE.VMULAS.U16.QACC q0, q6\n"
        "EE.VMULAS.U16.QACC q3, q5\n"
        "EE.VMULAS.U16.QACC q7, q4\n"
        "EE.SRCMB.S16.QACC q2, %[sh8], 0\n"
        "EE.VMULAS.U16.QACC q0, q6\n"
        "EE.VMULAS.U16.QACC q3, q5\n"
        "EE.VMULAS.U16.QACC q7, q4\n"
        "EE.VMULAS.U16.QACC q4, q4\n"
        "EE.SRCMB.S16.QACC q3, %[sh8], 0\n"
        "EE.VLDBC.16.IP q2, %[cptr], 2\n"
        "EE.ANDQ q3, q3, q2\n"
        "EE.VLDBC.16.IP q2, %[cptr], 2\n"
        "EE.VMUL.U16 q3, q3, q2\n"
        "EE.VMUL.U16 q3, q3, q2\n"
        /* Green */
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.ANDQ q2, q1, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q2, q2, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q2, q2, q0\n"
        "EE.VLDBC.16 q0, %[srgb]\n"
        "EE.ZERO.QACC\n"
        "EE.VMULAS.U16.QACC q0, q6\n"
        "EE.VMULAS.U16.QACC q2, q5\n"
        "EE.VMULAS.U16.QACC q7, q4\n"
        "EE.SRCMB.S16.QACC q0, %[sh8], 0\n"
        "EE.VLDBC.16.IP q0, %[srgb], 2\n"
        "EE.VMULAS.U16.QACC q0, q6\n"
        "EE.VMULAS.U16.QACC q2, q5\n"
        "EE.VMULAS.U16.QACC q7, q4\n"
        "EE.VMULAS.U16.QACC q4, q4\n"
        "EE.SRCMB.S16.QACC q2, %[sh8], 0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.ANDQ q2, q2, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q2, q2, q0\n"
        "EE.ORQ q3, q3, q2\n"
        /* Blue */
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.ANDQ q1, q1, q0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q1, q1, q0\n"
        "EE.VLDBC.16 q0, %[srgb]\n"
        "EE.ZERO.QACC\n"
        "EE.VMULAS.U16.QACC q0, q6\n"
        "EE.VMULAS.U16.QACC q1, q5\n"
        "EE.VMULAS.U16.QACC q7, q4\n"
        "EE.SRCMB.S16.QACC q2, %[sh8], 0\n"
        "EE.VMULAS.U16.QACC q0, q6\n"
        "EE.VMULAS.U16.QACC q1, q5\n"
        "EE.VMULAS.U16.QACC q7, q4\n"
        "EE.VMULAS.U16.QACC q4, q4\n"
        "EE.SRCMB.S16.QACC q1, %[sh8], 0\n"
        "EE.VLDBC.16.IP q0, %[cptr], 2\n"
        "EE.VMUL.U16 q1, q1, q0\n"
        "EE.ORQ q3, q3, q1\n"
        "EE.VUNZIP.8 q3, q1\n"
        "EE.VZIP.8 q1, q3\n"
        "EE.VST.128.IP q1, %[dst], 16\n"
        "addi %[cptr], %[cptr], -24\n"
        "addi %[srgb], %[srgb], -4\n"
        "1:\n"
        "wsr.sar %[saved_sar]\n"
        : [dst] "+&a"(dst),
          [alpha] "+&a"(alpha),
          [cptr] "+&a"(cptr),
          [srgb] "+&a"(srgb),
          [saved_sar] "=&a"(saved_sar),
          [tmp_sar] "=&a"(tmp_sar),
          [sh8] "=&a"(sh8)
        : [blocks] "a"(blocks)
        : "memory"
    );
}

#endif /* defined(__XTENSA__) && defined(CONFIG_IDF_TARGET_ESP32S3) */

void svg_pie_fill_u16(uint16_t *dst, size_t count, uint16_t val) {
    if (!dst || count == 0u) return;

#if defined(__XTENSA__) && defined(CONFIG_IDF_TARGET_ESP32S3)
    while (count > 0u && (((uintptr_t)dst) & 15u) != 0u) {
        *dst++ = val;
        count--;
    }
    size_t blocks = count >> 3;
    if (blocks > 0u) {
        pie_fill_u16_blocks(dst, blocks, val);
        dst += blocks << 3;
        count &= 7u;
    }
#endif

    while (count > 0u && (((uintptr_t)dst) & 7u) != 0u) {
        *dst++ = val;
        count--;
    }
    if (count >= 4u) {
        uint32_t v32 = ((uint32_t)val << 16) | (uint32_t)val;
        uint64_t v64 = ((uint64_t)v32 << 32) | (uint64_t)v32;
        while (count >= 4u) {
            memcpy(dst, &v64, sizeof(v64));
            dst += 4;
            count -= 4u;
        }
    }
    while (count > 0u) {
        *dst++ = val;
        count--;
    }
}

void svg_pie_blend_const_rgb565(uint16_t *dst, size_t count, uint32_t src_rgba, bool swap) {
    if (!dst || count == 0u) return;

    uint32_t sa = src_rgba & 0xFFu;
    if (sa == 0u) return;
    if (sa == 255u) {
        svg_pie_fill_u16(dst, count, pie_encode_pixel(pie_rgba_to_rgb565(src_rgba), swap));
        return;
    }

    uint32_t sr = (src_rgba >> 24) & 0xFFu;
    uint32_t sg = (src_rgba >> 16) & 0xFFu;
    uint32_t sb = (src_rgba >> 8)  & 0xFFu;

#if defined(__XTENSA__) && defined(CONFIG_IDF_TARGET_ESP32S3)
    while (count > 0u && (((uintptr_t)dst) & 15u) != 0u) {
        *dst = pie_blend_pixel_scalar(*dst, sr, sg, sb, sa, swap);
        dst++;
        count--;
    }
    size_t blocks = count >> 3;
    if (blocks > 0u) {
        uint16_t params[3];
        params[0] = (uint16_t)(sr * sa + 127u);
        params[1] = (uint16_t)(sg * sa + 127u);
        params[2] = (uint16_t)(sb * sa + 127u);
        uint16_t inv_a = (uint16_t)(255u - sa);
        if (swap) {
            pie_blend_const_blocks_swap(dst, blocks, params, inv_a);
        } else {
            pie_blend_const_blocks_native(dst, blocks, params, inv_a);
        }
        dst += blocks << 3;
        count &= 7u;
    }
#endif

    uint32_t sr_a = sr * sa + 127u;
    uint32_t sg_a = sg * sa + 127u;
    uint32_t sb_a = sb * sa + 127u;
    uint32_t inv_a_u32 = 255u - sa;
    if (!swap) {
        for (size_t i = 0u; i < count; ++i) {
            dst[i] = pie_blend_native_precomp(dst[i], sr_a, sg_a, sb_a, inv_a_u32);
        }
    } else {
        for (size_t i = 0u; i < count; ++i) {
            dst[i] = pie_bswap16(pie_blend_native_precomp(pie_bswap16(dst[i]), sr_a, sg_a, sb_a, inv_a_u32));
        }
    }
}

void svg_pie_blend_alpha_rgb565(
    uint16_t *dst,
    const uint8_t *alpha,
    size_t count,
    uint32_t src_rgb,
    bool swap
) {
    if (!dst || !alpha || count == 0u) return;

    uint32_t sr = (src_rgb >> 24) & 0xFFu;
    uint32_t sg = (src_rgb >> 16) & 0xFFu;
    uint32_t sb = (src_rgb >> 8)  & 0xFFu;

#if defined(__XTENSA__) && defined(CONFIG_IDF_TARGET_ESP32S3)
    while (count > 0u && (((uintptr_t)dst) & 15u) != 0u) {
        uint32_t sa = *alpha++;
        if (sa != 0u) {
            *dst = pie_blend_pixel_scalar(*dst, sr, sg, sb, sa, swap);
        }
        dst++;
        count--;
    }
    size_t blocks = count >> 3;
    if (blocks > 0u) {
        uint16_t srgb[3];
        srgb[0] = (uint16_t)sr;
        srgb[1] = (uint16_t)sg;
        srgb[2] = (uint16_t)sb;
        if ((((uintptr_t)alpha) & 7u) == 0u) {
            if (swap) {
                pie_blend_alpha_blocks_swap(dst, alpha, blocks, srgb);
            } else {
                pie_blend_alpha_blocks_native(dst, alpha, blocks, srgb);
            }
            dst += blocks << 3;
            alpha += blocks << 3;
        } else {
            /* EE.VLD.L.64.IP requires 8-byte alignment: stage in 64-byte aligned stack chunks. */
            uint8_t SVG_PIE_ALIGN16 abuf[64];
            size_t rem_blocks = blocks;
            while (rem_blocks > 0u) {
                size_t chunk_blocks = (rem_blocks > 8u) ? 8u : rem_blocks;
                size_t chunk_px = chunk_blocks << 3;
                memcpy(abuf, alpha, chunk_px);
                if (swap) {
                    pie_blend_alpha_blocks_swap(dst, abuf, chunk_blocks, srgb);
                } else {
                    pie_blend_alpha_blocks_native(dst, abuf, chunk_blocks, srgb);
                }
                dst += chunk_px;
                alpha += chunk_px;
                rem_blocks -= chunk_blocks;
            }
        }
        count &= 7u;
    }
#endif

    uint16_t solid = pie_encode_pixel(
        (uint16_t)(((sr & 0xF8u) << 8) | ((sg & 0xFCu) << 3) | (sb >> 3)), swap);
    if (!swap) {
        for (size_t i = 0u; i < count; ++i) {
            uint32_t sa = alpha[i];
            if (sa == 0u) continue;
            if (sa == 255u) {
                dst[i] = solid;
            } else {
                dst[i] = pie_blend_native_precomp(dst[i], sr * sa + 127u, sg * sa + 127u, sb * sa + 127u, 255u - sa);
            }
        }
    } else {
        for (size_t i = 0u; i < count; ++i) {
            uint32_t sa = alpha[i];
            if (sa == 0u) continue;
            if (sa == 255u) {
                dst[i] = solid;
            } else {
                dst[i] = pie_bswap16(pie_blend_native_precomp(
                    pie_bswap16(dst[i]), sr * sa + 127u, sg * sa + 127u, sb * sa + 127u, 255u - sa));
            }
        }
    }
}
