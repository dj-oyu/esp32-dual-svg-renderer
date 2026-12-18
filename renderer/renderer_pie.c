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


/* ---- ディザつきの混色 ---- */

#define R8(x) { x, x, x, x, x, x, x, x }
#define TR(a) ((a) * 32 + 16)
#define TG(a) ((a) / 2)
#define TB(a) ((a) * 2 + 1)
#define T8(f, a, b, c, d, e, g, h, i) { f(a), f(b), f(c), f(d), f(e), f(g), f(h), f(i) }

/* アセンブラが読む順に並べる */
typedef struct {
    uint16_t w0[8], w1[8];                                      /* 両端の重み (合わせて 128) */
    uint16_t mr[8], tr[8], tg[8], mg[8], mb[8], up[8], tb[8], one[8];
    uint16_t otr[8], omr[8], otg[8], omg[8], otb[8], oone[8];   /* 下地を読まないとき */
} mix_row_t;

#define W0 { 128, 112, 96, 80, 64, 48, 32, 16 }
#define W1 { 0, 16, 32, 48, 64, 80, 96, 112 }
#define ROW(...) { W0, W1, \
    R8(0xF800), T8(TR, __VA_ARGS__), T8(TG, __VA_ARGS__), R8(0x07E0), R8(0x001F), R8(16384), T8(TB, __VA_ARGS__), R8(1), \
    T8(TR, __VA_ARGS__), R8(0xF800), T8(TG, __VA_ARGS__), R8(0x07E0), T8(TB, __VA_ARGS__), R8(1) }

static const mix_row_t SVG_PIE_ALIGN16 k_mix_rows[8] = {
    ROW( 0, 32,  8, 40,  2, 34, 10, 42),
    ROW(48, 16, 56, 24, 50, 18, 58, 26),
    ROW(12, 44,  4, 36, 14, 46,  6, 38),
    ROW(60, 28, 52, 20, 62, 30, 54, 22),
    ROW( 3, 35, 11, 43,  1, 33,  9, 41),
    ROW(51, 19, 59, 27, 49, 17, 57, 25),
    ROW(15, 47,  7, 39, 13, 45,  5, 37),
    ROW(63, 31, 55, 23, 61, 29, 53, 21),
};

#undef ROW
#define ROW(...) { T8(TR, __VA_ARGS__), T8(TG, __VA_ARGS__), T8(TB, __VA_ARGS__) }

static const svg_dither_row_t SVG_PIE_ALIGN16 k_dither_rows[9] = {
    ROW( 0, 32,  8, 40,  2, 34, 10, 42),
    ROW(48, 16, 56, 24, 50, 18, 58, 26),
    ROW(12, 44,  4, 36, 14, 46,  6, 38),
    ROW(60, 28, 52, 20, 62, 30, 54, 22),
    ROW( 3, 35, 11, 43,  1, 33,  9, 41),
    ROW(51, 19, 59, 27, 49, 17, 57, 25),
    ROW(15, 47,  7, 39, 13, 45,  5, 37),
    ROW(63, 31, 55, 23, 61, 29, 53, 21),
    { R8(1024), R8(16), R8(64) },
};

#undef ROW

const svg_dither_row_t *svg_pie_dither_row(uint32_t y, bool dither) {
    return &k_dither_rows[dither ? (y & 7u) : 8u];
}

static inline uint16_t mix_565(uint32_t d, uint32_t k, uint32_t r, uint32_t g, uint32_t b) {
    r += ((d & 0xF800u) * k) >> 7;
    g += ((d & 0x07E0u) * k) >> 7;
    b += (d & 0x001Fu) * k;
    return (uint16_t)((r & 0xF800u) | (g & 0x07E0u) | (b >> 7));
}

uint16_t svg_pie_mix_pixel(uint16_t d, const svg_mix_t mix, uint32_t x, uint32_t y) {
    const mix_row_t *t = &k_mix_rows[y & 7u];
    x &= 7u;
    return mix_565(d, mix[0], (uint32_t)mix[1] + t->tr[x], (uint32_t)mix[2] + t->tg[x], (uint32_t)mix[3] + t->tb[x]);
}

void svg_pie_mix_line_c(uint16_t *dst, size_t blocks, const uint16_t *const *ends, uint32_t y, bool opaque) {
    const mix_row_t *t = &k_mix_rows[y & 7u];
    for (; blocks > 0u; --blocks, ++ends, dst += 8) {
        const uint16_t *a = ends[0], *b = ends[1];
        for (uint32_t i = 0u; i < 8u; ++i) {
            uint32_t v[4];
            for (uint32_t c = opaque ? 1u : 0u; c < 4u; ++c) {
                v[c] = (((uint32_t)a[c] * t->w0[i]) >> 7) + (((uint32_t)b[c] * t->w1[i]) >> 7);
            }
            dst[i] = mix_565(opaque ? 0u : dst[i], opaque ? 0u : v[0], v[1] + t->tr[i], v[2] + t->tg[i], v[3] + t->tb[i]);
        }
    }
}

void svg_pie_mix_flat_set(svg_mix_flat_t *f, const svg_mix_t mix, uint32_t y, bool dither) {
    const mix_row_t *t = &k_mix_rows[y & 7u];
    for (uint32_t i = 0u; i < 8u; ++i) {
        f->v[0][i] = mix[0];
        f->v[1][i] = (uint16_t)(mix[0] << 7);
        f->v[2][i] = 0xF800u;
        f->v[3][i] = (uint16_t)(mix[1] + (dither ? t->tr[i] : 1024u));
        f->v[4][i] = (uint16_t)(mix[2] + (dither ? t->tg[i] : 16u));
        f->v[5][i] = 0x07E0u;
        f->v[6][i] = 0x001Fu;
        f->v[7][i] = (uint16_t)(mix[3] + (dither ? t->tb[i] : 64u));
        f->v[8][i] = 1u;
    }
}

void svg_pie_mix_flat_c(uint16_t *dst, size_t blocks, const svg_mix_flat_t *f) {
    for (; blocks > 0u; --blocks, dst += 8) {
        for (uint32_t i = 0u; i < 8u; ++i) dst[i] = mix_565(dst[i], f->v[0][i], f->v[3][i], f->v[4][i], f->v[7][i]);
    }
}

#if defined(SVG_PIE_P4)

/* 積は 2 命令あとから使える。間に別の色の計算を挟んで待ちをなくしてある。
 * PIE の命令が使える整数レジスタは a0-a5 と s0-s1 だけ。SAR は 7 に固定する。 */
__asm__(
    ".section .text.svg_p4_mix, \"ax\"\n"
    ".align 4\n"
    /* a0 dst, a1 blocks, a2 ends, a3 &row */
    "svg_p4_mix_line:\n"
    "    li a4, 7\n"
    "    esp.movx.w.sar a4\n"
    "    esp.vld.128.ip q6, a3, 16\n"
    "    esp.vld.128.ip q7, a3, 16\n"
    "    lw a4, 0(a2)\n"
    "    esp.lp.setup 0, a1, 1f\n"
    "    lw a5, 4(a2)\n"
    "    esp.vld.128.ip q0, a0, 0\n"
    "    esp.vldbc.16.ip q1, a4, 2\n"
    "    esp.vldbc.16.ip q2, a5, 2\n"
    "    esp.vldbc.16.ip q3, a4, 2\n"
    "    esp.vmul.u16 q1, q1, q6\n"
    "    esp.vmul.u16.ld.incp q5, a3, q2, q2, q7\n"   /* q5 = F800 */
    "    esp.vldbc.16.ip q4, a5, 2\n"
    "    esp.vmul.u16 q3, q3, q6\n"
    "    esp.vadd.u16 q1, q1, q2\n"                   /* q1 = 下地の割合 */
    "    esp.andq q2, q0, q5\n"
    "    esp.vmul.u16 q4, q4, q7\n"
    "    esp.vmul.u16 q2, q2, q1\n"
    "    addi a2, a2, 4\n"
    "    esp.vadd.u16.ld.incp q4, a3, q3, q3, q4\n"   /* q4 = tr */
    "    esp.vadd.u16 q2, q2, q3\n"
    "    esp.vldbc.16.ip q3, a5, 2\n"
    "    esp.vadd.u16 q2, q2, q4\n"
    "    esp.andq q5, q2, q5\n"                       /* q5 = 赤 */
    "    esp.vldbc.16.ip q2, a4, 2\n"
    "    esp.vmul.u16 q3, q3, q7\n"
    "    esp.vld.128.ip q4, a3, 16\n"                 /* q4 = tg */
    "    esp.vmul.u16 q2, q2, q6\n"
    "    esp.vadd.u16.ld.incp q4, a3, q3, q3, q4\n"   /* q4 = 07E0 */
    "    esp.vadd.u16 q2, q2, q3\n"
    "    esp.andq q3, q0, q4\n"
    "    esp.vmul.u16 q3, q3, q1\n"
    "    nop\n"
    "    esp.vadd.u16 q2, q2, q3\n"
    "    esp.vldbc.16.ip q3, a5, -6\n"
    "    esp.andq q2, q2, q4\n"
    "    esp.orq q5, q5, q2\n"                        /* q5 |= 緑 */
    "    esp.vldbc.16.ip q2, a4, 2\n"
    "    esp.vmul.u16.ld.incp q4, a3, q3, q3, q7\n"   /* q4 = 001F */
    "    esp.vmul.u16 q2, q2, q6\n"
    "    esp.andq q0, q0, q4\n"
    "    esp.vadd.u16.ld.incp q4, a3, q2, q2, q3\n"   /* q4 = 16384 */
    "    mv a4, a5\n"
    "    esp.vmul.u16.ld.incp q4, a3, q0, q0, q4\n"   /* q4 = tb */
    "    nop\n"
    "    esp.vadd.u16.ld.incp q4, a3, q2, q2, q4\n"   /* q4 = 1 */
    "    esp.vmul.u16 q0, q0, q1\n"
    "    addi a3, a3, -128\n"
    "    esp.vadd.u16 q2, q2, q0\n"
    "    esp.vmul.u16 q2, q2, q4\n"
    "    nop\n"
    "    esp.orq q5, q5, q2\n"
    "1:  esp.vst.128.ip q5, a0, 16\n"
    "    ret\n"
    ".align 4\n"
    /* 同じ引数。下地を読まない */
    "svg_p4_mix_line_opaque:\n"
    "    li a4, 7\n"
    "    esp.movx.w.sar a4\n"
    "    esp.vld.128.ip q6, a3, 16\n"
    "    esp.vld.128.ip q7, a3, 16\n"
    "    addi a3, a3, 128\n"
    "    lw a4, 0(a2)\n"
    "    addi a4, a4, 2\n"
    "    esp.lp.setup 0, a1, 1f\n"
    "    lw a5, 4(a2)\n"
    "    addi a2, a2, 4\n"
    "    addi a5, a5, 2\n"
    "    esp.vldbc.16.ip q0, a4, 2\n"
    "    esp.vldbc.16.ip q1, a5, 2\n"
    "    esp.vldbc.16.ip q2, a4, 2\n"
    "    esp.vldbc.16.ip q3, a5, 2\n"
    "    esp.vmul.u16.ld.incp q4, a3, q0, q0, q6\n"   /* q4 = tr */
    "    esp.vmul.u16.ld.incp q5, a3, q1, q1, q7\n"   /* q5 = F800 */
    "    esp.vmul.u16 q2, q2, q6\n"
    "    esp.vmul.u16 q3, q3, q7\n"
    "    esp.vadd.u16 q0, q0, q1\n"
    "    esp.vadd.u16 q0, q0, q4\n"
    "    esp.vadd.u16.ld.incp q4, a3, q2, q2, q3\n"   /* q4 = tg */
    "    esp.andq q0, q0, q5\n"
    "    esp.vldbc.16.ip q1, a4, 2\n"
    "    esp.vadd.u16.ld.incp q5, a3, q2, q2, q4\n"   /* q5 = 07E0 */
    "    esp.vldbc.16.ip q3, a5, -4\n"
    "    esp.vmul.u16.ld.incp q4, a3, q1, q1, q6\n"   /* q4 = tb */
    "    esp.andq q2, q2, q5\n"
    "    esp.vmul.u16 q3, q3, q7\n"
    "    esp.vadd.u16.ld.incp q5, a3, q1, q1, q4\n"   /* q5 = 1 */
    "    esp.orq q0, q0, q2\n"
    "    esp.vadd.u16 q1, q1, q3\n"
    "    esp.vmul.u16 q1, q1, q5\n"
    "    mv a4, a5\n"
    "    addi a3, a3, -96\n"
    "    esp.orq q0, q0, q1\n"
    "1:  esp.vst.128.ip q0, a0, 16\n"
    "    ret\n"
    ".align 4\n"
    /* a0 dst, a1 blocks, a2 svg_mix_flat_t */
    "svg_p4_mix_flat:\n"
    "    li a4, 7\n"
    "    esp.movx.w.sar a4\n"
    "    esp.vld.128.ip q6, a2, 16\n"
    "    esp.vld.128.ip q7, a2, 16\n"
    "    esp.lp.setup 0, a1, 1f\n"
    "    esp.vld.128.ip q0, a0, 0\n"
    "    esp.vld.128.ip q1, a2, 16\n"                 /* q1 = F800 */
    "    esp.vld.128.ip q4, a2, 16\n"                 /* q4 = 赤 */
    "    esp.andq q2, q0, q1\n"
    "    esp.vmul.u16 q2, q2, q6\n"
    "    esp.vld.128.ip q5, a2, 16\n"                 /* q5 = 緑 */
    "    esp.vadd.u16.ld.incp q3, a2, q2, q2, q4\n"   /* q3 = 07E0 */
    "    esp.andq q2, q2, q1\n"
    "    esp.andq q4, q0, q3\n"
    "    esp.vmul.u16.ld.incp q1, a2, q4, q4, q6\n"   /* q1 = 001F */
    "    nop\n"
    "    esp.vadd.u16.ld.incp q5, a2, q4, q4, q5\n"   /* q5 = 青 */
    "    esp.andq q0, q0, q1\n"
    "    esp.vmul.u16.ld.incp q1, a2, q0, q0, q7\n"   /* q1 = 1 */
    "    esp.andq q4, q4, q3\n"
    "    esp.vadd.u16 q0, q0, q5\n"
    "    esp.vmul.u16 q0, q0, q1\n"
    "    esp.orq q2, q2, q4\n"
    "    addi a2, a2, -112\n"
    "    esp.orq q2, q2, q0\n"
    "1:  esp.vst.128.ip q2, a0, 16\n"
    "    ret\n"
    ".align 4\n"
    /* a0 dst, a1 blocks, a2 &color */
    "svg_p4_fill:\n"
    "    esp.vldbc.16.ip q0, a2, 0\n"
    "    esp.lp.setup 0, a1, 1f\n"
    "    nop\n"
    "1:  esp.vst.128.ip q0, a0, 16\n"
    "    ret\n"
    ".align 4\n"
    /* a0 dst, a1 blocks, a2 濃さ (8 バイト境界), a3 k_cover_consts, a4 色 3 つ (それぞれ << 8)。
     * SAR は 8。積 >> 8 はどれも 16 bit に収まり、C の式と同じ値になる (PC ですべての入力を比べてある) */
    "svg_p4_blend_cover:\n"
    "    li a5, 8\n"
    "    esp.movx.w.sar a5\n"
    "    esp.vldbc.16.ip q7, a3, 2\n"            /* q7 = 1 */
    "    esp.lp.setup 0, a1, 1f\n"
    "    esp.zero.q q4\n"
    "    esp.vld.l.64.ip q1, a2, 8\n"
    "    esp.vld.128.ip q0, a0, 0\n"
    "    esp.vzip.8 q1, q4\n"                    /* q1 = 濃さ */
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 255 */
    "    esp.xorq q2, q1, q5\n"                  /* q2 = 255 - 濃さ */
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 4096 */
    "    esp.vmul.u16 q3, q2, q5\n"              /* q3 = q2 * 16 */
    "    esp.vmul.u16 q4, q0, q7\n"              /* 赤 */
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 00F8 */
    "    esp.andq q4, q4, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 4212 */
    "    esp.vmul.u16 q4, q4, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* FFF0 */
    "    esp.andq q4, q4, q5\n"                  /* 8 bit の赤 * 16 */
    "    esp.vldbc.16.ip q5, a4, 2\n"            /* 色の赤 << 8 */
    "    esp.vmul.u16 q4, q4, q3\n"
    "    esp.vmul.u16 q5, q1, q5\n"
    "    esp.vldbc.16.ip q6, a3, 2\n"            /* 127 */
    "    esp.vadd.u16 q4, q4, q6\n"
    "    esp.vadd.u16 q4, q4, q5\n"
    "    esp.vmul.u16 q5, q4, q7\n"              /* 255 で割る: (x + (x >> 8) + 1) >> 8 */
    "    esp.vadd.u16 q4, q4, q7\n"
    "    esp.vadd.u16 q4, q4, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* F800 */
    "    esp.andq q6, q4, q5\n"                  /* q6 = 赤 */
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 07E0。緑 */
    "    esp.andq q4, q0, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 8290 */
    "    esp.vmul.u16 q4, q4, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* FF00 */
    "    esp.andq q4, q4, q5\n"                  /* 8 bit の緑 * 256 */
    "    esp.vldbc.16.ip q5, a4, 2\n"            /* 色の緑 << 8 */
    "    esp.vmul.u16 q4, q4, q2\n"
    "    esp.vmul.u16 q5, q1, q5\n"
    "    esp.vldbc.16.ip q0, a3, 2\n"            /* 127 */
    "    esp.vadd.u16 q4, q4, q0\n"
    "    esp.vadd.u16 q4, q4, q5\n"
    "    esp.vmul.u16 q5, q4, q7\n"
    "    esp.vadd.u16 q4, q4, q7\n"
    "    esp.vadd.u16 q4, q4, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* FC00 */
    "    esp.andq q4, q4, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 8 */
    "    esp.vmul.u16 q4, q4, q5\n"
    "    esp.vld.128.ip q0, a0, 0\n"             /* 青。下地をもう一度読む */
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 001F */
    "    esp.andq q0, q0, q5\n"
    "    esp.orq q6, q6, q4\n"                   /* q6 |= 緑 */
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 33694 */
    "    esp.vmul.u16 q0, q0, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* FFF0 */
    "    esp.andq q0, q0, q5\n"                  /* 8 bit の青 * 16 */
    "    esp.vldbc.16.ip q5, a4, -4\n"           /* 色の青 << 8 */
    "    esp.vmul.u16 q0, q0, q3\n"
    "    esp.vmul.u16 q5, q1, q5\n"
    "    esp.vldbc.16.ip q4, a3, 2\n"            /* 127 */
    "    esp.vadd.u16 q0, q0, q4\n"
    "    esp.vadd.u16 q0, q0, q5\n"
    "    esp.vmul.u16 q5, q0, q7\n"
    "    esp.vadd.u16 q0, q0, q7\n"
    "    esp.vadd.u16 q0, q0, q5\n"
    "    esp.vldbc.16.ip q5, a3, -34\n"          /* 32 */
    "    esp.vmul.u16 q0, q0, q7\n"
    "    nop\n"
    "    esp.vmul.u16 q0, q0, q5\n"
    "    nop\n"
    "    esp.orq q6, q6, q0\n"
    "1:  esp.vst.128.ip q6, a0, 16\n"
    "    ret\n"
    ".align 4\n"
    /* 同じ引数。濃さに倍率を掛けてから混ぜる: div255(濃さ * 倍率 + 127)。a4 の 2 つ前に 倍率 << 8 と 127 を置く */
    "svg_p4_blend_cover_scaled:\n"
    "    li a5, 8\n"
    "    esp.movx.w.sar a5\n"
    "    esp.vldbc.16.ip q7, a3, 2\n"            /* q7 = 1 */
    "    esp.lp.setup 0, a1, 1f\n"
    "    esp.zero.q q4\n"
    "    esp.vld.l.64.ip q1, a2, 8\n"
    "    esp.vld.128.ip q0, a0, 0\n"
    "    esp.vzip.8 q1, q4\n"
    "    addi a4, a4, -4\n"
    "    esp.vldbc.16.ip q5, a4, 2\n"        /* 倍率 << 8 */
    "    esp.vmul.u16 q1, q1, q5\n"
    "    esp.vldbc.16.ip q5, a4, 2\n"        /* 127 */
    "    esp.vadd.u16 q1, q1, q5\n"
    "    esp.vmul.u16 q5, q1, q7\n"          /* 255 で割る */
    "    esp.vadd.u16 q1, q1, q7\n"
    "    esp.vadd.u16 q1, q1, q5\n"
    "    esp.vmul.u16 q1, q1, q7\n"          /* q1 = 濃さ * 倍率 / 255 */
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 255 */
    "    esp.xorq q2, q1, q5\n"                  /* q2 = 255 - 濃さ */
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 4096 */
    "    esp.vmul.u16 q3, q2, q5\n"              /* q3 = q2 * 16 */
    "    esp.vmul.u16 q4, q0, q7\n"              /* 赤 */
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 00F8 */
    "    esp.andq q4, q4, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 4212 */
    "    esp.vmul.u16 q4, q4, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* FFF0 */
    "    esp.andq q4, q4, q5\n"                  /* 8 bit の赤 * 16 */
    "    esp.vldbc.16.ip q5, a4, 2\n"            /* 色の赤 << 8 */
    "    esp.vmul.u16 q4, q4, q3\n"
    "    esp.vmul.u16 q5, q1, q5\n"
    "    esp.vldbc.16.ip q6, a3, 2\n"            /* 127 */
    "    esp.vadd.u16 q4, q4, q6\n"
    "    esp.vadd.u16 q4, q4, q5\n"
    "    esp.vmul.u16 q5, q4, q7\n"              /* 255 で割る: (x + (x >> 8) + 1) >> 8 */
    "    esp.vadd.u16 q4, q4, q7\n"
    "    esp.vadd.u16 q4, q4, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* F800 */
    "    esp.andq q6, q4, q5\n"                  /* q6 = 赤 */
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 07E0。緑 */
    "    esp.andq q4, q0, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 8290 */
    "    esp.vmul.u16 q4, q4, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* FF00 */
    "    esp.andq q4, q4, q5\n"                  /* 8 bit の緑 * 256 */
    "    esp.vldbc.16.ip q5, a4, 2\n"            /* 色の緑 << 8 */
    "    esp.vmul.u16 q4, q4, q2\n"
    "    esp.vmul.u16 q5, q1, q5\n"
    "    esp.vldbc.16.ip q0, a3, 2\n"            /* 127 */
    "    esp.vadd.u16 q4, q4, q0\n"
    "    esp.vadd.u16 q4, q4, q5\n"
    "    esp.vmul.u16 q5, q4, q7\n"
    "    esp.vadd.u16 q4, q4, q7\n"
    "    esp.vadd.u16 q4, q4, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* FC00 */
    "    esp.andq q4, q4, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 8 */
    "    esp.vmul.u16 q4, q4, q5\n"
    "    esp.vld.128.ip q0, a0, 0\n"             /* 青。下地をもう一度読む */
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 001F */
    "    esp.andq q0, q0, q5\n"
    "    esp.orq q6, q6, q4\n"                   /* q6 |= 緑 */
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* 33694 */
    "    esp.vmul.u16 q0, q0, q5\n"
    "    esp.vldbc.16.ip q5, a3, 2\n"            /* FFF0 */
    "    esp.andq q0, q0, q5\n"                  /* 8 bit の青 * 16 */
    "    esp.vldbc.16.ip q5, a4, -4\n"           /* 色の青 << 8 */
    "    esp.vmul.u16 q0, q0, q3\n"
    "    esp.vmul.u16 q5, q1, q5\n"
    "    esp.vldbc.16.ip q4, a3, 2\n"            /* 127 */
    "    esp.vadd.u16 q0, q0, q4\n"
    "    esp.vadd.u16 q0, q0, q5\n"
    "    esp.vmul.u16 q5, q0, q7\n"
    "    esp.vadd.u16 q0, q0, q7\n"
    "    esp.vadd.u16 q0, q0, q5\n"
    "    esp.vldbc.16.ip q5, a3, -34\n"          /* 32 */
    "    esp.vmul.u16 q0, q0, q7\n"
    "    nop\n"
    "    esp.vmul.u16 q0, q0, q5\n"
    "    nop\n"
    "    esp.orq q6, q6, q0\n"
    "1:  esp.vst.128.ip q6, a0, 16\n"
    "    ret\n"
    ".previous\n"
);

/* svg_p4_blend_cover が読む順。最初の 1 は 1 回だけ */
static const uint16_t k_cover_consts[19] = {
    1u, 255u, 4096u, 0x00F8u, 4212u, 0xFFF0u, 127u, 0xF800u,
    0x07E0u, 8290u, 0xFF00u, 127u, 0xFC00u, 8u,
    0x001Fu, 33694u, 0xFFF0u, 127u, 32u,
};

extern void svg_p4_mix_line(uint16_t *dst, size_t blocks, const uint16_t *const *ends, const void *row);
extern void svg_p4_mix_line_opaque(uint16_t *dst, size_t blocks, const uint16_t *const *ends, const void *row);
extern void svg_p4_mix_flat(uint16_t *dst, size_t blocks, const void *f);
extern void svg_p4_fill(uint16_t *dst, size_t blocks, const uint16_t *color);
extern void svg_p4_blend_cover(uint16_t *dst, size_t blocks, const uint8_t *alpha, const uint16_t *consts, const uint16_t *color);
extern void svg_p4_blend_cover_scaled(uint16_t *dst, size_t blocks, const uint8_t *alpha, const uint16_t *consts, const uint16_t *color);
#endif

void svg_pie_mix_line(uint16_t *dst, size_t blocks, const uint16_t *const *ends, uint32_t y, bool opaque) {
    if (blocks == 0u) return;
#if defined(SVG_PIE_P4)
    if (((uintptr_t)dst & 15u) == 0u) {
        (opaque ? svg_p4_mix_line_opaque : svg_p4_mix_line)(dst, blocks, ends, &k_mix_rows[y & 7u]);
        return;
    }
#endif
    svg_pie_mix_line_c(dst, blocks, ends, y, opaque);
}

void svg_pie_mix_flat(uint16_t *row, int32_t x0, int32_t x1, const svg_mix_flat_t *f) {
    for (; x0 < x1 && (x0 & 7) != 0; ++x0) {
        const int32_t i = x0 & 7;
        row[x0] = mix_565(row[x0], f->v[0][i], f->v[3][i], f->v[4][i], f->v[7][i]);
    }
    const size_t blocks = (x1 > x0) ? (size_t)(x1 - x0) >> 3 : 0u;
    if (blocks > 0u) {
#if defined(SVG_PIE_P4)
        if (((uintptr_t)(row + x0) & 15u) == 0u) svg_p4_mix_flat(row + x0, blocks, f);
        else
#endif
            svg_pie_mix_flat_c(row + x0, blocks, f);
        x0 += (int32_t)(blocks << 3);
    }
    for (; x0 < x1; ++x0) {
        const int32_t i = x0 & 7;
        row[x0] = mix_565(row[x0], f->v[0][i], f->v[3][i], f->v[4][i], f->v[7][i]);
    }
}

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

#if defined(SVG_PIE_P4)
    if (count >= 24u) {
        for (; ((uintptr_t)dst & 15u) != 0u; --count) *dst++ = val;
        svg_p4_fill(dst, count >> 3, &val);
        dst += count & ~(size_t)7u;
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

#if defined(SVG_PIE_P4)
/* 8 画素ずつ混ぜる。dst が 16 バイト境界に来たところで、濃さも 8 バイト境界にあるときだけ。
 * 済ませた画素数を返す (初めから。境界より前の画素も済ませてある)。残りは 7 画素まで */
static size_t p4_blend_cover(uint16_t *dst, const uint8_t *alpha, size_t count, uint32_t src_rgb, uint32_t scale, bool swap) {
    if (swap || count < 8u || ((uintptr_t)dst & 1u) != 0u) return 0u;
    const size_t head = ((0u - (uintptr_t)dst) & 15u) >> 1;
    if (count < head + 8u || ((uintptr_t)(alpha + head) & 7u) != 0u) return 0u;
    const size_t blocks = (count - head) >> 3;
    const uint16_t color[5] = {
        (uint16_t)(scale << 8), 127u,
        (uint16_t)((src_rgb >> 16) & 0xFF00u), (uint16_t)((src_rgb >> 8) & 0xFF00u), (uint16_t)(src_rgb & 0xFF00u),
    };
    (scale >= 255u ? svg_p4_blend_cover : svg_p4_blend_cover_scaled)(dst + head, blocks, alpha + head, k_cover_consts, color + 2);
    if (head > 0u) svg_pie_blend_cover_rgb565(dst, alpha, head, src_rgb, scale, false);
    return head + (blocks << 3);
}
#endif

void svg_pie_blend_cover_rgb565(uint16_t *dst, const uint8_t *alpha, size_t count, uint32_t src_rgb, uint32_t scale, bool swap) {
    if (scale >= 255u) {
        svg_pie_blend_alpha_rgb565(dst, alpha, count, src_rgb, swap);
        return;
    }
    if (!dst || !alpha) return;
#if defined(SVG_PIE_P4)
    {
        const size_t done = p4_blend_cover(dst, alpha, count, src_rgb, scale, swap);
        dst += done;
        alpha += done;
        count -= done;
    }
#endif
    while (count > 0u) {
        uint8_t scaled[64];
        const size_t n = (count < sizeof(scaled)) ? count : sizeof(scaled);
        for (size_t i = 0u; i < n; ++i) {
            const uint32_t x = scale * (uint32_t)alpha[i] + 127u;
            scaled[i] = (uint8_t)(((x >> 8) + x + 1u) >> 8);
        }
        svg_pie_blend_alpha_rgb565(dst, scaled, n, src_rgb, swap);
        dst += n;
        alpha += n;
        count -= n;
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

#if defined(SVG_PIE_P4)
    {
        const size_t done = p4_blend_cover(dst, alpha, count, src_rgb, 255u, swap);
        dst += done;
        alpha += done;
        count -= done;
    }
#endif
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
