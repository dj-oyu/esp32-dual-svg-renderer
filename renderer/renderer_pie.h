#ifndef ESP32_SVG_RENDERER_PIE_H
#define ESP32_SVG_RENDERER_PIE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__GNUC__) || defined(__clang__)
#define SVG_PIE_ALIGN16 __attribute__((aligned(16)))
#else
#define SVG_PIE_ALIGN16
#endif

/**
 * 16-bit RGB565 span fill.
 * On ESP32-S3 (Xtensa LX7 + PIE), uses 128-bit EE.VST.128.IP (8 pixels/iter)
 * with scalar head/tail handling for arbitrary alignment and length.
 */
void svg_pie_fill_u16(uint16_t *dst, size_t count, uint16_t val);

/**
 * Constant-color RGB565 alpha-blend over a contiguous span (bit-exact with scalar).
 * src_rgba: 0xRRGGBBAA.
 * swap: true for Big-Endian (byte-swapped) RGB565 framebuffers (SPI LCD).
 */
void svg_pie_blend_const_rgb565(uint16_t *dst, size_t count, uint32_t src_rgba, bool swap);

/**
 * Per-pixel alpha RGB565 blend over a contiguous span (bit-exact with scalar).
 * alpha[i] in [0..255], src_rgb: 0xRRGGBB00 (low 8 bits ignored).
 * swap: true for Big-Endian (byte-swapped) RGB565 framebuffers (SPI LCD).
 */
void svg_pie_blend_alpha_rgb565(
    uint16_t *dst,
    const uint8_t *alpha,
    size_t count,
    uint32_t src_rgb,
    bool swap
);

/**
 * Portable C99 model of the exact ESP32-S3 PIE fixed-point RGB565 blend math
 * (SAR=11, 16847/8290 channel expansion, two-pass QACC >>8 exact /255).
 * Used by host unit tests to prove bit-exactness against scalar division.
 */
uint16_t svg_pie_blend_pixel_exact_math(
    uint16_t dst_native,
    uint8_t sr,
    uint8_t sg,
    uint8_t sb,
    uint8_t sa
);

#ifdef __cplusplus
}
#endif

#endif /* ESP32_SVG_RENDERER_PIE_H */
