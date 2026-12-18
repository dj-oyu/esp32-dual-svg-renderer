#ifndef ESP32_SVG_RENDERER_PIE_H
#define ESP32_SVG_RENDERER_PIE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(__riscv) && defined(__has_include)
#if __has_include("sdkconfig.h")
#include "sdkconfig.h"
#endif
#endif
#if defined(__riscv_xespv) && __riscv_xespv >= 2002000 && defined(CONFIG_IDF_TARGET_ESP32P4)
#define SVG_PIE_P4 1 /* 128 bit 命令を使う */
#endif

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
 * The same as svg_pie_blend_alpha_rgb565 with each alpha[i] first scaled: (alpha[i] * scale + 127) / 255.
 * scale in [0..255]; 255 leaves alpha as it is.
 */
void svg_pie_blend_cover_rgb565(uint16_t *dst, const uint8_t *alpha, size_t count, uint32_t src_rgb, uint32_t scale, bool swap);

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

/*
 * ディザつきの混色。色は RGB565 の桁に端数を付けた固定小数点で持つ。
 *   [0] 下地の割合 0..128   [1] r * 2048   [2] g * 32   [3] b * 128   (不透明度を掛けたもの)
 * dst は x が 8 の倍数の所を指す。しきい値は x の下 3 bit と y の下 3 bit で決まる。
 * ESP32-P4 (xespv 2.2) では 128 bit 命令で動き、C 版と結果は同じ。
 */
typedef uint16_t svg_mix_t[4];

typedef struct {
    uint16_t SVG_PIE_ALIGN16 v[9][8];
} svg_mix_flat_t;

/** 8 画素の両端の色をつなぐ。区画 i は ends[i] から ends[i + 1] へ。opaque なら下地を読まない。 */
void svg_pie_mix_line(uint16_t *dst, size_t blocks, const uint16_t *const *ends, uint32_t y, bool opaque);

/** 1 色。dither が false なら四捨五入。 */
void svg_pie_mix_flat_set(svg_mix_flat_t *f, const svg_mix_t mix, uint32_t y, bool dither);
void svg_pie_mix_flat(uint16_t *row, int32_t x0, int32_t x1, const svg_mix_flat_t *f); /* x1 は含まない */

/** C 版 (試験で比べるため) */
void svg_pie_mix_line_c(uint16_t *dst, size_t blocks, const uint16_t *const *ends, uint32_t y, bool opaque);
void svg_pie_mix_flat_c(uint16_t *dst, size_t blocks, const svg_mix_flat_t *f);

/** 行 y のしきい値 (x の下 3 bit で引く)。色の 1 段より小さい端数に足してから切り捨てる。dither が false なら四捨五入 */
typedef struct {
    uint16_t SVG_PIE_ALIGN16 r[8], g[8], b[8];
} svg_dither_row_t;
const svg_dither_row_t *svg_pie_dither_row(uint32_t y, bool dither);

/** 1 画素。x と y はしきい値を選ぶ */
uint16_t svg_pie_mix_pixel(uint16_t d, const svg_mix_t mix, uint32_t x, uint32_t y);

#ifdef __cplusplus
}
#endif

#endif /* ESP32_SVG_RENDERER_PIE_H */
