#ifndef ESP32_SVG_RENDERER_FX_H
#define ESP32_SVG_RENDERER_FX_H

#include "renderer_pie.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 不透明度・ぼかし・ゆがみの、画素とノイズの計算。IR は知らない。 */

/* -------------------------------------------------------------------------
 * まとめて掛ける不透明度
 * ------------------------------------------------------------------------- */
/** dst = back + (dst - back) * opacity。back と同じ画素は変わらない。x, y は画面の座標 (ディザの模様を選ぶ) */
void svg_fx_lerp(uint16_t *dst, const uint16_t *back, size_t n, uint32_t opacity_u8,
                 uint32_t x, uint32_t y, bool dither, bool swap);
void svg_fx_lerp_c(uint16_t *dst, const uint16_t *back, size_t n, uint32_t opacity_u8,
                   uint32_t x, uint32_t y, bool dither, bool swap);

/* -------------------------------------------------------------------------
 * ぼかし
 * ------------------------------------------------------------------------- */
#define SVG_FX_MAX_RADIUS 32u

typedef struct {
    uint32_t radius;
    uint8_t  w8[2u * SVG_FX_MAX_RADIUS + 1u];   /* 合計 256 */
    uint16_t w16[2u * SVG_FX_MAX_RADIUS + 1u];  /* 合計 32768 */
} svg_fx_kernel_t;

/** sigma (画素) の正規分布。sigma が 0 に近ければ radius = 0 */
void svg_fx_kernel(svg_fx_kernel_t *k, float sigma);

/**
 * out[i] = Σ w[j] * src[i + j * step]  (j = 0 .. 2 * radius)
 * 16 バイトずつ blocks 回。1 回ごとに src は 16 バイト、out は out_step 進む。out は 16 バイト境界に置く。
 * src は、使う範囲の後ろをさらに step + 32 バイトまで読むことがある。
 */
void svg_fx_fir_u8(uint8_t *out, size_t out_step, const uint8_t *src, size_t step, size_t blocks, const svg_fx_kernel_t *k);
void svg_fx_fir_u16(uint16_t *out, size_t out_step, const uint16_t *src, size_t step, size_t blocks, const svg_fx_kernel_t *k);
void svg_fx_fir_u8_c(uint8_t *out, size_t out_step, const uint8_t *src, size_t step, size_t blocks, const svg_fx_kernel_t *k);
void svg_fx_fir_u16_c(uint16_t *out, size_t out_step, const uint16_t *src, size_t step, size_t blocks, const svg_fx_kernel_t *k);

/** 8 bit の sRGB と、光の強さ (0..32767) */
uint16_t svg_fx_to_linear(uint8_t srgb);
float    svg_fx_to_srgb(float linear); /* 0..1 */

/* -------------------------------------------------------------------------
 * 小さく作った絵を、引き伸ばして重ねる
 * ------------------------------------------------------------------------- */
/** out = (a * wa + b * wb) >> shift を四捨五入。8 つずつ blocks 回。どれも 16 バイト境界に置く。wa, wb は 0..32768 */
void svg_fx_between(uint16_t *out, const uint16_t *a, const uint16_t *b, size_t blocks, uint32_t wa, uint32_t wb, uint32_t shift);
void svg_fx_between_c(uint16_t *out, const uint16_t *a, const uint16_t *b, size_t blocks, uint32_t wa, uint32_t wb, uint32_t shift);

/** 濃さと色の 4 つの面を、画素 [x0, x1) に重ねる。面は step ずつ離れ、[0] 濃さ (0..128) [1] r * 2048 [2] g * 32 [3] b * 128
 * (濃さを掛けたもの)。dst も面も、x = 0 の場所を渡す */
void svg_fx_mix(uint16_t *dst, const uint16_t *plane, size_t step, uint32_t x0, uint32_t x1, uint32_t y, bool dither, bool swap);
void svg_fx_mix_c(uint16_t *dst, const uint16_t *plane, size_t step, uint32_t x0, uint32_t x1, uint32_t y, bool dither, bool swap);

/* -------------------------------------------------------------------------
 * feTurbulence のノイズ
 * ------------------------------------------------------------------------- */
typedef struct {
    bool     ready;
    int32_t  seed;
    uint8_t  channel[2];
    uint8_t  lattice[256];
    int16_t  grad[2][256][2];   /* 単位ベクトル * 16384 */
} svg_fx_noise_t;

/** この seed と成分の表か */
static inline bool svg_fx_noise_is(const svg_fx_noise_t *n, int32_t seed, uint32_t channel_x, uint32_t channel_y) {
    return n->ready && n->seed == seed && n->channel[0] == channel_x && n->channel[1] == channel_y;
}

void svg_fx_noise_init(svg_fx_noise_t *n, float seed, uint8_t channel_x, uint8_t channel_y);

/** (x, y) でのノイズ。仕様の計算どおりで、0..1 に収める */
void svg_fx_noise(const svg_fx_noise_t *n, float x, float y, uint32_t octaves, bool turbulence, float out[2]);

#ifdef __cplusplus
}
#endif

#endif /* ESP32_SVG_RENDERER_FX_H */
