#ifndef ESP32_SVG_TTF_PROVIDER_H
#define ESP32_SVG_TTF_PROVIDER_H

#include "interpreter.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SVG_TTF_MAX_POINTS 512u

/**
 * ゼロヒープ・ゼロ依存の軽量 TrueType ('glyf' / cmap format 4) 輪郭抽出プロバイダ。
 * guition-jc4880p443c の mu_ttf 設計にならい、フラッシュ上の TTF バイナリを
 * 直接走査して svg_glyph_sink_t へ輪郭 (move_to / line_to / quad_to / close_path) を供給する。
 *
 * 使い方:
 *   svg_ttf_font_t font;
 *   if (svg_ttf_open(&font, ttf_bytes, ttf_len)) {
 *       svg_interpreter_set_glyph_provider(&interp, svg_ttf_glyph_provider, &font);
 *   }
 */
typedef struct {
    const uint8_t *data;
    size_t         size;
    uint32_t       cmap4;
    uint32_t       loca;
    uint32_t       glyf;
    uint32_t       hmtx;
    uint16_t       upem;
    uint16_t       num_glyphs;
    uint16_t       num_hmetrics;
    int16_t        ascender;
    int16_t        descender;
    int16_t        line_gap;
    bool           loca_long;

    /* ゼロヒープ・省スタック用スクラッチ配列 */
    float          pts_x[SVG_TTF_MAX_POINTS];
    float          pts_y[SVG_TTF_MAX_POINTS];
    uint8_t        flags[SVG_TTF_MAX_POINTS];
} svg_ttf_font_t;

/**
 * メモリ/フラッシュ上の TrueType フォントデータを開く。
 * 対応していない形式・破損データの場合は false を返す。
 */
bool svg_ttf_open(svg_ttf_font_t *font, const uint8_t *data, size_t size);

/**
 * svg_interpreter_set_glyph_provider() に直接渡せるコールバック実装。
 * user_arg には初期化済みの svg_ttf_font_t* を渡す。
 */
bool svg_ttf_glyph_provider(
    uint32_t codepoint,
    float font_size,
    const svg_glyph_sink_t *sink,
    void *sink_ctx,
    float *out_advance,
    void *user_arg
);

#ifdef __cplusplus
}
#endif

#endif /* ESP32_SVG_TTF_PROVIDER_H */
