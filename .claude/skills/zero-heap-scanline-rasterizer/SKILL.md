---
name: zero-heap-scanline-rasterizer
description: ゼロヒープ・省スタック(<1KB)制約下でバイナリIRをDe Casteljau分割・Non-Zero/Even-Oddスキャンライン充填・RGB565アルファ合成・ストローク描画するRenderer専門スキル。
---

# Zero-Heap Scanline Rasterizer (Renderer 専門ドメインスキル)

## 責務分界点 (Boundary)
- **Input:** 検証済みバイナリIRバッファ、`svg_renderer_ctx_t`（事前確保済み）、RGB565フレームバッファ `(width, height)`。
- **Output:** RGB565 ピクセル配列への直接描画（`guition-jc4880p443c` の `panel_ui_show(uint16_t *pixels)` へそのまま渡せる形式）。
- **触れてはいけない領域:** XML文字列、動的メモリ確保 (`malloc`/`calloc`/`realloc`)、通信ドライバ。

## 圧縮ドメイン知識と不変条件
1. **ゼロヒープ & 省スタック強制 (公理4):**
   - `edges[SVG_RENDER_MAX_EDGES]`・`crossings[SVG_RENDER_MAX_CROSSINGS]`・`stroke_segs[SVG_RENDER_MAX_SEGMENTS]` はすべて `svg_renderer_ctx_t` 内に配置し、描画関数のスタック使用量を 1KB 未満に保つ（FreeRTOS タスクスタック 8KB 上限を余裕で満たす）。
2. **Q16.16 行列積・点変換の64bit中間演算:**
   - `(int64_t)m->a * qx` のように必ず `int64_t` 経由で乗算してから `>> 16` シフトする（32bit 乗算オーバーフロー禁止）。
3. **非再帰 De Casteljau 三次ベジェフラット化:**
   - 固定長スタック（深さ上限 8、エントリ数 16）でスクリーン空間の平坦度 `d^2 <= 0.25 * len_sq`（約0.5px誤差）まで分割する。
4. **半開区間スキャンライン交差 (`[y0, y1)`):**
   - ピクセル中心 `sy = y + 0.5f` に対し、`sy >= e->y0 && sy < e->y1` の半開区間で交差判定することで、多角形頂点での二重カウント（水平スジ抜けバグ）を構造的に排除する。
   - 水平エッジ (`|y1 - y0| < 1e-5f`) はエッジテーブルへ登録しない。
5. **解像度非依存 `viewBox` フィット (公理5):**
   - `scale = min(W / vw, H / vh)`、`off_x = (W - vw * scale) * 0.5 - vx * scale` を全頂点と `stroke_width` に適用する。
6. **RGB565 アルファ合成の高速パス:**
   - `alpha == 0` はスキップ、`alpha == 255` はブレンド演算をバイパスして直書き、`1..254` のみ RGB565↔RGB888 ブレンドを実行する。

7. **解析的面積被覆 AA と距離フェザリング AA (Issue #5, ON/OFF 切替):**
   - `svg_renderer_set_antialias(ctx, true)` 時は `svg_renderer_ctx_t` 内の1行分静的スクラッチ `aa_row`（約4.1KB, ゼロヒープ）を使用する。
   - **Fill AA:** `mu_ttf` / Raph Levien `font-rs` 方式の解析的台形面積配分を1スキャンライン単位で実行し、Non-Zero / Even-Odd ともに256階調の滑らかな被覆率を得る（4xスーパーサンプリングより高速かつ水平近傍の階段状アーティファクトがない）。
   - **Stroke AA:** スキャンラインごとに全線分の最大被覆率（1px距離フェザリング）を `aa_row.cov[]` へ集約してから1回だけブレンドすることで、半透明ストロークのジョイント二重合成を構造的に防止する。
8. **帯（バンド）描画・ストライド・RGB565バイトスワップ:**
   - `svg_renderer_render_ir_band()` / `svg_renderer_render_active_band()` は `[band_y, band_y + band_h)` のみを描画し、CoreS3 の `320×10` 帯転送等でもフルフレーム描画とビット単位で完全一致する（AA ON/OFF 双方）。`svg_renderer_set_byte_swap()` で SPI LCD 向け Big-Endian RGB565 を出力できる。

9. **ESP32-S3 PIE (128-bit SIMD) 合成カーネル (`renderer/renderer_pie.c`):**
   - `#if defined(__XTENSA__) && defined(CONFIG_IDF_TARGET_ESP32S3)` 下で、背景クリア/不透明スパン (`svg_pie_fill_u16`)、半透明定数スパン (`svg_pie_blend_const_rgb565`)、AA 行合成 (`svg_pie_blend_alpha_rgb565`) を 8 ピクセル/反復で実行する。
   - `SAR=11` 固定・`16847`/`8290` 展開・40-bit `QACC` 2 パス `EE.SRCMB.S16.QACC` により、全 6,291,456 通りでスカラー除算とビット単位完全一致。`EE.VLD.128.IP`/`EE.VST.128.IP` の 16B アラインおよび `EE.VLD.L.64.IP` の 8B アライン制約はヘッド/テールと 64B スタックステージングで安全に吸収する。
10. **作業場所の使い回しと、整数への変換:**
   - `edges` と `stroke_segs` は、フィルターとマスクの中身を描くときに上書きされる（`stroke_segs` には絵の行も置く）。中身を描く命令の前に、集めかけのパスを `pb_drop_pending()` で捨てる。正しい IR では挟まらないが、壊れた IR では挟まる。
   - 座標を画素の番号にするときは `floor_i32()` / `ceil_i32()` を使う。整数に入らない値と NaN の変換は C では決まっておらず、チップごとに違う。個数や添字は、整数にする前に float のまま上限と比べる。

## 検証オラクル
- `make test` が `-Wl,--wrap=malloc/calloc/realloc` 下でアボートせず、全5スイートおよび異常IR途中切断ファズテストを通過すること。
