---
name: svg-path-canonicalizer
description: SVG XML・プリミティブ・transform・全pathコマンド(A/Q/T/S/C/L/H/V/M/Z)を絶対座標のCubic Bezier/LineベースバイナリIRへ正規化するInterpreter専門スキル。
---

# SVG Path Canonicalizer (Interpreter 専門ドメインスキル)

## 責務分界点 (Boundary)
- **Input:** 外部AIが生成した生SVG XML文字列（UTF-8、`viewBox`・`<g>`・基本図形・`<path>`・`style`・`transform` を含む）。
- **Output:** `protocol/ir_spec.h` 準拠の Little-Endian Q16.16 バイナリIRストリームおよび `id -> node_id` テーブル。
- **触れてはいけない領域:** ディスプレイ解像度、RGB565変換、ピクセルラスタライズ（すべてRenderer責務）。

## 圧縮ドメイン知識と不変条件
1. **楕円弧 (`A/a`) の正規化 (W3C SVG 1.1 F.6.5/F.6.6):**
   - 端点パラメータ `(x1,y1, rx,ry, phi, large_arc, sweep, x2,y2)` を中心パラメータへ変換し、$\lambda = x_1'^2/r_x^2 + y_1'^2/r_y^2 > 1$ の場合は半径を $\sqrt{\lambda}$ 倍に補正する。
   - 角度差 $\Delta\theta$ を 90°以下のセグメントへ分割し、$\alpha = \frac{4}{3}\tan(\Delta\theta / 4)$ で三次ベジェへ変換する。
   - **AI生成SVG頻出エッジケース:** `A25,25 0 0150,25` のように `large_arc` と `sweep` フラグがスペースなしで連続する記法を必ず1文字ずつ `parse_arc_flag()` で読むこと。
2. **二次ベジェ (`Q/q`, `T/t`) の厳密次数昇格:**
   - 始点 $P_0$、制御点 $Q_1$、終点 $P_2$ に対し、$C_1 = P_0 + \frac{2}{3}(Q_1 - P_0)$、$C_2 = P_2 + \frac{2}{3}(Q_1 - P_2)$ で誤差ゼロの三次ベジェへ変換する。
3. **円・角丸矩形のベジェ近似:**
   - 4分割円弧の制御点係数 $\kappa = 0.5522847498$ を使用する。
4. **動的ノード (`id="..."`) vs 静的グループ (`<g>`):**
   - `id` なし `<g transform>` は親行列へ事前乗算して頂点座標へ焼き込む（公理2）。
   - `id` あり要素は `IR_OP_BEGIN_NODE(node_id, base_xform)` を発行し、内部座標はローカル座標のまま保持する（公理3: Renderer側で `IR_PKT_NODE_XFORM` による差し替えを可能にするため）。
5. **Q16.16 オーバーフロー防止:**
   - 座標出力時は必ず `[-32767.0f, +32767.0f]` にクランプしてから `FLOAT_TO_Q16_16` へ変換する。

6. **非描画コンテナと不可視要素の隔離 (Issue #2):**
   - `<defs>`, `<clipPath>`, `<mask>`, `<pattern>`, `<marker>`, `<symbol>`, `<style>`, `<title>`, `<desc>`, `<metadata>` は子要素を含め閉じタグまでスキップし、`display="none"` / `visibility="hidden"` 要素はIR出力を抑止する。
7. **`url(#id)` グラデーション解決とフォールバック (Issue #3):**
   - 本文パース前に全 `<linearGradient>` / `<radialGradient>` の `<stop stop-color stop-opacity>` を事前走査して代表色テーブルを構築する（後方 `<defs>` 参照にも対応）。`url(#none) red` のようなフォールバック色が併記されていればそれを優先し、未定義時に黒へ潰さない。
8. **`<text>` / `<tspan>` の輪郭パス展開 (Issue #4, 公理1厳守):**
   - `svg_glyph_sink_t` / `svg_glyph_provider_fn` コールバック経由で UTF-8 符号点と `font-size` を輪郭パスへ変換し、`sink == NULL` の計測パスで `text-anchor="start|middle|end"` を解決する。
   - 付属の `svg_ttf_provider.h/.c` は `guition-jc4880p443c` の `mu_ttf` 設計にならい、フラッシュ上の TrueType (`cmap` format 4 + `glyf`) をゼロヒープで直接走査して輪郭を供給する。

## 検証オラクル
- `make test` のテスト3（Arc `A`・Quad `Q`・Even-Odd）およびテスト4（`id="needle"`・`id="status_dot"` 検索と1.5KB未満IR出力）がパスすること。
