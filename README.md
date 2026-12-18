# esp32-dual-svg-renderer

[![host-tests](https://github.com/dj-oyu/esp32-dual-svg-renderer/actions/workflows/ci.yml/badge.svg)](https://github.com/dj-oyu/esp32-dual-svg-renderer/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

外部フロンティアAIが生成したSVGを **Interpreter ESP32（例: StackChan CoreS3）** と **Renderer ESP32（例: 無線非依存の Guition JC4880P443C 4.3" / CoreP4X）** の2台構成で、解像度非依存・ゼロヒープに高速描画する組み込みC99ライブラリです。

## アーキテクチャ概要

```text
[外部フロンティアAI]
       │  (Wi-Fi / HTTP: 生SVG XML)
       ▼
[ESP32 ①: Interpreter (StackChan CoreS3)]
       │  SVG XMLパース / 静的行列乗算 / Arc・Quad→Cubic正規化 / id→node_id管理
       │  (UART / SPI: COBS + IEEE CRC32 バイナリIR & 動的更新パケット)
       ▼
[ESP32 ②: Renderer (Guition ESP32-P4 / CoreP4X)]
       │  A/Bダブルバッファ / viewBox自動フィット / ゼロヒープスキャンライン描画
       │  (RGB565 フレームバッファ直結: panel_ui_show 等)
       ▼
[任意解像度ディスプレイ (800×480 / 320×240 / 等)]
```

## クイックスタート（ホスト実験室）

```bash
make test   # オラクルハーネス + プロパティ/ファズテスト（数秒）
make spec   # Quint 形式仕様: シミュレーション + Apalache 有界モデル検査（要 quint / Java）
```

Windows では MSYS2 の UCRT64 gcc で動く。MSYS 版 `make`（`usr/bin/make`）は gcc の一時ファイル指定を壊すため `mingw32-make` を使う:

```bash
PATH=/c/msys64/ucrt64/bin:$PATH mingw32-make test CC=gcc SHELL=sh
```

VS Code では `C/C++` 拡張を有効にすると、`.vscode/c_cpp_properties.json` が C99 と
`protocol` / `interpreter` / `renderer` のincludeパスを自動設定する。設定変更後に
「Developer: Reload Window」を実行すると、診断と定義ジャンプが更新される。

Zed では同梱の `clangd` がプロジェクト直下の `.clangd` を読み込み、同じincludeパスと
C99設定を適用する。設定変更後は `editor::RestartLanguageServer` を実行すると反映される。

`-Wl,--wrap=malloc/calloc/realloc` により、Renderer 描画フェーズ中のヒープ確保が物理的に0回であることを自動検証し、`build/preview_800x480.ppm` と `build/preview_320x240.ppm` を出力します。

## ESP-IDF プロジェクトへの組み込み

### 方法A: IDF Component Manager（推奨）

`main/idf_component.yml` に追記:

```yaml
dependencies:
  esp32-dual-svg-renderer:
    git: https://github.com/dj-oyu/esp32-dual-svg-renderer.git
    version: main   # またはリリースタグ (例: v0.1.0)
```

### 方法B: git submodule / 直接配置

```bash
git submodule add https://github.com/dj-oyu/esp32-dual-svg-renderer.git components/esp32-dual-svg-renderer
```

`components/esp32-dual-svg-renderer` に置くだけで `CMakeLists.txt` により自動認識されます。

### 利用例

- **StackChan-dazo (`firmware/next`, ESP-IDF v6.0.1 / CoreS3)**: `interpreter.h` をインクルードし、AIエージェントが生成したSVGを `svg_interpreter_compile_svg()` でバイナリIR化し、`ir_cobs_encode()` でUART/SPIへ送信。
- **guition-jc4880p443c (`firmware/socket-offload`, ESP-IDF v5.5.4 / ESP32-P4)**: `renderer.h` をインクルードし、`svg_renderer_apply_cobs_frame()` で受信、`p4_panel.h` の `panel_ui_show(uint16_t *pixels)` 内で `svg_renderer_render_active()` を呼び出すだけで 800×480 RGB565 へ直接描画可能。


### 主なライブラリ API（テキスト・AA・帯描画・ストリーミング受信）

- **`<text>` / `<tspan>`（TrueType 輪郭展開）**: `svg_interpreter_set_glyph_provider()` に任意のコールバックを登録可能。付属の `svg_ttf_provider.h`（`guition-jc4880p443c` の `mu_ttf` 設計にならったゼロヒープ TrueType リーダー）を使えば、フラッシュ上の `.ttf` をそのまま渡せます。
  - `text-anchor` は、次に `x` か `y` を持つ `<tspan>` までをひとまとまりとして揃えます。続く空白と改行は 1 つにまとめます。`letter-spacing`、`baseline-shift`、`dominant-baseline`（`central` / `middle` / `hanging` など。字形の寸法の代わりに一般的な書体の比率を使います）も効きます。
- **スタイルと座標**: `<style>` の規則（`*`・要素名・`.class`・`#id` と、それをつないだもの。子孫セレクタ・疑似クラス・`@` 規則は飛ばします）、`transform-origin`（`viewBox` 基準）、CSS の `transform`、単位 `px` `pt` `pc` `mm` `cm` `in` `em` `ex` `rem`、入れ子の `<svg>`（はみ出しは切りません）、CSS の名前付きの色 148 個。
- **アンチエイリアス（ON/OFF 切替）**: `svg_renderer_set_antialias(&ctx, true)` で 1 行静的スクラッチによる解析的面積被覆 AA（`font-rs` 方式）と 1px 距離フェザリング・ストローク AA を有効化できます（ゼロヒープ）。
- **グラデーション**: 塗り・線・文字のどれにも使えます。文字の `objectBoundingBox` は、ひとまとまりの文字の幅と行の高さです。幅か高さが 0 の線は、仕様では描かれませんが、その向きを 1 とみなして塗ります。`svg_renderer_set_dither(&ctx, true)` で、RGB565 の縞を目立たなくするディザが掛かります（既定は OFF）。
  - `color-interpolation="linearRGB"` も効きます。赤から緑のような補色どうしでも、途中の色が暗くくすみません（初期値は仕様どおり `sRGB`）。
- **まとめて掛ける不透明度**: `<g opacity>` や、塗りと線のある図形の `opacity` は、重ねた結果に 1 度だけ掛かります。重なった所の下の図形は透けません。`<animate>` でも同じです。色と濃さの層は作らず、下地の写しに直接描いてから下地と混ぜます。
- **フィルター（`<filter>` と、CSS の `filter: blur() drop-shadow() opacity()`）**: ぼかし・光・影・ゆがみが使えます。
  ```c
  // Renderer 側。ぼかした絵の置き場所を渡す (PSRAM でよい)。渡さなければ、ぼかす重ねは省く
  svg_renderer_set_filter_memory(&ctx, memory, bytes, &scratch[0]);
  ```
  - 使える部品: `feGaussianBlur` `feOffset` `feDropShadow` `feFlood` `feMerge` `feTurbulence` `feDisplacementMap`（`in2` が `feTurbulence` のとき）、`feColorMatrix`（`matrix`。色は 1 色に替える指定、濃さは倍率とずらし）、`feComponentTransfer` の `feFuncA`、`feComposite` の `over` と、`feFlood` を形で切り抜く `in`、`feBlend`（どの `mode` でも普通に重ねる）。知らない部品は飛ばし、何も残らなければ元の絵をそのまま描きます。重ねは 4 枚まで、フィルターの入れ子は 2 段まで。
  - 色を混ぜるぼかしは、仕様の初期値どおり光の強さ（`linearRGB`）で混ぜます。影や 1 色の光は濃さだけを計算するので、色つきより軽くなります。
  - 標準偏差が画面の 3.2 画素を超えると、2 倍ごとに絵を縦横半分に縮めてぼかします。強いぼかしほど、計算する画素が減ります。置き場所が足りなければ、さらに縮めます。
  - ぼかした絵は、中身が変わらない限り作り直しません。位置だけが動くときも使い回します。
  - ゆがみ（`feTurbulence` + `feDisplacementMap`。手描き風の揺れ）は、画素ではなく線の形を動かします。そのため線の太さは変わらず、ぎざぎざにもなりません。ノイズは仕様の計算どおりで、`seed` が同じなら同じ形です。`seed` ごとの乱数表を `SVG_RENDER_NOISE_TABLES`（既定 4、1 つ約 2.3 KB）まで残すので、1 つのシーンで使う `seed` の種類がこれを超えると遅くなります。
  - `stdDeviation` `dx` `dy` `scale` `baseFrequency` `seed` は `<animate>` で動きます。
  - 仕様との違い: 縦と横で強さの違うぼかしを、回した図形に掛けても、ぼかす向きは画面の縦横のままです。
- **帯（バンド）描画 & バイトスワップ**: `svg_renderer_render_active_band()` で `320×10` などの帯バッファへフルフレームとビット一致で描画でき、`svg_renderer_set_byte_swap(&ctx, true)` で SPI LCD 向け Big-Endian RGB565 出力に対応します。
- **変わった所だけの描画と、2 つのコア**: `svg_renderer_render_changes()` は、前のコマから変わった所だけを描きます。離れた部品が動いたときは、間の動いていない所を描き直しません。範囲を自分で分けて描くこともできます。
  ```c
  svg_rect_t r[8]; size_t n;
  svg_renderer_begin_changes(&ctx, 0x0000, r, 8, &n);       // 描き直す範囲。互いに重ならない
  // どのコアが、どの範囲を、どの順で描いてもよい。さらに細かく分けてもよい
  svg_renderer_render_rect(&ctx, &scratch[core], r[i]);     // 作業場所はコアごとに 1 つ (NULL なら ctx の中)
  ```
  - `svg_render_scratch_t` は、使い始める前に 1 度だけ 0 で埋めます。内蔵 RAM に置くと速くなります。
  - 動きのパケットは、描いている途中で受け取ってもかまいません。そのコマには混ざらず、次のコマで描かれます。
  - 別の画面がフレームバッファを書き換えたら、`svg_renderer_invalidate()` を呼ぶと、次に全部を描きます。
  - `svg_renderer_set_still_memory(&ctx, memory, svg_renderer_still_bytes(&ctx))` でメモリー（PSRAM でよい。800×480 で約 790 KB）を渡すと、背景の絵を取っておいて、その前で何かが動いたときに描き直さず写します。背景とみなすのは、先頭から、最近 8 回の変化で動いていない所までです。写すのは、塗りが平均 2 枚ぶん（`SVG_RENDER_STILL_LAYERS`）以上重なっている範囲だけです。奥のほうで何かが動き続ける絵には効きません。描かれる絵は、渡さないときと同じです。
  - `svg_renderer_set_shape_memory(&ctx, memory, bytes)` で `SVG_RENDER_SHAPE_MIN_BYTES`（約 160 KB）以上のメモリー（PSRAM でよい）を渡すと、同じ形を何度も描くときに、塗る範囲を取っておいて使い回します。手描き風に揺れる線は、`seed` が何種類かをくり返すあいだ、線ごとに取っておけます。曲線の多い形の手前で何かが動くときにも効きます。取っておくのは、前にも同じ形で描いたものだけなので、動き続けている図形には使いません。メモリーが足りない分は、これまでどおり毎回計算します。描かれる絵は、渡さないときと同じです。
  - `SVG_RENDER_GRAD_LUTS`（既定 2、ESP32-P4 では 16）は、残しておくグラデーションの色の表の数です。1 つ約 3 KB で、色の組み合わせが多い絵では増やすと速くなります。
  - `SVG_RENDER_POOL_BYTES`（既定 32 KB、ESP32-P4 では 192 KB）は、`<mask>` と、まとめて掛ける不透明度の途中の画素を置く場所です。1 画素 3 バイトを使い、足りなければ行を分けて何度も描きます。1 度に描く範囲が入る広さにすると速くなります。
  - 上の 2 つの既定値のため、`svg_render_scratch_t` は ESP32-P4 では約 370 KB になります（ほかでは約 160 KB）。小さくしたいときは、ビルドの設定でこの 2 つを定義してください。P4 では 16 バイト境界に置くと、SIMD が使われる行が増えます。
- **アニメーション（`<animate>` / `<animateTransform>` / `<animateMotion>` / `<set>`）**: `svg_interpreter_set_anim_timeline()` を登録してコンパイルし、`svg_anim_step()` を呼ぶたびに変化したノードの小さなパケットだけが出ます（シーンの再送なし）。変形・色・不透明度・線幅・位置と大きさに加えて、次も動きます。
  - **線の形**: `<path>` の `d`、`<polyline>` / `<polygon>` の `points`、`<line>` の `x1` `y1` `x2` `y2`、`<ellipse>` の `rx` `ry`、線のある `<circle>` の `r`（線の太さは変わりません）。SVG 1.1 のとおり、値どうしで命令の種類と数がそろっている必要があります（そろわない指定は捨てて `dropped_tracks` に数えます）。1 図形あたり値は合計 24 個まで。
  - **破線**: `stroke-dashoffset`。`pathLength` も使えるので、`pathLength="1" stroke-dasharray="1"` で長さを測らずに「線が描かれていく」動きを書けます。
  - 形が動いても、`objectBoundingBox` のグラデーションは元の形の範囲のままです。
  - `<use>` で写した中の動きは、写しごとに動きます。
  - `keyTimes` と `values` の個数が違う動きは、仕様どおり無効です（`dropped_tracks` に数えます）。
  - 差分の表の分だけ IR が増えます（1 つの形につき 1 点 4 バイト）。1 シーンの上限は `IR_MAX_BUFFER_BYTES` です。
- **ストリーミング COBS 受信**: `ir_cobs_rx_feed()` に UART/SPI/USB-CDC の任意長チャンクを流し込むだけで、フレーム切り出しとオーバーフロー再同期をゼロヒープで行えます。
- **ESP32-S3 PIE (128-bit SIMD) 高速化**: `CONFIG_IDF_TARGET_ESP32S3` ビルド時、背景クリア・不透明塗り (`svg_pie_fill_u16`)、定数アルファ合成 (`svg_pie_blend_const_rgb565`)、AA ピクセル別アルファ合成 (`svg_pie_blend_alpha_rgb565`) を 8 ピクセル並列の PIE アセンブリで自動実行します（スカラー版とビット単位完全一致、非 S3 環境は C99 フォールバック）。
- **ESP32-P4 PIE (128-bit SIMD, v3 シリコンの xespv 2.2) 高速化**: ディザつきグラデーション・半透明の単色・不透明塗りを 8 ピクセルずつ混ぜます。実測で 1 ピクセルあたり、下地と混ぜるグラデーション 6.3 サイクル、不透明なグラデーション 3.9、単色 2.8（同じ計算の C は 92 / 72 / 25）。1 画素ごとに濃さの違う単色（マスクや線の縁）は約 12.7 です。ぼかしの積和は、係数 1 つ・1 画素あたり 8 bit で 0.4 サイクル、16 bit で 0.7（C は 10）、絵を重ねる計算は 11.5（C は 54）、まとめて掛ける不透明度は 11.0（C は 55。どちらも平均 100 画素の行で、はしの端数を含む）。結果は C 版 (`svg_pie_mix_*_c`) とビット単位で同じです。ディザつきのグラデーションは、色の折れ目をまたがない所だけ、8 ピクセルを直線で結びます。

## スキル・ファミリー (`.claude/skills/`)

### 認知メタスキル（7種）
1. `oracle-forging` / `axiom-discovery` / `domain-incubator` / `harness-builder` / `invariant-mining` / `synaptic-pruning` / `skill-evolution`

### 実践から孵化した専門ドメインスキル（3種）
1. `svg-path-canonicalizer` : SVG XML・楕円弧(Arc)・ベジェ正規化・`id→node_id` 設計の専門知識
2. `zero-heap-scanline-rasterizer` : ゼロヒープ＆省スタック描画・De Casteljau分割・Non-Zero/Even-Odd・RGB565アルファ合成
3. `dual-node-transport` : COBS＋CRC32フレーミング・A/Bダブルバッファ・StackChan↔Guition 結線とESP-IDF統合

### スタック使用量・タスク設計の目安（ESP32 / CoreS3）

本ライブラリはヒープ確保を一切行わない代わりに、`svg_interpreter_ctx_t`・`svg_anim_timeline_t`・`svg_renderer_ctx_t` は呼び出し側が静的領域または PSRAM に確保し、関数ローカルのスタック消費を最小限に抑えています。

- **Interpreter (`svg_interpreter_compile_svg`)**: 1 回の呼び出しで約 **5.5 KB**（32-bit ESP32-S3 / `-O2` 換算、x86_64 `-O2` で 7,024 B）。`<use>` / `<clipPath>` / `<mask>` が 1 段ネストするごとに `compile_xml_fragment` が約 1.2〜1.7 KB 積み上がるため、呼び出しタスクのスタックは **16 KB 以上**（深い `<use>` 入れ子を扱う場合は 24 KB 以上）を推奨します。
- **Renderer (`svg_renderer_render_active` / `render_ir_band`)**: 本体 `render_part` は約 **1.9 KB**（x86_64 `-O2`。フィルターとマスクは、入れ子 1 段ごとにもう 1 回積み上がります）、`compute_node_bboxes` は約 **0.9 KB** です。タスクスタック **8 KB 以上** で動作します。
- **CI ガード**: `make stack-check`（`-fstack-usage`）により、`svg_interpreter_compile_svg` ≤ 7,168 B、`compile_xml_fragment` ≤ 2,048 B、`render_part` ≤ 2,048 B を毎 push / PR で自動検証します。

## 検証の3層構成

| 層 | 内容 | 実行タイミング | 時間 |
|---|---|---|---|
| 1 | `make test`: ゼロヒープ監視付きオラクル、COBS往復・全ビット反転拒否・Quint不変条件のC再生・反例回帰（固定シード） | 毎push/PR | 数秒 |
| 1 | `make spec-sim`: Quint 型検査 + ランダムシミュレーション 1万トレース + witness 到達確認 | 毎push/PR（関連パス変更時） | 1秒未満 |
| 2 | `make spec-verify`: Apalache による深さ6までの全インターリーブ網羅検査 | 毎push/PR（関連パス変更時） | 約10秒 |
| 3 | 乱数シード×4シャード×50倍のファズ、Apalache 深さ16、シミュレーション100万トレース | nightly / 手動 | 数分〜 |

Apalache の所要時間は深さに対して指数的に伸びる（手元で深さ6が7秒、10が23秒、12が56秒）。そのためPRでは浅く、深い検査はnightlyに回す。

`spec/renderer_protocol.qnt` は Renderer のプロトコル状態機械（A/B切替、COMMIT予約、スロット別ノード上書き、受信と描画の並行実行）の正本。

## スレッド安全性

`svg_renderer_apply_packet()`（UART受信タスク等）と `svg_renderer_render_active()`（パネル描画タスク）を別タスクから呼ぶ場合は、ロックを登録する:

```c
static SemaphoreHandle_t s_mtx;
static void lk(void *a)  { xSemaphoreTake((SemaphoreHandle_t)a, portMAX_DELAY); }
static void ulk(void *a) { xSemaphoreGive((SemaphoreHandle_t)a); }
s_mtx = xSemaphoreCreateMutex();
svg_renderer_set_lock(&g_rend, lk, ulk, s_mtx);
```

ロックを保持するのはパケット適用中と、描画冒頭のスワップの間だけ。描画本体はロックなしで表スロットを読む（書き込みは裏スロットにしか来ないことを Quint で検証済み）。
制限: 表示中シーンへの XFORM/STYLE/PATH が描画と同時に届くと、その1フレームだけ上書き値が混在しうる（メモリ安全性には影響しない）。

## ライセンス

[MIT](LICENSE)
