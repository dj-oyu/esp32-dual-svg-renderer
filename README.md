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
- **アンチエイリアス（ON/OFF 切替）**: `svg_renderer_set_antialias(&ctx, true)` で 1 行静的スクラッチによる解析的面積被覆 AA（`font-rs` 方式）と 1px 距離フェザリング・ストローク AA を有効化できます（ゼロヒープ）。
- **帯（バンド）描画 & バイトスワップ**: `svg_renderer_render_active_band()` で `320×10` などの帯バッファへフルフレームとビット一致で描画でき、`svg_renderer_set_byte_swap(&ctx, true)` で SPI LCD 向け Big-Endian RGB565 出力に対応します。
- **ストリーミング COBS 受信**: `ir_cobs_rx_feed()` に UART/SPI/USB-CDC の任意長チャンクを流し込むだけで、フレーム切り出しとオーバーフロー再同期をゼロヒープで行えます。
- **ESP32-S3 PIE (128-bit SIMD) 高速化**: `CONFIG_IDF_TARGET_ESP32S3` ビルド時、背景クリア・不透明塗り (`svg_pie_fill_u16`)、定数アルファ合成 (`svg_pie_blend_const_rgb565`)、AA ピクセル別アルファ合成 (`svg_pie_blend_alpha_rgb565`) を 8 ピクセル並列の PIE アセンブリで自動実行します（スカラー版とビット単位完全一致、非 S3 環境は C99 フォールバック）。

## スキル・ファミリー (`.claude/skills/`)

### 認知メタスキル（7種）
1. `oracle-forging` / `axiom-discovery` / `domain-incubator` / `harness-builder` / `invariant-mining` / `synaptic-pruning` / `skill-evolution`

### 実践から孵化した専門ドメインスキル（3種）
1. `svg-path-canonicalizer` : SVG XML・楕円弧(Arc)・ベジェ正規化・`id→node_id` 設計の専門知識
2. `zero-heap-scanline-rasterizer` : ゼロヒープ＆省スタック描画・De Casteljau分割・Non-Zero/Even-Odd・RGB565アルファ合成
3. `dual-node-transport` : COBS＋CRC32フレーミング・A/Bダブルバッファ・StackChan↔Guition 結線とESP-IDF統合

### スタック使用量・タスク設計の目安（ESP32 / CoreS3）

本ライブラリはヒープ確保を一切行わない代わりに、`svg_interpreter_ctx_t`・`svg_anim_timeline_t`・`svg_renderer_ctx_t` は呼び出し側が静的領域または PSRAM に確保し、関数ローカルのスタック消費を最小限に抑えています。

- **Interpreter (`svg_interpreter_compile_svg`)**: 1 回の呼び出しで約 **5.5 KB**（32-bit ESP32-S3 / `-O2` 換算、x86_64 `-O2` で 6,528 B）。`<use>` / `<clipPath>` / `<mask>` が 1 段ネストするごとに `compile_xml_fragment` が約 1.2〜1.7 KB 積み上がるため、呼び出しタスクのスタックは **16 KB 以上**（深い `<use>` 入れ子を扱う場合は 24 KB 以上）を推奨します。
- **Renderer (`svg_renderer_render_active` / `render_ir_band`)**: 本体 `render_ir_rect_core` は RISC-V RV32IMAFC の `-O2` で **672 B**、`compute_node_bboxes` は約 **0.9 KB** です。タスクスタック **8 KB 以上** で動作します。
- **CI ガード**: `make stack-check`（`-fstack-usage`）により、`svg_interpreter_compile_svg` ≤ 7,168 B、`compile_xml_fragment` ≤ 2,048 B、`render_ir_rect_core` ≤ 2,048 B を毎 push / PR で自動検証します。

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

描画開始時にロック下でスロットを確定し、更新された上書き表をコピーします。描画中もパケットを受け取れます。従来の単独の帯 API は呼び出しごとに上書き表を確定するため、複数の帯で同じ状態を使う場合は次の手順を使います。

### 並列の帯描画

1. 描画を管理するタスクが `svg_renderer_begin_frame(ctx)` を呼びます。成功すると予約済みのシーンと上書き表が全ワーカーで固定されます。
2. 各ワーカーで `svg_renderer_render_active_band_with(ctx, scratch, fb, y, h, stride_px, clear_color)` を呼びます。帯の順序は自由です。出力範囲を重ねず、ワーカーごとに専用の `svg_render_scratch_t` を静的領域または PSRAM に確保してください。1つ目は `&ctx->scratch` を使えます。
3. すべてのワーカーが終了したら、失敗した帯があっても管理タスクが `svg_renderer_end_frame(ctx)` を呼びます。それまでは設定変更と他の描画 API の呼び出しを避けます。途中で届いた COMMIT は次のフレームで反映されます。

### 描画オプション

- `svg_renderer_render_changes_multi(ctx, clear_color, rects, cap, &count)` は更新領域を最大 `cap` 個返します。初回は全画面、変更がない場合は0個です。別の画面で上書きしたら `svg_renderer_invalidate_frame(ctx)` を呼びます。
- `svg_renderer_set_geometry_cache(ctx, storage, bytes)` で帯描画用の専用バッファを登録できます。先頭の帯で変換済みの辺と線分を保存し、入りきらないパスは帯ごとに処理します。通常の active 帯描画では更新まで次フレームにも再利用します。直接 IR を渡す場合は先頭の帯から描き、途中で IR を変更しないでください。解除は `NULL, 0` です。
- `svg_renderer_set_fill_rect(ctx, fn, min_pixels, arg)` は整数境界の不透明な矩形を外部に委譲します。座標は渡された帯バッファ基準です。コールバックは DMA 完了と CPU キャッシュ同期を済ませてから true を返します。false で CPU 描画に戻ります。並列時はコールバック側で共有デバイスへのアクセスを同期してください。
- `svg_renderer_set_gradient_dither(ctx, true)` で不透明なグラデーション画素に画面座標基準の 4×4 Bayer ディザを適用します。半透明画素とマスク生成は従来の合成を使います。

辺または線分が作業領域を超えると描画 API は false を返します。途中まで描いたバッファは表示せず、使用したスクラッチの `dropped_edges` と `dropped_segments` を確認してください。交点は最大2,048個です。構造体のサイズと内部配置が変わるため、利用側も再ビルドしてください。

## ライセンス

[MIT](LICENSE)
