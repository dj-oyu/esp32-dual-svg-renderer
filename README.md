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
make test
```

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

## スキル・ファミリー (`.claude/skills/`)

### 認知メタスキル（7種）
1. `oracle-forging` / `axiom-discovery` / `domain-incubator` / `harness-builder` / `invariant-mining` / `synaptic-pruning` / `skill-evolution`

### 実践から孵化した専門ドメインスキル（3種）
1. `svg-path-canonicalizer` : SVG XML・楕円弧(Arc)・ベジェ正規化・`id→node_id` 設計の専門知識
2. `zero-heap-scanline-rasterizer` : ゼロヒープ＆省スタック描画・De Casteljau分割・Non-Zero/Even-Odd・RGB565アルファ合成
3. `dual-node-transport` : COBS＋CRC32フレーミング・A/Bダブルバッファ・StackChan↔Guition 結線とESP-IDF統合

## ライセンス

[MIT](LICENSE)
