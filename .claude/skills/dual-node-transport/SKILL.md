---
name: dual-node-transport
description: StackChan (CoreS3 / ESP32-S3) と Guition (JC4880P443C / ESP32-P4) 間のCOBS+CRC32フレーミング、A/Bダブルバッファ切替、およびESP-IDF実機統合の専門スキル。
---

# Dual-Node Transport & ESP-IDF Integration (通信・実機統合スキル)

## 責務分界点 (Boundary)
- **Input:** `interpreter` が生成したバイナリIR / 動的更新ペイロード。
- **Output:** `0x00` デリミタ終端の COBS フレーム列（UART/SPI/USB-CDC いずれのストリームでも同一フォーマット）と、Renderer 側 A/B スロットへの安全な反映。
- **触れてはいけない領域:** SVG構文解析、スキャンライン描画アルゴリズム。

## 圧縮ドメイン知識と不変条件
1. **フレーム構造 (公理6):**
   - `[ir_packet_header_t (16B: magic="SVG2", ver=3 (ヘッダ+ペイロード全体CRC32), type, flags, payload_len, crc32)] + [payload (0..65536B)]` を `ir_cobs_encode()` でエンコードし、末尾 `0x00` をフレーム区切りとして送出する。
   - 受信側はゼロヒープ・バイトストリーム受信器 `ir_cobs_rx_feed()` に UART/SPI/USB-CDC の任意チャンクを投入し、確定フレームごとに `svg_renderer_apply_cobs_frame()` へ渡す。過大フレームによるバッファ溢れ時は次の `0x00` デリミタまで自動破棄して再同期する。
2. **A/B ダブルバッファ遷移則 (公理4):**
   - `IR_PKT_SCENE_FULL` は常に裏スロット `1 - active_slot` へ書き込み、`pending_swap = true` を立てる（現在描画中の表スロットは一切変更しない）。
   - `IR_PKT_FRAME_COMMIT` は `commit_requested` を立てるだけ。`active_slot` の切替は `svg_renderer_render_active()` 冒頭（帯描画 `svg_renderer_render_active_band()` では `band_y == 0` のみ、ロック下）でのみ行う。描画中のスロットが裏に回って上書きされる競合（v2で Quint が4手の反例を発見）を構造的に排除するため。
   - 切替前に新しい `SCENE_FULL` が来たら、予約済み COMMIT は取り消す（最新優先のフレームドロップ）。
   - XFORM/STYLE は「最新シーン」宛て（未表示の新シーンがあれば裏、なければ表）のスロット別上書き表へ入る。COMMIT 前に新シーンのアニメ初期値を先送りしてよい。
   - 正本は `spec/renderer_protocol.qnt`。遷移則を変えるときはモデルを先に直して `make spec`。
3. **実機ターゲット統合ガイド:**
   - **送信側 (`StackChan-dazo`, CoreS3 / ESP-IDF v6.0.1):**
     - `components/esp32-dual-svg-renderer` へ本ライブラリを配置。
     - Grove Port（UART TX/RX/GND の3線、推奨 921600bps〜2Mbps）で Guition へ接続。64KB IR 全送信は約0.3〜0.7秒、28B `NODE_XFORM` / 16B `NODE_STYLE` 動的更新は **0.5ms未満** で60fpsアニメーション可能。
   - **受信・描画側 (`guition-jc4880p443c`, ESP32-P4 / ESP-IDF v5.5.4):**
     - C6 無線チップが故障していても、P4 単体の UART / GPIO ヘッダから受信可能。
     - `svg_renderer_ctx_t` および A/B IR バッファ（各64KB）は 32MiB PSRAM（`heap_caps_malloc(..., MALLOC_CAP_SPIRAM)` で起動時に1回だけ事前確保）へ配置し、描画ループ内は完全ゼロヒープとする。
     - `platform/guition/p4_panel.h` の `panel_ui_show(draw_cb)` 内で `svg_renderer_render_active(&g_rend, 0x0000)` を呼ぶだけで 800×480 RGB565 画面へ出力できる。

## 検証オラクル
- `make test` のテスト1（CRC32既知ベクタ `0xCBF43926`、COBS 0x00混在往復、1bit破損拒否）およびテスト2（A/B裏バッファ隔離と `FRAME_COMMIT` 切替）がパスすること。
- `test_properties` の P3（ヘッダ含む全ビット反転の拒否）・P4（Quint不変条件のC状態への再生）・P5（v2反例の回帰）がパスすること。
- `make spec` で `safety` が成立し、witness が到達可能（モデルが空虚でない）こと。
- 並列帯は begin_frame で表スロットと上書き表を確定し、全ワーカー join 後に end_frame する。途中の COMMIT で切り替えない。Quint の framePinned とホストの2スレッド比較で検査する。
