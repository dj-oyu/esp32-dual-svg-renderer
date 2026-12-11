# AGENTS.md — ESP32 Dual-Node SVG Renderer

## 1. システム概要と基本公理 (Core Axioms)
外部フロンティアAIが生成した自由度の高いSVGを、**Interpreterノード（StackChan / CoreS3 等）** と **Rendererノード（Guition JC4880P443C / CoreP4X 等の無線非依存表示スレーブ）** の2台で分担処理・描画する組み込みSVGレンダリング基盤。すべての設計・実装・テストは以下の6公理に従う。

### 公理1: 文字列とXMLの完全隔離 (String & XML Isolation)
- **Rendererノード**は、XML文字列、CSS、単位変換、相対座標を一切知らない。
- 境界は固定小数点（Q16.16）および固定長 packed 構造体で定義された**バイナリIR（`protocol/ir_spec.h`）**のみとする。
- 棄却: Renderer側での軽量SAXパース（帯域・RAM圧迫とフレームレート不安定化を招くため）。

### 公理2: パスの単純化とフラット化 (Path Flattening & Canonicalization)
- **Interpreterノード**は送信前にすべてのSVGプリミティブ（`<rect>`, `<circle>`, `<ellipse>`, `<line>`, `<polyline>`, `<polygon>`）と静的 `<g transform>` の行列積を事前乗算・展開する。
- すべての曲線・円弧コマンド（`A`, `Q`, `T`, `S`）は Interpreter 側で**絶対座標の三次ベジェ（Cubic Bezier）と直線（Line）**へ正規化する。
- 棄却: Renderer側での円弧（Arc）三角関数計算。

### 公理3: 動的パラメータのバインディング (Zero-Recompile Animation)
- アニメーションや状態変化のためにSVG全体の再コンパイル・再送信を行わない。
- `id="..."` 付きノードに `node_id` を割り当て、`IR_PKT_NODE_XFORM`（28Bペイロード: 2Dアフィン行列）または `IR_PKT_NODE_STYLE`（16Bペイロード: Fill/Stroke色・線幅）のみで更新する。

### 公理4: ゼロヒープ描画・省スタック・ダブルバッファリング (Zero-Heap & Double Buffering)
- Renderer描画ループ中の動的メモリ確保（`malloc`, `calloc`, `realloc`）を**全面禁止**（`tests/test_harness.c` の `-Wl,--wrap=malloc` で機械検証）。
- エッジ・交点・ストローク作業領域はスタックではなく `svg_renderer_ctx_t` 内に静的/PSRAM事前確保し、描画関数のスタック消費を **1KB未満** に抑える。
- IRシーンはA/Bダブルバッファ構成とし、`IR_PKT_SCENE_FULL` は裏バッファへ書き込み、`IR_PKT_FRAME_COMMIT` でのみ表裏を原子的に切り替える。

### 公理5: 解像度非依存ビューポート適合 (Resolution-Independent ViewBox Fitting)
- シーン先頭に `IR_OP_SET_VIEWBOX` を埋め込み、Renderer側が自身の `(width, height)` へアスペクト比維持フィット＋センタリング（および線幅スケーリング）を自動適用する。
- 同一のバイナリIRを Guition（800×480）、CoreP4X、CoreS3（320×240）など任意の解像度のスレーブでそのまま描画できること。
- 棄却: Interpreter側での特定解像度決め打ちピクセル座標焼き込み。

### 公理6: 物理層非依存の信頼性フレーミング (COBS + IEEE CRC32 Transport)
- ノード間通信は `protocol/ir_framing.h` の **COBS（0x00終端）＋ IEEE 802.3 CRC32** でフレーミングし、物理層（UART 921600bps〜2Mbps / SPI / USB-CDC）と完全分離する。
- CRC32不一致または長さ不整合のパケットは即座に破棄し、アクティブシーンを破壊しない。

---

## 2. リポジトリ構造と責務分界点 (Source of Truth)
- `protocol/ir_spec.h` : **[Single Source of Truth]** バイナリIR・パケット定義（Little Endian、C99 `IR_STATIC_ASSERT` でサイズ強制）。
- `protocol/ir_framing.{h,c}` : ゼロヒープ IEEE 802.3 CRC32・パケット検証・COBSエンコード/デコード。
- `interpreter/` : ESP32 ①（StackChan CoreS3 / `StackChan-dazo`）向け。生SVG XMLパース、行列事前乗算、Arc/Quad→Cubic正規化、`id -> node_id` 表管理。
- `renderer/` : ESP32 ②（Guition JC4880P443C / `guition-jc4880p443c` の `panel_ui_show` RGB565 直結）向け。ゼロヒープ De Casteljau分割、Non-Zero/Even-Oddスキャンライン充填、RGB565アルファブレンド、ストローク描画。
- `CMakeLists.txt` : ESP-IDF v5.5.x / v6.0.x 共通コンポーネント定義。両プロジェクトの `components/` へそのまま配置可能。
- `tests/test_harness.c` : PCホスト実験室（リンカレベルゼロヒープ監視・CRC32/COBS・マルチ解像度・異常IRファズ耐性検証）。
- `.claude/skills/` : 認知スキル群（メタスキル7種 + 実践から孵化した専門ドメインスキル3種）。

---

## 3. 開発・検証プロトコル
1. 変更前に `.claude/skills/` の該当ドメインスキルを確認する。
2. `protocol/`・`interpreter/`・`renderer/` を変更したら必ず `make test` を実行し、ゼロヒープ制約・全オラクル通過を確認する。
3. 新たなバグやエッジケースを発見したら、`tests/test_harness.c` へ再発防止アサーションを追加し、該当ドメインスキルへ不変条件を還元する。
