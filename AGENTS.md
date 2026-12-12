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
- `id="..."` 付きノードに `node_id` を割り当て、`IR_PKT_NODE_XFORM`（28Bペイロード: 2Dアフィン行列）、`IR_PKT_NODE_STYLE`（16Bペイロード: Fill/Stroke色・線幅）、`IR_PKT_NODE_PATH`（28Bペイロード: 形の混合係数・破線位相）のみで更新する。
- 形の変化（`d` / `points` / `x1`〜`y2` / `rx` / `ry`）は、各キーの形を元の形との差分として `IR_OP_PATH_MORPH` に一度だけ載せ、以後は混合係数だけを送る。

### 公理4: ゼロヒープ描画・省スタック・ダブルバッファリング (Zero-Heap & Double Buffering)
- Renderer描画ループ中の動的メモリ確保（`malloc`, `calloc`, `realloc`）を**全面禁止**（`tests/test_harness.c` の `-Wl,--wrap=malloc` で機械検証）。
- エッジ・交点・ストローク作業領域はスタックではなく `svg_renderer_ctx_t` 内に静的/PSRAM事前確保し、描画関数のスタック消費を **1KB未満** に抑える。
- IRシーンはA/Bダブルバッファ構成とし、`IR_PKT_SCENE_FULL` は裏バッファ（とその上書き表の初期化）へ書き込み、`IR_PKT_FRAME_COMMIT` は切替を**予約**するだけで、実際の表裏切替は次の `svg_renderer_render_active()` 冒頭（フレーム境界）でのみ行う。描画中の表スロットへは決して書き込まない。
- ノード上書き表（XFORM/STYLE/PATH）はA/Bスロットごとに持つ。`node_id` はコンパイルごとに1から振り直されるため、シーンをまたいで共有しない。
- 受信と描画を別タスクで動かす場合は `svg_renderer_set_lock()` でロックを登録する。以上の状態機械は `spec/renderer_protocol.qnt` が正本であり、変更時は先に Quint モデルを更新・検査する。

### 公理5: 解像度非依存ビューポート適合 (Resolution-Independent ViewBox Fitting)
- シーン先頭に `IR_OP_SET_VIEWBOX` を埋め込み、Renderer側が自身の `(width, height)` へアスペクト比維持フィット＋センタリング（および線幅スケーリング）を自動適用する。
- 同一のバイナリIRを Guition（800×480）、CoreP4X、CoreS3（320×240）など任意の解像度のスレーブでそのまま描画できること。
- 棄却: Interpreter側での特定解像度決め打ちピクセル座標焼き込み。

### 公理6: 物理層非依存の信頼性フレーミング (COBS + IEEE CRC32 Transport)
- CRC32 はペイロードだけでなく**ヘッダ（crc32欄=0）＋ペイロード全体**を保護する（protocol v3）。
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
- `tests/test_properties.c` : プロパティ／ファズテスト（COBS往復・全ビット反転拒否・Quint不変条件のC状態への再生・Quint反例の回帰）。`./build/test_properties <seed> <scale>` で再現。
- `spec/renderer_protocol.qnt` : Renderer プロトコル状態機械の形式仕様（A/B切替・COMMIT予約・ノード上書き・描画との並行性）。
- `.claude/skills/` : 認知スキル群（メタスキル7種 + 実践から孵化した専門ドメインスキル3種）。

---

## 3. 開発・検証プロトコル
1. 変更前に `.claude/skills/` の該当ドメインスキルを確認する。
2. `protocol/`・`interpreter/`・`renderer/` を変更したら必ず `make test` を実行し、ゼロヒープ制約・全オラクル・全プロパティ通過を確認する。
3. パケット処理・A/B切替・ロックに触れる変更は、先に `spec/renderer_protocol.qnt` を更新して `make spec`（シミュレーション＋Apalache 深さ6）を通す。深い検査は CI の nightly（Apalache 深さ16）に任せる。
4. 新たなバグやエッジケースを発見したら、`tests/test_harness.c` / `tests/test_properties.c` へ再発防止アサーションを追加し、プロトコル性質なら Quint の不変条件にも足して、該当ドメインスキルへ還元する。
