#ifndef ESP32_SVG_SYNTH_H
#define ESP32_SVG_SYNTH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * ゼロヒープ・ポータブル C99 プロシージャルオーディオシンセ & ミニシーケンサ。
 * ESP32-P4 (ES8311 + NS4150 等) の I2S DMA タスクからブロック単位で呼び出し、
 * 再生サンプル数をマスタークロックとして svg_anim_eval() と完全同期できる。
 */

#define SVG_SYNTH_MAX_VOICES      8u
#define SVG_SYNTH_MAX_PATCHES     16u
#define SVG_SYNTH_DELAY_BUF_LEN   4096u  /* 32 kHz で最大 128 ms (8 KB 内部 SRAM) */

typedef enum {
    SVG_WAVE_SINE = 0,
    SVG_WAVE_SQUARE,
    SVG_WAVE_SAW,
    SVG_WAVE_TRI,
    SVG_WAVE_NOISE,
    SVG_WAVE_FM
} svg_synth_wave_t;

typedef enum {
    SVG_FILTER_OFF = 0,
    SVG_FILTER_LP,
    SVG_FILTER_BP,
    SVG_FILTER_HP
} svg_synth_filter_mode_t;

typedef enum {
    SVG_SFX_UI_CLICK = 0,
    SVG_SFX_WIPE,
    SVG_SFX_LASER,
    SVG_SFX_PULSE,
    SVG_SFX_KICK,
    SVG_SFX_SNARE,
    SVG_SFX_HIHAT,
    SVG_SFX_EXPLOSION
} svg_synth_sfx_preset_t;

/** 音色（パッチ）定義 */
typedef struct {
    svg_synth_wave_t        wave;
    float                   pulse_width;     /* SQUARE 用: 0.1..0.9 (既定 0.5) */
    float                   fm_ratio;        /* FM 用: モジュレータ周波数比 (例: 2.0) */
    float                   fm_index;        /* FM 用: 変調指数 (例: 3.0) */
    float                   fm_decay_s;      /* FM 用: 変調指数の指数減衰時定数 [s] (0=減衰なし) */
    float                   attack_s;        /* ADSR Attack [s] */
    float                   decay_s;         /* ADSR Decay [s] */
    float                   sustain;         /* ADSR Sustain 0.0..1.0 */
    float                   release_s;       /* ADSR Release [s] */
    float                   pitch_slide;     /* 周波数スイープ係数 [1/s] (負=ピッチダウン, 正=アップ) */
    float                   min_freq_hz;     /* スイープ下限周波数 [Hz] */
    svg_synth_filter_mode_t filter_mode;
    float                   filter_cutoff_hz;
    float                   filter_q;        /* レゾナンス Q: 0.7..6.0 */
    float                   filter_env_hz;   /* エンベロープ連動カットオフ加算 [Hz] */
    float                   gain;            /* パッチ基準ゲイン 0.0..1.0 */
} svg_synth_patch_t;

/** ステップシーケンサの 1 イベント */
typedef struct {
    uint16_t step;           /* 発音開始ステップ (0 .. loop_steps-1) */
    uint8_t  channel;        /* 論理チャンネル (0..7, 同チャンネルの前の音を自動リリース) */
    uint8_t  note_midi;      /* MIDI ノート番号 (0..127; 0xFF=ドラム/SFXプリセット使用) */
    uint8_t  velocity;       /* 0..127 */
    uint8_t  duration_steps; /* ゲート長 [ステップ数] (0=ワンショット) */
    uint8_t  patch_id;       /* patch_id (note_midi==0xFF の場合は svg_synth_sfx_preset_t) */
    uint8_t  reserved;
} svg_synth_seq_step_t;

typedef enum {
    SVG_ENV_IDLE = 0,
    SVG_ENV_ATTACK,
    SVG_ENV_DECAY,
    SVG_ENV_SUSTAIN,
    SVG_ENV_RELEASE
} svg_synth_env_stage_t;

typedef struct {
    bool                    active;
    uint8_t                 channel;
    uint8_t                 midi_note;
    uint32_t                age;
    uint32_t                gate_samples_left; /* >0 なら自動でノートオフ */
    svg_synth_patch_t       patch;
    float                   freq_hz;
    float                   phase;
    float                   fm_phase;
    float                   fm_env;
    float                   velocity_gain;
    svg_synth_env_stage_t   env_stage;
    float                   env_level;
    float                   svf_low;
    float                   svf_band;
} svg_synth_voice_t;

typedef struct {
    uint32_t                sample_rate;
    float                   inv_sample_rate;
    uint64_t                total_samples;
    uint32_t                voice_age_counter;
    uint32_t                rng_state;

    float                   master_gain;     /* 既定 0.5 (超小型 8Ω スピーカー保護) */
    bool                    dc_block_enable; /* 既定 true (80Hz 付近の超低域・DC カット) */
    float                   dc_x1;
    float                   dc_y1;

    /* ゼロヒープ・リングバッファディレイ */
    int16_t                 delay_buf[SVG_SYNTH_DELAY_BUF_LEN];
    uint32_t                delay_write_idx;
    uint32_t                delay_samples;
    float                   delay_feedback;  /* 0.0..0.85 */
    float                   delay_mix;       /* 0.0..1.0 */

    /* ボイス & パッチ */
    svg_synth_voice_t       voices[SVG_SYNTH_MAX_VOICES];
    svg_synth_patch_t       patches[SVG_SYNTH_MAX_PATCHES];

    /* ステップシーケンサ（外部 const 配列参照、ゼロコピー） */
    const svg_synth_seq_step_t *seq_events;
    size_t                  seq_event_count;
    uint16_t                seq_loop_steps;
    uint16_t                seq_cur_step;
    uint32_t                seq_samples_per_step;
    uint32_t                seq_sample_accum;
    bool                    seq_playing;
    bool                    seq_loop;
} svg_synth_ctx_t;

/** 初期化（推奨サンプルレート: 22050 / 32000 / 44100 Hz） */
void svg_synth_init(svg_synth_ctx_t *ctx, uint32_t sample_rate);

/** 全ボイス・ディレイ・シーケンサをリセット */
void svg_synth_reset(svg_synth_ctx_t *ctx);

/** マスターゲイン (0.0..1.5, 既定 0.5) と DC/超低域カット設定 */
void svg_synth_set_master(svg_synth_ctx_t *ctx, float master_gain, bool dc_block_enable);

/** ディレイエフェクト設定 (delay_ms <= 128ms @ 32kHz, feedback 0.0..0.85, mix 0.0..1.0) */
void svg_synth_set_delay(svg_synth_ctx_t *ctx, float delay_ms, float feedback, float mix);

/** パッチ登録 (patch_id: 0 .. SVG_SYNTH_MAX_PATCHES-1) */
void svg_synth_set_patch(svg_synth_ctx_t *ctx, uint8_t patch_id, const svg_synth_patch_t *patch);

/** デフォルトの汎用パッチ (0:Lead, 1:Bass, 2:Brass, 3:FM Bell) をロード */
void svg_synth_load_default_patches(svg_synth_ctx_t *ctx);

/** MIDI ノート番号 (0..127) を周波数 [Hz] に変換 */
float svg_synth_midi_to_hz(uint8_t midi_note);

/** ノートオン (gate_ms == 0 なら手動 note_off まで持続)。割り当てたボイス番号 (0..7) または -1 を返す */
int svg_synth_note_on(
    svg_synth_ctx_t *ctx,
    uint8_t channel,
    uint8_t patch_id,
    uint8_t midi_note,
    uint8_t velocity,
    uint32_t gate_ms
);

/** 指定チャンネル（および midi_note; 0xFF ならチャンネル全音）をリリース */
void svg_synth_note_off(svg_synth_ctx_t *ctx, uint8_t channel, uint8_t midi_note);

/** プロシージャル SFX プリセットを 1 発トリガ (pitch_scale=1.0, gain=1.0 が標準) */
int svg_synth_trigger_sfx(
    svg_synth_ctx_t *ctx,
    svg_synth_sfx_preset_t preset,
    float pitch_scale,
    float gain
);

/**
 * ステップシーケンサをロードして再生準備する。
 * events 配列はステップ昇順で並んでいる必要がある（const 配列を直接参照、ゼロヒープ）。
 */
void svg_synth_seq_load(
    svg_synth_ctx_t *ctx,
    const svg_synth_seq_step_t *events,
    size_t event_count,
    float bpm,
    uint8_t steps_per_beat,
    uint16_t loop_steps,
    bool loop
);

void svg_synth_seq_start(svg_synth_ctx_t *ctx);
void svg_synth_seq_stop(svg_synth_ctx_t *ctx);

/**
 * 16-bit Signed PCM を frames フレーム生成する。
 * - stereo == false: out_pcm に frames 個のサンプルを出力
 * - stereo == true : out_pcm に frames * 2 個（L/R インターリーブ）を出力
 */
void svg_synth_render_i16(
    svg_synth_ctx_t *ctx,
    int16_t *out_pcm,
    size_t frames,
    bool stereo
);

/** 再生済み総サンプル数から算出したオーディオ基準のマスタークロック [ms]（svg_anim_eval 同期用） */
uint32_t svg_synth_get_time_ms(const svg_synth_ctx_t *ctx);

/** 再生済み総サンプル数 */
uint64_t svg_synth_get_sample_count(const svg_synth_ctx_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* ESP32_SVG_SYNTH_H */
