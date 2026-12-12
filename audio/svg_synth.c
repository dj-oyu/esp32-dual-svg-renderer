#include "svg_synth.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* 256-entry 正弦波 LUT ([-1.0, 1.0]) を初回使用時にオンデマンド不要で静的生成できるよう
 * 64-entry クォーター波でも良いが、1 KB の静的定数でも FPU 補間が極めて高速。 */
static float g_sin_lut[257];
static bool  g_sin_lut_ready = false;

static void ensure_sin_lut(void) {
    if (g_sin_lut_ready) return;
    for (uint32_t i = 0; i <= 256u; ++i) {
        g_sin_lut[i] = sinf((float)i * (float)(2.0 * M_PI / 256.0));
    }
    g_sin_lut_ready = true;
}

static inline float fast_sin_phase(float phase) {
    /* phase in [0, 1) */
    float p = phase - floorf(phase);
    float f = p * 256.0f;
    uint32_t idx = (uint32_t)f;
    float frac = f - (float)idx;
    return g_sin_lut[idx] + (g_sin_lut[idx + 1u] - g_sin_lut[idx]) * frac;
}

static inline float poly_blep(float t, float dt) {
    if (dt <= 0.0f) return 0.0f;
    if (t < dt) {
        t /= dt;
        return t + t - t * t - 1.0f;
    } else if (t > 1.0f - dt) {
        t = (t - 1.0f) / dt;
        return t * t + t + t + 1.0f;
    }
    return 0.0f;
}

static inline float soft_clip(float x) {
    /* 滑らかなソフトクリッパ ([-1, 1] 収束、超小型スピーカーの耳障りな矩形歪みを防止) */
    if (x > 2.5f) return 1.0f;
    if (x < -2.5f) return -1.0f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

static inline float clampf_s(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

float svg_synth_midi_to_hz(uint8_t midi_note) {
    return 440.0f * powf(2.0f, ((float)((int)midi_note - 69)) / 12.0f);
}

void svg_synth_load_default_patches(svg_synth_ctx_t *ctx) {
    if (!ctx) return;
    memset(ctx->patches, 0, sizeof(ctx->patches));

    /* 0: チップチューン / リード (25% パルス波 + 軽い LP) */
    ctx->patches[0] = (svg_synth_patch_t){
        .wave = SVG_WAVE_SQUARE, .pulse_width = 0.25f,
        .attack_s = 0.004f, .decay_s = 0.14f, .sustain = 0.55f, .release_s = 0.08f,
        .filter_mode = SVG_FILTER_LP, .filter_cutoff_hz = 2800.0f, .filter_q = 1.2f,
        .filter_env_hz = 1600.0f, .gain = 0.55f
    };

    /* 1: ファンキー・ベース (PolyBLEP SAW + フィルターエンベロープ) */
    ctx->patches[1] = (svg_synth_patch_t){
        .wave = SVG_WAVE_SAW, .pulse_width = 0.5f,
        .attack_s = 0.003f, .decay_s = 0.16f, .sustain = 0.35f, .release_s = 0.06f,
        .filter_mode = SVG_FILTER_LP, .filter_cutoff_hz = 420.0f, .filter_q = 2.2f,
        .filter_env_hz = 1800.0f, .gain = 0.70f
    };

    /* 2: シンセブラス (SAW + やや長めアタック + レゾナンス LP) */
    ctx->patches[2] = (svg_synth_patch_t){
        .wave = SVG_WAVE_SAW, .pulse_width = 0.5f,
        .attack_s = 0.025f, .decay_s = 0.18f, .sustain = 0.65f, .release_s = 0.12f,
        .filter_mode = SVG_FILTER_LP, .filter_cutoff_hz = 1100.0f, .filter_q = 1.8f,
        .filter_env_hz = 2400.0f, .gain = 0.55f
    };

    /* 3: FM ベル / エレピ (2op FM, ratio=2.0) */
    ctx->patches[3] = (svg_synth_patch_t){
        .wave = SVG_WAVE_FM, .fm_ratio = 2.0f, .fm_index = 2.8f, .fm_decay_s = 0.22f,
        .attack_s = 0.002f, .decay_s = 0.35f, .sustain = 0.25f, .release_s = 0.20f,
        .filter_mode = SVG_FILTER_OFF, .gain = 0.55f
    };
}

void svg_synth_init(svg_synth_ctx_t *ctx, uint32_t sample_rate) {
    if (!ctx) return;
    ensure_sin_lut();
    if (sample_rate < 8000u) sample_rate = 8000u;
    if (sample_rate > 96000u) sample_rate = 96000u;

    memset(ctx, 0, sizeof(*ctx));
    ctx->sample_rate = sample_rate;
    ctx->inv_sample_rate = 1.0f / (float)sample_rate;
    ctx->rng_state = 0x12345678u;
    ctx->master_gain = 0.50f;
    ctx->dc_block_enable = true;
    ctx->delay_samples = (sample_rate * 90u) / 1000u;
    if (ctx->delay_samples >= SVG_SYNTH_DELAY_BUF_LEN) {
        ctx->delay_samples = SVG_SYNTH_DELAY_BUF_LEN - 1u;
    }
    ctx->delay_feedback = 0.28f;
    ctx->delay_mix = 0.15f;

    svg_synth_load_default_patches(ctx);
}

void svg_synth_reset(svg_synth_ctx_t *ctx) {
    if (!ctx) return;
    memset(ctx->voices, 0, sizeof(ctx->voices));
    memset(ctx->delay_buf, 0, sizeof(ctx->delay_buf));
    ctx->delay_write_idx = 0u;
    ctx->total_samples = 0u;
    ctx->dc_x1 = 0.0f;
    ctx->dc_y1 = 0.0f;
    ctx->seq_cur_step = 0u;
    ctx->seq_sample_accum = 0u;
    ctx->seq_playing = false;
}

void svg_synth_set_master(svg_synth_ctx_t *ctx, float master_gain, bool dc_block_enable) {
    if (!ctx) return;
    ctx->master_gain = clampf_s(master_gain, 0.0f, 1.5f);
    ctx->dc_block_enable = dc_block_enable;
}

void svg_synth_set_delay(svg_synth_ctx_t *ctx, float delay_ms, float feedback, float mix) {
    if (!ctx) return;
    float d_samp = (delay_ms * (float)ctx->sample_rate) / 1000.0f;
    if (d_samp < 1.0f) d_samp = 1.0f;
    if (d_samp >= (float)(SVG_SYNTH_DELAY_BUF_LEN - 1u)) {
        d_samp = (float)(SVG_SYNTH_DELAY_BUF_LEN - 1u);
    }
    ctx->delay_samples = (uint32_t)d_samp;
    ctx->delay_feedback = clampf_s(feedback, 0.0f, 0.85f);
    ctx->delay_mix = clampf_s(mix, 0.0f, 1.0f);
}

void svg_synth_set_patch(svg_synth_ctx_t *ctx, uint8_t patch_id, const svg_synth_patch_t *patch) {
    if (!ctx || !patch || patch_id >= SVG_SYNTH_MAX_PATCHES) return;
    ctx->patches[patch_id] = *patch;
}

static int alloc_voice(svg_synth_ctx_t *ctx) {
    int oldest_idx = 0;
    uint32_t oldest_age = 0xFFFFFFFFu;
    int releasing_idx = -1;
    uint32_t releasing_age = 0xFFFFFFFFu;

    for (int i = 0; i < (int)SVG_SYNTH_MAX_VOICES; ++i) {
        if (!ctx->voices[i].active) return i;
        if (ctx->voices[i].env_stage == SVG_ENV_RELEASE && ctx->voices[i].age < releasing_age) {
            releasing_age = ctx->voices[i].age;
            releasing_idx = i;
        }
        if (ctx->voices[i].age < oldest_age) {
            oldest_age = ctx->voices[i].age;
            oldest_idx = i;
        }
    }
    return (releasing_idx >= 0) ? releasing_idx : oldest_idx;
}

static int start_voice_with_patch(
    svg_synth_ctx_t *ctx,
    uint8_t channel,
    uint8_t midi_note,
    float freq_hz,
    float velocity_gain,
    uint32_t gate_samples,
    const svg_synth_patch_t *patch
) {
    int idx = alloc_voice(ctx);
    svg_synth_voice_t *v = &ctx->voices[idx];
    memset(v, 0, sizeof(*v));
    v->active = true;
    v->channel = channel;
    v->midi_note = midi_note;
    v->age = ++ctx->voice_age_counter;
    v->gate_samples_left = gate_samples;
    v->patch = *patch;
    if (v->patch.pulse_width < 0.05f || v->patch.pulse_width > 0.95f) {
        v->patch.pulse_width = 0.5f;
    }
    if (v->patch.filter_q < 0.5f) v->patch.filter_q = 0.707f;
    v->freq_hz = freq_hz;
    v->fm_env = 1.0f;
    v->velocity_gain = clampf_s(velocity_gain, 0.0f, 1.5f);
    v->env_stage = SVG_ENV_ATTACK;
    v->env_level = 0.0f;
    return idx;
}

int svg_synth_note_on(
    svg_synth_ctx_t *ctx,
    uint8_t channel,
    uint8_t patch_id,
    uint8_t midi_note,
    uint8_t velocity,
    uint32_t gate_ms
) {
    if (!ctx || patch_id >= SVG_SYNTH_MAX_PATCHES || velocity == 0u) return -1;
    float freq = svg_synth_midi_to_hz(midi_note);
    float vgain = (float)velocity / 127.0f;
    uint32_t gate_samples = (gate_ms > 0u) ? (uint32_t)(((uint64_t)gate_ms * ctx->sample_rate) / 1000u) : 0u;
    return start_voice_with_patch(ctx, channel, midi_note, freq, vgain, gate_samples, &ctx->patches[patch_id]);
}

void svg_synth_note_off(svg_synth_ctx_t *ctx, uint8_t channel, uint8_t midi_note) {
    if (!ctx) return;
    for (uint32_t i = 0; i < SVG_SYNTH_MAX_VOICES; ++i) {
        svg_synth_voice_t *v = &ctx->voices[i];
        if (!v->active || v->channel != channel) continue;
        if (midi_note == 0xFFu || v->midi_note == midi_note) {
            v->env_stage = SVG_ENV_RELEASE;
            v->gate_samples_left = 0u;
        }
    }
}

int svg_synth_trigger_sfx(
    svg_synth_ctx_t *ctx,
    svg_synth_sfx_preset_t preset,
    float pitch_scale,
    float gain
) {
    if (!ctx || gain <= 0.0f) return -1;
    if (pitch_scale <= 0.05f) pitch_scale = 1.0f;

    svg_synth_patch_t p;
    memset(&p, 0, sizeof(p));
    float base_hz = 440.0f;
    uint32_t gate_ms = 80u;

    switch (preset) {
        case SVG_SFX_UI_CLICK:
            p.wave = SVG_WAVE_SQUARE; p.pulse_width = 0.5f;
            p.attack_s = 0.001f; p.decay_s = 0.025f; p.sustain = 0.0f; p.release_s = 0.01f;
            p.pitch_slide = -8.0f; p.min_freq_hz = 220.0f;
            p.filter_mode = SVG_FILTER_HP; p.filter_cutoff_hz = 600.0f; p.filter_q = 1.0f;
            p.gain = 0.65f;
            base_hz = 1600.0f; gate_ms = 20u;
            break;

        case SVG_SFX_WIPE:
            p.wave = SVG_WAVE_NOISE;
            p.attack_s = 0.02f; p.decay_s = 0.16f; p.sustain = 0.0f; p.release_s = 0.05f;
            p.filter_mode = SVG_FILTER_BP; p.filter_cutoff_hz = 650.0f; p.filter_q = 2.4f;
            p.filter_env_hz = 2400.0f; p.gain = 0.70f;
            base_hz = 440.0f; gate_ms = 140u;
            break;

        case SVG_SFX_LASER:
            p.wave = SVG_WAVE_SAW;
            p.attack_s = 0.002f; p.decay_s = 0.18f; p.sustain = 0.0f; p.release_s = 0.04f;
            p.pitch_slide = -9.5f; p.min_freq_hz = 120.0f;
            p.filter_mode = SVG_FILTER_LP; p.filter_cutoff_hz = 3200.0f; p.filter_q = 1.8f;
            p.gain = 0.65f;
            base_hz = 1800.0f; gate_ms = 160u;
            break;

        case SVG_SFX_PULSE:
            p.wave = SVG_WAVE_FM; p.fm_ratio = 3.0f; p.fm_index = 2.5f; p.fm_decay_s = 0.14f;
            p.attack_s = 0.003f; p.decay_s = 0.25f; p.sustain = 0.0f; p.release_s = 0.10f;
            p.filter_mode = SVG_FILTER_OFF; p.gain = 0.65f;
            base_hz = 880.0f; gate_ms = 220u;
            break;

        case SVG_SFX_KICK:
            p.wave = SVG_WAVE_SINE;
            p.attack_s = 0.001f; p.decay_s = 0.15f; p.sustain = 0.0f; p.release_s = 0.03f;
            p.pitch_slide = -16.0f; p.min_freq_hz = 52.0f;
            p.filter_mode = SVG_FILTER_OFF; p.gain = 0.95f;
            base_hz = 175.0f; gate_ms = 140u;
            break;

        case SVG_SFX_SNARE:
            p.wave = SVG_WAVE_NOISE;
            p.attack_s = 0.001f; p.decay_s = 0.12f; p.sustain = 0.0f; p.release_s = 0.03f;
            p.filter_mode = SVG_FILTER_BP; p.filter_cutoff_hz = 1100.0f; p.filter_q = 1.2f;
            p.filter_env_hz = 1500.0f; p.gain = 0.75f;
            base_hz = 220.0f; gate_ms = 110u;
            break;

        case SVG_SFX_HIHAT:
            p.wave = SVG_WAVE_NOISE;
            p.attack_s = 0.001f; p.decay_s = 0.045f; p.sustain = 0.0f; p.release_s = 0.015f;
            p.filter_mode = SVG_FILTER_HP; p.filter_cutoff_hz = 5500.0f; p.filter_q = 1.0f;
            p.gain = 0.50f;
            base_hz = 8000.0f; gate_ms = 40u;
            break;

        case SVG_SFX_EXPLOSION:
            p.wave = SVG_WAVE_NOISE;
            p.attack_s = 0.004f; p.decay_s = 0.45f; p.sustain = 0.0f; p.release_s = 0.15f;
            p.filter_mode = SVG_FILTER_LP; p.filter_cutoff_hz = 280.0f; p.filter_q = 1.4f;
            p.filter_env_hz = 1400.0f; p.gain = 0.90f;
            base_hz = 100.0f; gate_ms = 420u;
            break;

        default:
            return -1;
    }

    uint32_t gate_samples = (uint32_t)(((uint64_t)gate_ms * ctx->sample_rate) / 1000u);
    return start_voice_with_patch(ctx, 7u, 0xFFu, base_hz * pitch_scale, gain, gate_samples, &p);
}

void svg_synth_seq_load(
    svg_synth_ctx_t *ctx,
    const svg_synth_seq_step_t *events,
    size_t event_count,
    float bpm,
    uint8_t steps_per_beat,
    uint16_t loop_steps,
    bool loop
) {
    if (!ctx) return;
    if (bpm < 20.0f) bpm = 120.0f;
    if (steps_per_beat == 0u) steps_per_beat = 4u;
    if (loop_steps == 0u) loop_steps = 16u;

    ctx->seq_events = events;
    ctx->seq_event_count = event_count;
    ctx->seq_loop_steps = loop_steps;
    ctx->seq_cur_step = 0u;
    ctx->seq_sample_accum = 0u;
    ctx->seq_loop = loop;
    ctx->seq_playing = false;

    float step_sec = 60.0f / (bpm * (float)steps_per_beat);
    uint32_t sps = (uint32_t)(step_sec * (float)ctx->sample_rate + 0.5f);
    if (sps < 1u) sps = 1u;
    ctx->seq_samples_per_step = sps;
}

void svg_synth_seq_start(svg_synth_ctx_t *ctx) {
    if (!ctx) return;
    ctx->seq_cur_step = 0u;
    ctx->seq_sample_accum = ctx->seq_samples_per_step; /* 初回サンプルで step 0 を即時発火 */
    ctx->seq_playing = (ctx->seq_events != NULL && ctx->seq_event_count > 0u);
}

void svg_synth_seq_stop(svg_synth_ctx_t *ctx) {
    if (!ctx) return;
    ctx->seq_playing = false;
}

static void trigger_seq_step(svg_synth_ctx_t *ctx, uint16_t step) {
    if (!ctx->seq_events) return;
    for (size_t i = 0; i < ctx->seq_event_count; ++i) {
        const svg_synth_seq_step_t *ev = &ctx->seq_events[i];
        if (ev->step < step) continue;
        if (ev->step > step) break;
        float vgain = (float)ev->velocity / 127.0f;
        if (ev->note_midi == 0xFFu) {
            svg_synth_trigger_sfx(ctx, (svg_synth_sfx_preset_t)ev->patch_id, 1.0f, vgain);
        } else if (ev->patch_id < SVG_SYNTH_MAX_PATCHES && ev->velocity > 0u) {
            svg_synth_note_off(ctx, ev->channel, 0xFFu);
            uint32_t gate_samples = (ev->duration_steps > 0u)
                ? ((uint32_t)ev->duration_steps * ctx->seq_samples_per_step)
                : 0u;
            start_voice_with_patch(ctx, ev->channel, ev->note_midi,
                                   svg_synth_midi_to_hz(ev->note_midi),
                                   vgain, gate_samples, &ctx->patches[ev->patch_id]);
        }
    }
}

static inline float next_noise(svg_synth_ctx_t *ctx) {
    uint32_t x = ctx->rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    ctx->rng_state = x;
    return ((float)(int32_t)x) * (1.0f / 2147483648.0f);
}

static float step_voice(svg_synth_ctx_t *ctx, svg_synth_voice_t *v) {
    float dt_sec = ctx->inv_sample_rate;

    /* ゲート終了チェック */
    if (v->gate_samples_left > 0u) {
        v->gate_samples_left--;
        if (v->gate_samples_left == 0u && v->env_stage != SVG_ENV_RELEASE) {
            v->env_stage = SVG_ENV_RELEASE;
        }
    }

    /* ADSR エンベロープ */
    switch (v->env_stage) {
        case SVG_ENV_ATTACK: {
            float atk = (v->patch.attack_s > 1e-4f) ? v->patch.attack_s : 1e-4f;
            v->env_level += dt_sec / atk;
            if (v->env_level >= 1.0f) {
                v->env_level = 1.0f;
                v->env_stage = SVG_ENV_DECAY;
            }
            break;
        }
        case SVG_ENV_DECAY: {
            float dec = (v->patch.decay_s > 1e-4f) ? v->patch.decay_s : 1e-4f;
            v->env_level -= (1.0f - v->patch.sustain) * (dt_sec / dec);
            if (v->env_level <= v->patch.sustain) {
                v->env_level = v->patch.sustain;
                v->env_stage = (v->patch.sustain > 0.001f) ? SVG_ENV_SUSTAIN : SVG_ENV_RELEASE;
            }
            break;
        }
        case SVG_ENV_SUSTAIN:
            v->env_level = v->patch.sustain;
            break;
        case SVG_ENV_RELEASE: {
            float rel = (v->patch.release_s > 1e-4f) ? v->patch.release_s : 1e-4f;
            v->env_level -= dt_sec / rel;
            if (v->env_level <= 0.0005f) {
                v->env_level = 0.0f;
                v->active = false;
                v->env_stage = SVG_ENV_IDLE;
                return 0.0f;
            }
            break;
        }
        default:
            v->active = false;
            return 0.0f;
    }

    /* ピッチスイープ */
    if (v->patch.pitch_slide != 0.0f) {
        v->freq_hz *= (1.0f + v->patch.pitch_slide * dt_sec);
        float min_f = (v->patch.min_freq_hz > 20.0f) ? v->patch.min_freq_hz : 20.0f;
        if (v->freq_hz < min_f) v->freq_hz = min_f;
        float max_f = (float)ctx->sample_rate * 0.45f;
        if (v->freq_hz > max_f) v->freq_hz = max_f;
    }

    /* オシレータ */
    float dt = v->freq_hz * dt_sec;
    float sig = 0.0f;
    switch (v->patch.wave) {
        case SVG_WAVE_SINE:
            sig = fast_sin_phase(v->phase);
            break;
        case SVG_WAVE_SQUARE: {
            float pw = v->patch.pulse_width;
            sig = (v->phase < pw) ? 1.0f : -1.0f;
            sig += poly_blep(v->phase, dt);
            float p2 = v->phase - pw;
            if (p2 < 0.0f) p2 += 1.0f;
            sig -= poly_blep(p2, dt);
            break;
        }
        case SVG_WAVE_SAW:
            sig = 2.0f * v->phase - 1.0f;
            sig -= poly_blep(v->phase, dt);
            break;
        case SVG_WAVE_TRI:
            sig = (v->phase < 0.5f) ? (4.0f * v->phase - 1.0f) : (3.0f - 4.0f * v->phase);
            break;
        case SVG_WAVE_NOISE:
            sig = next_noise(ctx);
            break;
        case SVG_WAVE_FM: {
            float mod = fast_sin_phase(v->fm_phase);
            float idx = v->patch.fm_index * v->fm_env;
            sig = fast_sin_phase(v->phase + mod * idx * (float)(1.0 / (2.0 * M_PI)));
            v->fm_phase += dt * v->patch.fm_ratio;
            if (v->fm_phase >= 1.0f) v->fm_phase -= floorf(v->fm_phase);
            if (v->patch.fm_decay_s > 1e-4f) {
                v->fm_env *= (1.0f - dt_sec / v->patch.fm_decay_s);
                if (v->fm_env < 0.0f) v->fm_env = 0.0f;
            }
            break;
        }
    }

    v->phase += dt;
    if (v->phase >= 1.0f) v->phase -= floorf(v->phase);

    /* Chamberlin SVF フィルタ */
    if (v->patch.filter_mode != SVG_FILTER_OFF) {
        float cutoff = v->patch.filter_cutoff_hz + v->patch.filter_env_hz * v->env_level;
        float max_cut = (float)ctx->sample_rate * 0.30f;
        cutoff = clampf_s(cutoff, 30.0f, max_cut);
        float f = 2.0f * fast_sin_phase(cutoff * dt_sec * 0.5f);
        float q_inv = 1.0f / clampf_s(v->patch.filter_q, 0.7f, 6.0f);
        float high = sig - v->svf_low - q_inv * v->svf_band;
        v->svf_band += f * high;
        v->svf_low  += f * v->svf_band;
        if (v->patch.filter_mode == SVG_FILTER_LP) sig = v->svf_low;
        else if (v->patch.filter_mode == SVG_FILTER_BP) sig = v->svf_band;
        else if (v->patch.filter_mode == SVG_FILTER_HP) sig = high;
    }

    return sig * v->env_level * v->patch.gain * v->velocity_gain;
}

void svg_synth_render_i16(
    svg_synth_ctx_t *ctx,
    int16_t *out_pcm,
    size_t frames,
    bool stereo
) {
    if (!ctx || !out_pcm || frames == 0u) return;

    /* 超小型 8Ω スピーカーのびびり防止用 1次 HPF (約 80 Hz) 係数 */
    float dc_r = 1.0f - (2.0f * (float)M_PI * 80.0f * ctx->inv_sample_rate);
    if (dc_r < 0.85f) dc_r = 0.85f;
    if (dc_r > 0.998f) dc_r = 0.998f;

    for (size_t n = 0; n < frames; ++n) {
        /* シーケンサステップ進行 */
        if (ctx->seq_playing) {
            ctx->seq_sample_accum++;
            if (ctx->seq_sample_accum >= ctx->seq_samples_per_step) {
                ctx->seq_sample_accum = 0u;
                trigger_seq_step(ctx, ctx->seq_cur_step);
                ctx->seq_cur_step++;
                if (ctx->seq_cur_step >= ctx->seq_loop_steps) {
                    if (ctx->seq_loop) {
                        ctx->seq_cur_step = 0u;
                    } else {
                        ctx->seq_playing = false;
                    }
                }
            }
        }

        /* 全アクティブボイスをミックス */
        float mix = 0.0f;
        for (uint32_t i = 0; i < SVG_SYNTH_MAX_VOICES; ++i) {
            if (ctx->voices[i].active) {
                mix += step_voice(ctx, &ctx->voices[i]);
            }
        }

        /* ゼロヒープ・リングバッファディレイ */
        if (ctx->delay_mix > 0.001f || ctx->delay_feedback > 0.001f) {
            uint32_t ridx = (ctx->delay_write_idx + SVG_SYNTH_DELAY_BUF_LEN - ctx->delay_samples) & (SVG_SYNTH_DELAY_BUF_LEN - 1u);
            float delayed = (float)ctx->delay_buf[ridx] * (1.0f / 32768.0f);
            float to_buf = clampf_s(mix + delayed * ctx->delay_feedback, -1.0f, 1.0f);
            ctx->delay_buf[ctx->delay_write_idx] = (int16_t)(to_buf * 32767.0f);
            ctx->delay_write_idx = (ctx->delay_write_idx + 1u) & (SVG_SYNTH_DELAY_BUF_LEN - 1u);
            mix += delayed * ctx->delay_mix;
        }

        /* DC / 超低域カット */
        if (ctx->dc_block_enable) {
            float y = mix - ctx->dc_x1 + dc_r * ctx->dc_y1;
            ctx->dc_x1 = mix;
            ctx->dc_y1 = y;
            mix = y;
        }

        /* マスターゲイン & ソフトクリップ */
        float out_f = soft_clip(mix * ctx->master_gain);
        int32_t s = (int32_t)(out_f * 32767.0f);
        if (s > 32767) s = 32767;
        if (s < -32767) s = -32767;
        int16_t sample = (int16_t)s;

        if (stereo) {
            out_pcm[n * 2u]      = sample;
            out_pcm[n * 2u + 1u] = sample;
        } else {
            out_pcm[n] = sample;
        }
        ctx->total_samples++;
    }
}

uint32_t svg_synth_get_time_ms(const svg_synth_ctx_t *ctx) {
    if (!ctx || ctx->sample_rate == 0u) return 0u;
    return (uint32_t)((ctx->total_samples * 1000ULL) / (uint64_t)ctx->sample_rate);
}

uint64_t svg_synth_get_sample_count(const svg_synth_ctx_t *ctx) {
    return ctx ? ctx->total_samples : 0ULL;
}
