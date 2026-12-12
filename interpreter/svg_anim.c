#include "svg_anim.h"
#include "ir_framing.h"
#include <string.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static q16_16_t anim_clamp_q16(float f) {
    if (f > 32767.0f) f = 32767.0f;
    if (f < -32767.0f) f = -32767.0f;
    return FLOAT_TO_Q16_16(f);
}

static uint8_t clamp_u8(float f) {
    if (f <= 0.0f) return 0u;
    if (f >= 255.0f) return 255u;
    return (uint8_t)(f + 0.5f);
}

static void mat_mul(const float A[6], const float B[6], float out[6]) {
    float r[6];
    r[0] = A[0] * B[0] + A[2] * B[1];
    r[1] = A[1] * B[0] + A[3] * B[1];
    r[2] = A[0] * B[2] + A[2] * B[3];
    r[3] = A[1] * B[2] + A[3] * B[3];
    r[4] = A[0] * B[4] + A[2] * B[5] + A[4];
    r[5] = A[1] * B[4] + A[3] * B[5] + A[5];
    memcpy(out, r, sizeof(r));
}

static void mat_to_ir(const float m[6], ir_matrix2d_t *out) {
    out->a  = anim_clamp_q16(m[0]);
    out->b  = anim_clamp_q16(m[1]);
    out->c  = anim_clamp_q16(m[2]);
    out->d  = anim_clamp_q16(m[3]);
    out->tx = anim_clamp_q16(m[4]);
    out->ty = anim_clamp_q16(m[5]);
}

/* 3次ベジェイージング (0,0)-(x1,y1)-(x2,y2)-(1,1) の Bx(s)=t を Newton-Raphson + 二分法で解く */
static float eval_cubic_spline(float t, float x1, float y1, float x2, float y2) {
    if (t <= 0.0f) return 0.0f;
    if (t >= 1.0f) return 1.0f;
    float s = t;
    float lo = 0.0f, hi = 1.0f;
    for (int i = 0; i < 8; ++i) {
        float inv = 1.0f - s;
        float bx = 3.0f * inv * inv * s * x1 + 3.0f * inv * s * s * x2 + s * s * s;
        float err = bx - t;
        if (fabsf(err) < 1e-5f) break;
        if (err < 0.0f) lo = s; else hi = s;
        float dbx = 3.0f * inv * inv * x1 + 6.0f * inv * s * (x2 - x1) + 3.0f * s * s * (1.0f - x2);
        if (fabsf(dbx) > 1e-5f) {
            float ns = s - err / dbx;
            if (ns > lo && ns < hi) {
                s = ns;
                continue;
            }
        }
        s = 0.5f * (lo + hi);
    }
    float inv = 1.0f - s;
    return 3.0f * inv * inv * s * y1 + 3.0f * inv * s * s * y2 + s * s * s;
}

/* Issue #41: トラックの有効継続時間 (ms)。無期限なら < 0.0f、無効なら 0.0f */
static float compute_track_active_dur(const svg_anim_track_t *tr) {
    if (tr->is_set) {
        return (tr->dur_ms > 0.0f) ? tr->dur_ms : -1.0f;
    }
    if (tr->dur_ms <= 0.0f) return 0.0f;
    float rc_dur = tr->repeat_indefinite ? -1.0f : (tr->dur_ms * tr->repeat_count);
    float rd_dur = tr->repeat_dur_ms;
    if (rd_dur == 0.0f) {
        return rc_dur;
    }
    if (rd_dur < 0.0f) {
        return (tr->has_repeat_count && !tr->repeat_indefinite) ? rc_dur : -1.0f;
    }
    if (tr->has_repeat_count && !tr->repeat_indefinite && rc_dur < rd_dur) {
        return rc_dur;
    }
    return rd_dur;
}

static bool eval_track(const svg_anim_track_t *tr, float t_ms, float out_v[4]) {
    if (!tr || tr->key_count == 0u || tr->begin_count == 0u) return false;

    /* Issue #41: 複数開始時刻 (0s;2s) — t_ms 以下の最も新しい開始時刻を採用 */
    int bi = -1;
    for (uint8_t i = 0u; i < tr->begin_count; ++i) {
        if (tr->begin_times[i] <= t_ms) bi = (int)i;
        else break;
    }
    if (bi < 0) return false;

    float elapsed = t_ms - tr->begin_times[bi];
    if (tr->is_set) {
        if (tr->dur_ms <= 0.0f || elapsed < tr->dur_ms || tr->fill_freeze) {
            memcpy(out_v, tr->vals[0], sizeof(float) * 4u);
            return true;
        }
        return false;
    }

    if (tr->dur_ms <= 0.0f) return false;

    float active_dur = compute_track_active_dur(tr);
    if (active_dur == 0.0f) return false;

    float u = 0.0f;
    int iter = 0;
    if (active_dur > 0.0f && elapsed >= active_dur) {
        if (!tr->fill_freeze) return false;
        float reps = active_dur / tr->dur_ms;
        float frac_rep = fmodf(reps, 1.0f);
        if (frac_rep < 1e-5f || frac_rep > 1.0f - 1e-5f) {
            u = 1.0f;
            iter = (int)floorf(reps + 0.5f) - 1;
            if (iter < 0) iter = 0;
        } else {
            u = frac_rep;
            iter = (int)floorf(reps);
        }
    } else {
        float reps = elapsed / tr->dur_ms;
        iter = (int)floorf(reps);
        if (iter < 0) iter = 0;
        u = fmodf(elapsed, tr->dur_ms) / tr->dur_ms;
    }

    uint8_t last = (uint8_t)(tr->key_count - 1u);
    if (tr->key_count == 1u) {
        memcpy(out_v, tr->vals[0], sizeof(float) * 4u);
    } else if (u <= tr->key_times[0]) {
        memcpy(out_v, tr->vals[0], sizeof(float) * 4u);
    } else if (u >= tr->key_times[last]) {
        memcpy(out_v, tr->vals[last], sizeof(float) * 4u);
    } else {
        uint8_t seg = 0u;
        for (uint8_t i = 0u; i < last; ++i) {
            if (u >= tr->key_times[i] && u <= tr->key_times[i + 1u]) {
                seg = i;
                break;
            }
        }
        if (tr->calc_mode == SVG_ANIM_CALC_DISCRETE) {
            memcpy(out_v, tr->vals[seg], sizeof(float) * 4u);
        } else {
            float t0 = tr->key_times[seg];
            float t1 = tr->key_times[seg + 1u];
            float span = t1 - t0;
            float frac = (span > 1e-6f) ? ((u - t0) / span) : 1.0f;
            if (frac < 0.0f) frac = 0.0f;
            if (frac > 1.0f) frac = 1.0f;
            if (tr->calc_mode == SVG_ANIM_CALC_SPLINE) {
                frac = eval_cubic_spline(frac,
                                         tr->splines[seg][0], tr->splines[seg][1],
                                         tr->splines[seg][2], tr->splines[seg][3]);
            }
            for (int k = 0; k < 4; ++k) {
                out_v[k] = tr->vals[seg][k] + (tr->vals[seg + 1u][k] - tr->vals[seg][k]) * frac;
            }
        }
    }

    /* Issue #41: accumulate="sum" — 2 周目以降は周回数 * 最終値を加算 */
    if (tr->accumulate_sum && iter > 0 &&
        tr->prop != SVG_ANIM_ATTR_VISIBILITY &&
        tr->prop != SVG_ANIM_MOTION) {
        int max_k = (tr->prop == SVG_ANIM_XFORM_ROTATE) ? 1 : 4;
        for (int k = 0; k < max_k; ++k) {
            out_v[k] += (float)iter * tr->vals[last][k];
        }
    }
    return true;
}

/* Issue #42: モーションパス上の弧長パラメータ u ∈ [0,1] の位置と接線角 (rad) を評価 */
static bool eval_motion_path(
    const svg_anim_motion_path_t *mp,
    float u,
    float *out_x,
    float *out_y,
    float *out_angle_rad
) {
    if (!mp || mp->pt_count == 0u) return false;
    if (mp->pt_count == 1u || mp->total_len <= 1e-6f) {
        *out_x = mp->x[0];
        *out_y = mp->y[0];
        *out_angle_rad = 0.0f;
        return true;
    }
    if (u < 0.0f) u = 0.0f;
    if (u > 1.0f) u = 1.0f;

    float target = u * mp->total_len;
    uint16_t seg = (uint16_t)(mp->pt_count - 2u);
    if (u < 1.0f) {
        for (uint16_t i = 0u; i + 1u < mp->pt_count; ++i) {
            if (target <= mp->cum_len[i + 1u]) {
                seg = i;
                break;
            }
        }
    }

    float l0 = mp->cum_len[seg];
    float l1 = mp->cum_len[seg + 1u];
    float span = l1 - l0;
    float frac = (span > 1e-6f) ? ((target - l0) / span) : 0.0f;
    if (frac < 0.0f) frac = 0.0f;
    if (frac > 1.0f) frac = 1.0f;

    *out_x = mp->x[seg] + (mp->x[seg + 1u] - mp->x[seg]) * frac;
    *out_y = mp->y[seg] + (mp->y[seg + 1u] - mp->y[seg]) * frac;

    float dx = mp->x[seg + 1u] - mp->x[seg];
    float dy = mp->y[seg + 1u] - mp->y[seg];
    if (dx * dx + dy * dy <= 1e-10f) {
        for (uint16_t i = seg + 1u; i + 1u < mp->pt_count; ++i) {
            dx = mp->x[i + 1u] - mp->x[i];
            dy = mp->y[i + 1u] - mp->y[i];
            if (dx * dx + dy * dy > 1e-10f) break;
        }
        if (dx * dx + dy * dy <= 1e-10f) {
            for (int i = (int)seg - 1; i >= 0; --i) {
                dx = mp->x[i + 1] - mp->x[i];
                dy = mp->y[i + 1] - mp->y[i];
                if (dx * dx + dy * dy > 1e-10f) break;
            }
        }
    }
    *out_angle_rad = (dx * dx + dy * dy > 1e-10f) ? atan2f(dy, dx) : 0.0f;
    return true;
}

static void build_xform_from_track(const svg_anim_track_t *tr, const float v[4], float out[6]) {
    out[0] = 1.0f; out[1] = 0.0f; out[2] = 0.0f; out[3] = 1.0f; out[4] = 0.0f; out[5] = 0.0f;
    switch (tr->prop) {
        case SVG_ANIM_XFORM_TRANSLATE:
            out[4] = v[0];
            out[5] = (tr->val_arity >= 2u) ? v[1] : 0.0f;
            break;
        case SVG_ANIM_XFORM_ROTATE: {
            float rad = v[0] * (float)(M_PI / 180.0);
            float c = cosf(rad), s = sinf(rad);
            out[0] = c;  out[1] = s;
            out[2] = -s; out[3] = c;
            if (tr->val_arity >= 3u) {
                float cx = v[1], cy = v[2];
                out[4] = cx - c * cx + s * cy;
                out[5] = cy - s * cx - c * cy;
            }
            break;
        }
        case SVG_ANIM_XFORM_SCALE:
            out[0] = v[0];
            out[3] = (tr->val_arity >= 2u) ? v[1] : v[0];
            break;
        case SVG_ANIM_XFORM_SKEWX:
            out[2] = tanf(v[0] * (float)(M_PI / 180.0));
            break;
        case SVG_ANIM_XFORM_SKEWY:
            out[1] = tanf(v[0] * (float)(M_PI / 180.0));
            break;
        default:
            break;
    }
}

void svg_anim_timeline_reset(svg_anim_timeline_t *tl) {
    if (!tl) return;
    tl->node_count = 0u;
    tl->track_count = 0u;
    tl->motion_path_count = 0u;
    tl->packet_seq = 0u;
    tl->dropped_nodes = 0u;
    tl->dropped_tracks = 0u;
    tl->dropped_keys = 0u;
}

bool svg_anim_eval_node(
    const svg_anim_timeline_t *tl,
    size_t node_idx,
    float t_ms,
    ir_matrix2d_t *out_xform,
    ir_node_style_payload_t *out_style
) {
    if (!tl || node_idx >= tl->node_count) return false;
    const svg_anim_node_t *nd = &tl->nodes[node_idx];

    float local_m[6];
    memcpy(local_m, nd->local_xform, sizeof(local_m));
    float motion_m[6] = { 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f };
    bool  has_motion = false;
    float pos_dx = 0.0f, pos_dy = 0.0f;
    float cur_r = nd->base_r;
    float cur_w = nd->base_w;
    float cur_h = nd->base_h;
    bool  has_r = false, has_w = false, has_h = false;

    uint32_t fill_rgba = nd->base_fill_rgba;
    uint32_t stroke_rgba = nd->base_stroke_rgba;
    float    stroke_width = nd->base_stroke_width;
    float    opacity = nd->base_opacity;
    float    fill_opacity = nd->base_fill_opacity;
    float    stroke_opacity = nd->base_stroke_opacity;
    bool     has_fill = nd->has_fill;
    bool     has_stroke = nd->has_stroke;
    bool     visible = nd->base_visible;

    for (size_t i = 0; i < tl->track_count; ++i) {
        const svg_anim_track_t *tr = &tl->tracks[i];
        if ((size_t)tr->node_idx != node_idx) continue;

        float v[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        if (!eval_track(tr, t_ms, v)) continue;

        switch (tr->prop) {
            case SVG_ANIM_XFORM_TRANSLATE:
            case SVG_ANIM_XFORM_ROTATE:
            case SVG_ANIM_XFORM_SCALE:
            case SVG_ANIM_XFORM_SKEWX:
            case SVG_ANIM_XFORM_SKEWY: {
                float am[6];
                build_xform_from_track(tr, v, am);
                if (tr->additive_sum) {
                    mat_mul(local_m, am, local_m);
                } else {
                    memcpy(local_m, am, sizeof(local_m));
                }
                break;
            }
            case SVG_ANIM_MOTION: {
                if (tr->motion_path_idx >= 0 &&
                    (size_t)tr->motion_path_idx < tl->motion_path_count) {
                    float mx = 0.0f, my = 0.0f, ang = 0.0f;
                    if (eval_motion_path(&tl->motion_paths[tr->motion_path_idx], v[0], &mx, &my, &ang)) {
                        float rot_rad = 0.0f;
                        if (tr->motion_rot_mode == SVG_ANIM_ROT_AUTO) {
                            rot_rad = ang;
                        } else if (tr->motion_rot_mode == SVG_ANIM_ROT_AUTO_REVERSE) {
                            rot_rad = ang + (float)M_PI;
                        } else if (tr->motion_rot_mode == SVG_ANIM_ROT_FIXED) {
                            rot_rad = tr->motion_rot_deg * (float)(M_PI / 180.0);
                        }
                        float c = cosf(rot_rad), s = sinf(rot_rad);
                        float mm[6] = { c, s, -s, c, mx, my };
                        if (has_motion && tr->additive_sum) {
                            mat_mul(motion_m, mm, motion_m);
                        } else {
                            memcpy(motion_m, mm, sizeof(mm));
                        }
                        has_motion = true;
                    }
                }
                break;
            }
            case SVG_ANIM_ATTR_X:
                pos_dx = tr->additive_sum ? (pos_dx + v[0]) : (v[0] - nd->base_pos_x);
                break;
            case SVG_ANIM_ATTR_Y:
                pos_dy = tr->additive_sum ? (pos_dy + v[0]) : (v[0] - nd->base_pos_y);
                break;
            case SVG_ANIM_ATTR_R:
                cur_r = tr->additive_sum ? (cur_r + v[0]) : v[0];
                if (cur_r < 0.0f) cur_r = 0.0f;
                has_r = true;
                break;
            case SVG_ANIM_ATTR_WIDTH:
                cur_w = tr->additive_sum ? (cur_w + v[0]) : v[0];
                if (cur_w < 0.0f) cur_w = 0.0f;
                has_w = true;
                break;
            case SVG_ANIM_ATTR_HEIGHT:
                cur_h = tr->additive_sum ? (cur_h + v[0]) : v[0];
                if (cur_h < 0.0f) cur_h = 0.0f;
                has_h = true;
                break;
            case SVG_ANIM_ATTR_FILL: {
                uint8_t r = clamp_u8(v[0]), g = clamp_u8(v[1]), b = clamp_u8(v[2]), a = clamp_u8(v[3]);
                fill_rgba = ((uint32_t)r << 24) | ((uint32_t)g << 16) | ((uint32_t)b << 8) | (uint32_t)a;
                has_fill = true;
                break;
            }
            case SVG_ANIM_ATTR_STROKE: {
                uint8_t r = clamp_u8(v[0]), g = clamp_u8(v[1]), b = clamp_u8(v[2]), a = clamp_u8(v[3]);
                stroke_rgba = ((uint32_t)r << 24) | ((uint32_t)g << 16) | ((uint32_t)b << 8) | (uint32_t)a;
                has_stroke = true;
                break;
            }
            case SVG_ANIM_ATTR_STROKE_WIDTH:
                stroke_width = (v[0] < 0.0f) ? 0.0f : v[0];
                break;
            case SVG_ANIM_ATTR_OPACITY:
                opacity = (v[0] < 0.0f) ? 0.0f : ((v[0] > 1.0f) ? 1.0f : v[0]);
                break;
            case SVG_ANIM_ATTR_FILL_OPACITY:
                fill_opacity = (v[0] < 0.0f) ? 0.0f : ((v[0] > 1.0f) ? 1.0f : v[0]);
                break;
            case SVG_ANIM_ATTR_STROKE_OPACITY:
                stroke_opacity = (v[0] < 0.0f) ? 0.0f : ((v[0] > 1.0f) ? 1.0f : v[0]);
                break;
            case SVG_ANIM_ATTR_VISIBILITY:
                visible = (v[0] >= 0.5f);
                break;
            default:
                break;
        }
    }

    if (out_xform) {
        /* SVG 1.1 §19.2.12: animateMotion の補足変換は transform / animateTransform に右乗算 */
        if (has_motion) {
            mat_mul(local_m, motion_m, local_m);
        }
        if (pos_dx != 0.0f || pos_dy != 0.0f) {
            float tm[6] = { 1.0f, 0.0f, 0.0f, 1.0f, pos_dx, pos_dy };
            mat_mul(local_m, tm, local_m);
        }
        /* Issue #42: <circle r> の中心固定スケーリング */
        if (nd->geom_ref_r > 0.0f && (has_r || nd->base_r != nd->geom_ref_r)) {
            float sr = cur_r / nd->geom_ref_r;
            float ox = nd->base_pos_x, oy = nd->base_pos_y;
            float sm[6] = { sr, 0.0f, 0.0f, sr, ox * (1.0f - sr), oy * (1.0f - sr) };
            mat_mul(local_m, sm, local_m);
        }
        /* Issue #42: <rect width/height> の左上原点固定スケーリング */
        if ((nd->geom_ref_w > 0.0f && (has_w || nd->base_w != nd->geom_ref_w)) ||
            (nd->geom_ref_h > 0.0f && (has_h || nd->base_h != nd->geom_ref_h))) {
            float sx = (nd->geom_ref_w > 0.0f) ? (cur_w / nd->geom_ref_w) : 1.0f;
            float sy = (nd->geom_ref_h > 0.0f) ? (cur_h / nd->geom_ref_h) : 1.0f;
            float ox = nd->base_pos_x, oy = nd->base_pos_y;
            float sm[6] = { sx, 0.0f, 0.0f, sy, ox * (1.0f - sx), oy * (1.0f - sy) };
            mat_mul(local_m, sm, local_m);
        }
        float final_m[6];
        mat_mul(nd->parent_xform, local_m, final_m);
        mat_to_ir(final_m, out_xform);
    }

    if (out_style) {
        memset(out_style, 0, sizeof(*out_style));
        uint16_t smask = nd->anim_style_mask;
        /* opacity アニメ時は IR_STYLE_MASK_OPACITY で乗算適用するため、fill/stroke 側には重複乗算しない */
        float paint_op = (smask & IR_STYLE_MASK_OPACITY) ? 1.0f : (nd->parent_opacity * opacity);
        uint32_t eff_fill = 0u;
        if (has_fill) {
            uint8_t base_a = (uint8_t)(fill_rgba & 0xFFu);
            uint8_t eff_a = clamp_u8((float)base_a * paint_op * fill_opacity);
            eff_fill = (fill_rgba & 0xFFFFFF00u) | (uint32_t)eff_a;
        }
        uint32_t eff_stroke = 0u;
        if (has_stroke) {
            uint8_t base_a = (uint8_t)(stroke_rgba & 0xFFu);
            uint8_t eff_a = clamp_u8((float)base_a * paint_op * stroke_opacity);
            eff_stroke = (stroke_rgba & 0xFFFFFF00u) | (uint32_t)eff_a;
        }
        out_style->node_id = nd->node_id;
        out_style->mask = smask;
        out_style->fill_rgba = eff_fill;
        out_style->stroke_rgba = eff_stroke;
        out_style->stroke_width = anim_clamp_q16(stroke_width * nd->stroke_scale);
        out_style->opacity_u8 = clamp_u8(nd->parent_opacity * opacity * 255.0f);
        out_style->visible = visible ? 1u : 0u;
        out_style->reserved = 0u;
    }
    return true;
}

static void path_add_term(ir_node_path_payload_t *p, uint8_t key, float weight) {
    q16_16_t w = anim_clamp_q16(weight);
    if (key == 0u || key == 0xFFu || w == 0) return;
    for (uint8_t i = 0u; i < p->term_count; ++i) {
        if (p->key[i] == key) {
            p->weight[i] += w; /* 同じ形どうしの補間 (1-f, f)。合計は 1 以下 */
            return;
        }
    }
    if (p->term_count >= IR_MORPH_MAX_TERMS) return;
    p->key[p->term_count] = key;
    p->weight[p->term_count++] = w;
}

bool svg_anim_eval_node_path(
    const svg_anim_timeline_t *tl,
    size_t node_idx,
    float t_ms,
    ir_node_path_payload_t *out_path
) {
    if (!tl || !out_path || node_idx >= tl->node_count) return false;
    const svg_anim_node_t *nd = &tl->nodes[node_idx];
    if (!nd->has_path_anim) return false;
    if (nd->is_filter) {
        memset(out_path, 0, sizeof(*out_path));
        out_path->node_id = nd->node_id;
        for (size_t i = 0; i < tl->track_count; ++i) {
            const svg_anim_track_t *tr = &tl->tracks[i];
            float v[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
            if ((size_t)tr->node_idx != node_idx || !eval_track(tr, t_ms, v)) continue;
            uint8_t k = 0u;
            while (k < out_path->term_count && out_path->key[k] != tr->filter_key) k++;
            if (k >= IR_MORPH_MAX_TERMS) continue;
            if (k == out_path->term_count) out_path->term_count++;
            out_path->key[k] = tr->filter_key;
            out_path->weight[k] = anim_clamp_q16(v[0]);
        }
        return true;
    }

    uint8_t shape_a = 0u, shape_b = 0u;
    float   shape_f = 0.0f;
    float   geom[SVG_ANIM_GEOM_ATTRS];
    memcpy(geom, nd->base_geom, sizeof(geom));
    float   dash_offset = nd->base_dash_offset;

    for (size_t i = 0; i < tl->track_count; ++i) {
        const svg_anim_track_t *tr = &tl->tracks[i];
        if ((size_t)tr->node_idx != node_idx || tr->prop < SVG_ANIM_PATH_SHAPE) continue;
        float v[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        if (!eval_track(tr, t_ms, v)) continue;
        if (tr->prop == SVG_ANIM_PATH_SHAPE) {
            /* vals[k] = { k, 形の番号 }。v[0] の整数部が区間、小数部が補間の割合 */
            uint8_t last = (uint8_t)(tr->key_count - 1u);
            uint8_t k = (v[0] > 0.0f) ? (uint8_t)v[0] : 0u;
            if (k > last) k = last;
            shape_a = (uint8_t)tr->vals[k][1];
            shape_b = (k < last) ? (uint8_t)tr->vals[k + 1u][1] : shape_a;
            shape_f = v[0] - (float)k;
            if (shape_f < 0.0f || k == last) shape_f = 0.0f;
        } else if (tr->prop == SVG_ANIM_PATH_DASHOFFSET) {
            dash_offset = tr->additive_sum ? (dash_offset + v[0]) : v[0];
        } else {
            float *g = &geom[tr->prop - SVG_ANIM_PATH_X1];
            *g = tr->additive_sum ? (*g + v[0]) : v[0];
            if (tr->prop >= SVG_ANIM_PATH_RX && *g < 0.0f) *g = 0.0f;
        }
    }

    memset(out_path, 0, sizeof(*out_path));
    out_path->node_id = nd->node_id;
    path_add_term(out_path, shape_a, 1.0f - shape_f);
    path_add_term(out_path, shape_b, shape_f);
    for (uint8_t i = 0u; i < SVG_ANIM_GEOM_ATTRS; ++i) {
        path_add_term(out_path, nd->geom_key[i], geom[i] - nd->base_geom[i]);
    }
    if (nd->has_dash) {
        out_path->flags |= IR_PATH_FLAG_DASH_OFFSET;
        out_path->dash_offset = anim_clamp_q16(dash_offset * nd->dash_scale);
    }
    return true;
}

int svg_anim_step(
    svg_anim_timeline_t *tl,
    float t_ms,
    bool force_all,
    bool send_commit,
    uint8_t *pkt_scratch,
    size_t pkt_scratch_cap,
    svg_anim_packet_sink_fn sink,
    void *user_arg
) {
    if (!tl || !pkt_scratch || pkt_scratch_cap < sizeof(ir_packet_header_t) + sizeof(ir_node_xform_payload_t) || !sink) {
        return -1;
    }

    int sent = 0;
    for (size_t i = 0; i < tl->node_count; ++i) {
        svg_anim_node_t *nd = &tl->nodes[i];
        ir_matrix2d_t xf;
        ir_node_style_payload_t st;
        if (!svg_anim_eval_node(tl, i, t_ms, &xf, &st)) return -1;

        if (nd->has_xform_anim) {
            if (force_all || !nd->has_emitted_xform || memcmp(&xf, &nd->last_xform, sizeof(xf)) != 0) {
                ir_node_xform_payload_t payload;
                payload.node_id = nd->node_id;
                payload.reserved = 0u;
                payload.transform = xf;
                size_t plen = ir_packet_pack(pkt_scratch, pkt_scratch_cap,
                                             IR_PKT_NODE_XFORM, tl->packet_seq++,
                                             (const uint8_t *)&payload, sizeof(payload));
                if (plen == 0u || !sink(pkt_scratch, plen, user_arg)) return -1;
                nd->last_xform = xf;
                nd->has_emitted_xform = true;
                sent++;
            }
        }

        if (nd->has_style_anim) {
            if (force_all || !nd->has_emitted_style || memcmp(&st, &nd->last_style, sizeof(st)) != 0) {
                size_t plen = ir_packet_pack(pkt_scratch, pkt_scratch_cap,
                                             IR_PKT_NODE_STYLE, tl->packet_seq++,
                                             (const uint8_t *)&st, sizeof(st));
                if (plen == 0u || !sink(pkt_scratch, plen, user_arg)) return -1;
                nd->last_style = st;
                nd->has_emitted_style = true;
                sent++;
            }
        }

        ir_node_path_payload_t pp;
        if (svg_anim_eval_node_path(tl, i, t_ms, &pp)) {
            if (force_all || !nd->has_emitted_path || memcmp(&pp, &nd->last_path, sizeof(pp)) != 0) {
                size_t plen = ir_packet_pack(pkt_scratch, pkt_scratch_cap,
                                             IR_PKT_NODE_PATH, tl->packet_seq++,
                                             (const uint8_t *)&pp, sizeof(pp));
                if (plen == 0u || !sink(pkt_scratch, plen, user_arg)) return -1;
                nd->last_path = pp;
                nd->has_emitted_path = true;
                sent++;
            }
        }
    }

    if (send_commit && (sent > 0 || force_all)) {
        size_t plen = ir_packet_pack(pkt_scratch, pkt_scratch_cap,
                                     IR_PKT_FRAME_COMMIT, tl->packet_seq++,
                                     NULL, 0u);
        if (plen == 0u || !sink(pkt_scratch, plen, user_arg)) return -1;
        sent++;
    }
    return sent;
}
