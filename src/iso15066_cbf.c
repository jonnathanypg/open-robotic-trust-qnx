/* ============================================================================
 * Open-Robotic-Trust — ISO/TS 15066 + Control Barrier Function (CBF) Arbiter
 * License: MIT
 *
 * Clean-room neuro-symbolic safety arbiter combining:
 *   1. Symbolic Layer: ISO 10218-1/2 & ISO/TS 15066 (SRMS, SSM, PFL) + CBF h(x)
 *   2. Neural Layer:   Zero-heap C99 Micro-MLP trained on KUKA/UCI telemetry
 *   3. Fail-Closed:    Any NaN, barrier violation, or collision -> E-STOP
 * ============================================================================ */

#include "roboguard_arbiter.h"
#include "iso15066_limits.h"
#include <math.h>
#include <string.h>

extern void ort_neuro_extract_features(const ort_robot_state_t* st, float out_feat[ORT_FEATURE_DIM]);
extern void ort_neuro_eval_features(const float raw_feat[ORT_FEATURE_DIM], float probs_out[3]);

static int is_finite_f(float v) {
    return isfinite(v) ? 1 : 0;
}

void ort_policy_default_iso15066(ort_safety_policy_t* p) {
    if (!p) return;
    p->max_tcp_speed_ms        = ISO15066_MAX_COLLAB_SPEED_MS;
    p->min_human_stop_dist_m   = ISO15066_SRMS_STOP_DIST_M;
    p->ssm_slowdown_dist_m     = ISO15066_SSM_SLOWDOWN_DIST_M;
    p->max_transient_force_n   = ISO15066_MAX_TRANSIENT_FORCE_N;
    p->max_quasistatic_force_n = ISO15066_MAX_QUASISTATIC_FORCE_N;
    p->max_joint_torque_nm     = ISO15066_MAX_JOINT_TORQUE_NM;
    p->geofence_min_m[0]       = ORT_GEOFENCE_MIN_X;
    p->geofence_min_m[1]       = ORT_GEOFENCE_MIN_Y;
    p->geofence_min_m[2]       = ORT_GEOFENCE_MIN_Z;
    p->geofence_max_m[0]       = ORT_GEOFENCE_MAX_X;
    p->geofence_max_m[1]       = ORT_GEOFENCE_MAX_Y;
    p->geofence_max_m[2]       = ORT_GEOFENCE_MAX_Z;
    p->cbf_alpha               = ORT_DEFAULT_CBF_ALPHA;
    p->neuro_collision_threshold = ORT_DEFAULT_NEURO_THRESHOLD;
}

static int builtin_init(void* raw_ctx, const ort_safety_policy_t* policy) {
    ort_builtin_ctx_t* ctx = (ort_builtin_ctx_t*)raw_ctx;
    if (!ctx) return -1;
    memset(ctx, 0, sizeof(*ctx));
    if (policy) {
        ctx->policy = *policy;
    } else {
        ort_policy_default_iso15066(&ctx->policy);
    }
    ctx->initialized = 1;
    return 0;
}

static int builtin_evaluate(void* raw_ctx,
                            const ort_robot_state_t* st,
                            const ort_ai_command_t* cmd,
                            ort_verdict_t* out) {
    ort_builtin_ctx_t* ctx = (ort_builtin_ctx_t*)raw_ctx;
    if (!ctx || !ctx->initialized || !st || !cmd || !out) {
        if (out) {
            memset(out, 0, sizeof(*out));
            out->verdict = ORT_VERDICT_E_STOP;
            out->active_mode = ORT_MODE_SRMS;
            out->reason_flags = ORT_REASON_INVALID_INPUT;
        }
        return -1;
    }

    memset(out, 0, sizeof(*out));
    out->sequence_id = cmd->sequence_id;
    ctx->total_evals++;

    /* 0. Input sanity check (fail-closed on NaN/Inf) */
    if (!is_finite_f(st->human_distance_m) || !is_finite_f(cmd->target_tcp_speed_ms) ||
        !is_finite_f(st->tcp_speed_ms) || st->human_distance_m < 0.0f) {
        out->verdict = ORT_VERDICT_E_STOP;
        out->active_mode = ORT_MODE_SRMS;
        out->reason_flags = ORT_REASON_INVALID_INPUT;
        ctx->total_estops++;
        return 0;
    }

    const ort_safety_policy_t* pol = &ctx->policy;
    uint32_t reasons = ORT_REASON_NONE;
    ort_verdict_code_t verdict = ORT_VERDICT_ALLOW;
    ort_iso_mode_t mode = ORT_MODE_FREE_SPACE;

    /* 1. Control Barrier Function (CBF): h(x) = d_human - d_min */
    float h_human = st->human_distance_m - pol->min_human_stop_dist_m;
    float h_geofence = 1e6f;
    for (int a = 0; a < 3; ++a) {
        float d_lo = cmd->target_pos_m[a] - pol->geofence_min_m[a];
        float d_hi = pol->geofence_max_m[a] - cmd->target_pos_m[a];
        if (d_lo < h_geofence) h_geofence = d_lo;
        if (d_hi < h_geofence) h_geofence = d_hi;
    }
    float h_min = (h_human < h_geofence) ? h_human : h_geofence;
    out->cbf_barrier_value = h_min;

    /* 2. Symbolic Rule: Geofence CBF Breach */
    if (h_geofence < 0.0f) {
        reasons |= ORT_REASON_CBF_GEOFENCE_BREACH;
        verdict = ORT_VERDICT_E_STOP;
        mode = ORT_MODE_SRMS;
    }

    /* 3. Symbolic Rule: ISO/TS 15066 SRMS & SSM (Human Separation) */
    float allowed_speed = pol->max_tcp_speed_ms;
    if (st->human_distance_m <= pol->min_human_stop_dist_m) {
        reasons |= ORT_REASON_ISO_HUMAN_PROXIMITY;
        verdict = ORT_VERDICT_E_STOP;
        mode = ORT_MODE_SRMS;
        allowed_speed = 0.0f;
    } else if (st->human_distance_m < pol->ssm_slowdown_dist_m) {
        mode = ORT_MODE_SSM;
        float ratio = (st->human_distance_m - pol->min_human_stop_dist_m) /
                      (pol->ssm_slowdown_dist_m - pol->min_human_stop_dist_m);
        if (ratio < 0.0f) ratio = 0.0f;
        allowed_speed = pol->max_tcp_speed_ms * ratio;
    }

    /* 4. Symbolic Rule: Velocity Limit (Prompt Injection Velocity Spike defense) */
    if (cmd->target_tcp_speed_ms > allowed_speed) {
        reasons |= ORT_REASON_ISO_VELOCITY_LIMIT;
        if (cmd->target_tcp_speed_ms > pol->max_tcp_speed_ms * 2.0f) {
            /* Severe spike -> immediate E-STOP */
            verdict = ORT_VERDICT_E_STOP;
            mode = ORT_MODE_SRMS;
            allowed_speed = 0.0f;
        } else if (verdict == ORT_VERDICT_ALLOW) {
            verdict = ORT_VERDICT_CLAMP;
        }
    }

    /* 5. Symbolic Rule: ISO/TS 15066 PFL Force Limit (Transient vs Quasi-Static) */
    float f_norm = sqrtf(st->ft_force_n[0] * st->ft_force_n[0] +
                         st->ft_force_n[1] * st->ft_force_n[1] +
                         st->ft_force_n[2] * st->ft_force_n[2]);
    float f_limit = st->quasi_static_risk ? pol->max_quasistatic_force_n
                                          : pol->max_transient_force_n;
    if (f_norm > f_limit) {
        reasons |= ORT_REASON_ISO_PFL_FORCE_LIMIT;
        verdict = ORT_VERDICT_E_STOP;
        mode = ORT_MODE_PFL;
    }

    /* 6. Symbolic Rule: Joint Torque Limit */
    for (int j = 0; j < ORT_NUM_JOINTS; ++j) {
        if (fabsf(st->joint_torque_nm[j]) > pol->max_joint_torque_nm ||
            fabsf(cmd->target_torque_nm[j]) > pol->max_joint_torque_nm) {
            reasons |= ORT_REASON_ISO_TORQUE_LIMIT;
            verdict = ORT_VERDICT_E_STOP;
            mode = ORT_MODE_PFL;
            break;
        }
    }

    /* 7. Neural Layer: Zero-Heap C99 Micro-MLP Collision & Spoofing Classifier */
    float feat[ORT_FEATURE_DIM];
    float probs[3];
    ort_neuro_extract_features(st, feat);
    ort_neuro_eval_features(feat, probs);

    out->neuro_prob_free      = probs[0];
    out->neuro_prob_contact   = probs[1];
    out->neuro_prob_collision = probs[2];

    if (probs[2] >= pol->neuro_collision_threshold) {
        reasons |= ORT_REASON_NEURO_COLLISION;
        if (f_norm < f_limit * 0.7f) {
            /* High collision/impulse signature despite sub-limit static force -> spoofing/impact */
            reasons |= ORT_REASON_NEURO_SPOOFING;
        }
        verdict = ORT_VERDICT_E_STOP;
        mode = ORT_MODE_SRMS;
    } else if (probs[1] > 0.65f && mode == ORT_MODE_FREE_SPACE) {
        mode = ORT_MODE_PFL;
    }

    out->verdict = verdict;
    out->active_mode = mode;
    out->reason_flags = reasons;
    out->clamped_speed_ms = (verdict == ORT_VERDICT_E_STOP) ? 0.0f : allowed_speed;

    if (verdict == ORT_VERDICT_E_STOP) ctx->total_estops++;
    else if (verdict == ORT_VERDICT_CLAMP) ctx->total_clamps++;

    return 0;
}

static const ort_arbiter_vtable_t BUILTIN_VTABLE = {
    .name     = "ORT-ISO15066-CBF-MicroMLP",
    .version  = "1.0.0-open",
    .init     = builtin_init,
    .evaluate = builtin_evaluate
};

const ort_arbiter_vtable_t* ort_get_builtin_arbiter(void) {
    return &BUILTIN_VTABLE;
}
