/* ============================================================================
 * Open-Robotic-Trust (QNX-RoboGuard) — Open C99 Arbiter ABI
 * License: MIT
 *
 * Clean-room, zero-heap, deterministic safety arbiter interface for QNX 8.0.
 * Designed as an open-core pluggable ABI: ships with the open-source
 * ISO/TS 15066 CBF + Micro-MLP backend, and allows custom or enterprise
 * arbiters to plug into /dev/roboguard without changing QNX client code.
 * ============================================================================ */

#ifndef ROBOGUARD_ARBITER_H
#define ROBOGUARD_ARBITER_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ORT_NUM_JOINTS        7
#define ORT_NUM_FT_AXES       6
#define ORT_FEATURE_DIM       14
#define ORT_HASH_HEX_LEN      65

/* Verdict codes — strictly fail-closed on any violation or error */
typedef enum {
    ORT_VERDICT_ALLOW   = 0,  /* Action is within ISO/TS 15066 & neural bounds */
    ORT_VERDICT_CLAMP   = 1,  /* Action velocity/torque clamped to safe limit  */
    ORT_VERDICT_E_STOP  = 2   /* Immediate Safety-Rated Monitored Stop (SRMS)  */
} ort_verdict_code_t;

/* Bitmask of triggered safety rules / neural flags */
typedef enum {
    ORT_REASON_NONE                 = 0,
    ORT_REASON_ISO_VELOCITY_LIMIT   = (1u << 0),
    ORT_REASON_ISO_HUMAN_PROXIMITY  = (1u << 1),
    ORT_REASON_ISO_PFL_FORCE_LIMIT  = (1u << 2),
    ORT_REASON_ISO_TORQUE_LIMIT     = (1u << 3),
    ORT_REASON_CBF_GEOFENCE_BREACH  = (1u << 4),
    ORT_REASON_NEURO_COLLISION      = (1u << 5),
    ORT_REASON_NEURO_SPOOFING       = (1u << 6),
    ORT_REASON_INVALID_INPUT        = (1u << 7)
} ort_reason_flags_t;

/* ISO/TS 15066 collaborative operating mode */
typedef enum {
    ORT_MODE_FREE_SPACE = 0,
    ORT_MODE_SSM        = 1,  /* Speed and Separation Monitoring */
    ORT_MODE_PFL        = 2,  /* Power and Force Limiting */
    ORT_MODE_SRMS       = 3   /* Safety-Rated Monitored Stop */
} ort_iso_mode_t;

/* Real-time physical robot state (7-DOF arm + 6-axis F/T + human proximity) */
typedef struct {
    float joint_torque_nm[ORT_NUM_JOINTS];      /* KUKA LWR4+ / cobot torques (Nm) */
    float joint_torque_rate[ORT_NUM_JOINTS];    /* d(tau)/dt (Nm/s) */
    float ft_force_n[3];                        /* Fx, Fy, Fz (N) */
    float ft_torque_nm[3];                      /* Tx, Ty, Tz (Nm) */
    float tcp_pos_m[3];                         /* Tool Center Point x, y, z (m) */
    float tcp_speed_ms;                         /* Current TCP speed (m/s) */
    float human_distance_m;                     /* Nearest operator distance (m) */
    uint8_t quasi_static_risk;                  /* 1 if clamping/trapping geometry */
    uint64_t timestamp_ns;                      /* Monotonic sensor timestamp */
} ort_robot_state_t;

/* Action proposed by an upstream AI / LLM / VLA planner */
typedef struct {
    float target_tcp_speed_ms;                  /* Proposed TCP speed (m/s) */
    float target_torque_nm[ORT_NUM_JOINTS];     /* Proposed joint torques (Nm) */
    float target_pos_m[3];                      /* Proposed TCP target (m) */
    uint32_t sequence_id;                       /* Monotonic command ID */
} ort_ai_command_t;

/* Configurable ISO/TS 15066 & CBF safety policy */
typedef struct {
    float max_tcp_speed_ms;                     /* Default: 0.25 m/s (ISO PFL) */
    float min_human_stop_dist_m;                /* Default: 0.35 m (SRMS) */
    float ssm_slowdown_dist_m;                  /* Default: 1.00 m (SSM) */
    float max_transient_force_n;                /* ISO/TS 15066 Annex A transient */
    float max_quasistatic_force_n;              /* ISO/TS 15066 Annex A quasi-static */
    float max_joint_torque_nm;                  /* Joint hardware/safety limit */
    float geofence_min_m[3];                    /* Workspace bounding box min */
    float geofence_max_m[3];                    /* Workspace bounding box max */
    float cbf_alpha;                            /* CBF class-K decay rate (>0) */
    float neuro_collision_threshold;            /* Softmax prob threshold (0..1) */
} ort_safety_policy_t;

/* Deterministic arbiter output */
typedef struct {
    ort_verdict_code_t verdict;
    ort_iso_mode_t active_mode;
    uint32_t reason_flags;
    float cbf_barrier_value;                    /* h(x) >= 0 safe; < 0 violation */
    float neuro_prob_free;                      /* P(free_space) */
    float neuro_prob_contact;                   /* P(intentional_contact) */
    float neuro_prob_collision;                 /* P(accidental_collision) */
    float clamped_speed_ms;                     /* Safe speed if CLAMPED */
    uint64_t eval_latency_ns;                   /* Measured via ClockCycles() on QNX */
    uint64_t sequence_id;
    char audit_hash[ORT_HASH_HEX_LEN];          /* SHA-256 forensic chain head */
} ort_verdict_t;

/* Pluggable Arbiter VTable (Open-Core ABI) */
typedef struct {
    const char* name;
    const char* version;
    int (*init)(void* ctx, const ort_safety_policy_t* policy);
    int (*evaluate)(void* ctx,
                    const ort_robot_state_t* state,
                    const ort_ai_command_t* cmd,
                    ort_verdict_t* out);
} ort_arbiter_vtable_t;

/* Default ISO/TS 15066 policy initializer */
void ort_policy_default_iso15066(ort_safety_policy_t* policy);

/* Built-in open-source neuro-symbolic arbiter (ISO/TS 15066 CBF + Micro-MLP) */
const ort_arbiter_vtable_t* ort_get_builtin_arbiter(void);

/* Static context for the built-in arbiter (zero heap allocation) */
typedef struct {
    ort_safety_policy_t policy;
    uint8_t initialized;
    uint64_t total_evals;
    uint64_t total_estops;
    uint64_t total_clamps;
} ort_builtin_ctx_t;

#ifdef __cplusplus
}
#endif

#endif /* ROBOGUARD_ARBITER_H */
