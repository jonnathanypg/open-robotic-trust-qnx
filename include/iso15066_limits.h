/* ============================================================================
 * ISO 10218-1/2 & ISO/TS 15066 (Annex A) Biomechanical Safety Constants
 * License: MIT
 *
 * Reference values for collaborative robot (cobot) Power and Force Limiting
 * (PFL) and Speed and Separation Monitoring (SSM).
 * ============================================================================ */

#ifndef ISO15066_LIMITS_H
#define ISO15066_LIMITS_H

/* Conservative biomechanical limits (ISO/TS 15066 Annex A, Table A.2)
 * Using upper-arm / hand / chest conservative bounds for human-robot cells */
#define ISO15066_MAX_QUASISTATIC_FORCE_N   140.0f  /* Hand/finger conservative (N) */
#define ISO15066_MAX_TRANSIENT_FORCE_N     280.0f  /* Transient dynamic impact (N) */

/* Collaborative TCP speed limits */
#define ISO15066_MAX_COLLAB_SPEED_MS         0.25f /* 250 mm/s safe collaborative */
#define ISO15066_SSM_SLOWDOWN_DIST_M         1.00f /* Begin linear slowdown at 1.0m */
#define ISO15066_SRMS_STOP_DIST_M            0.35f /* Mandatory SRMS stop at 0.35m */

/* KUKA LWR4+ / 7-DOF collaborative manipulator conservative joint torque cap */
#define ISO15066_MAX_JOINT_TORQUE_NM        45.0f

/* Default workspace geofence (meters, base frame) */
#define ORT_GEOFENCE_MIN_X                  -0.85f
#define ORT_GEOFENCE_MAX_X                   0.85f
#define ORT_GEOFENCE_MIN_Y                  -0.85f
#define ORT_GEOFENCE_MAX_Y                   0.85f
#define ORT_GEOFENCE_MIN_Z                   0.05f /* Prevent table/floor crash */
#define ORT_GEOFENCE_MAX_Z                   1.25f

/* Control Barrier Function (CBF) class-K decay parameter */
#define ORT_DEFAULT_CBF_ALPHA                2.5f

/* Default neural collision probability threshold (fail-closed) */
#define ORT_DEFAULT_NEURO_THRESHOLD          0.55f

#endif /* ISO15066_LIMITS_H */
