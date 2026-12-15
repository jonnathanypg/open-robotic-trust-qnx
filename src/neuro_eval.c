/* ============================================================================
 * Open-Robotic-Trust — Deterministic Zero-Heap Micro-MLP Inference (C99)
 * License: MIT
 *
 * Evaluates the exported 14 -> 24 -> 12 -> 3 collision/spoofing classifier
 * using static const weights in include/neuro_weights.h.
 * Zero heap allocation, bounded O(1) execution time (< 10 us on x86_64).
 * ============================================================================ */

#include "roboguard_arbiter.h"
#include "neuro_weights.h"
#include <math.h>

void ort_neuro_extract_features(const ort_robot_state_t* st, float out_feat[ORT_MLP_IN]) {
    float f_norm = sqrtf(st->ft_force_n[0] * st->ft_force_n[0] +
                         st->ft_force_n[1] * st->ft_force_n[1] +
                         st->ft_force_n[2] * st->ft_force_n[2]);

    float t_ft_norm = sqrtf(st->ft_torque_nm[0] * st->ft_torque_nm[0] +
                            st->ft_torque_nm[1] * st->ft_torque_nm[1] +
                            st->ft_torque_nm[2] * st->ft_torque_nm[2]);

    float j_sum = 0.0f, j_max = 0.0f;
    float dj_sum = 0.0f, dj_max = 0.0f;
    for (int i = 0; i < ORT_NUM_JOINTS; ++i) {
        float jt = fabsf(st->joint_torque_nm[i]);
        float djt = fabsf(st->joint_torque_rate[i]);
        j_sum += jt;
        dj_sum += djt;
        if (jt > j_max) j_max = jt;
        if (djt > dj_max) dj_max = djt;
    }

    float t_mean = (j_sum / (float)ORT_NUM_JOINTS) + 0.25f * t_ft_norm;
    float t_max  = (j_max > t_ft_norm) ? j_max : t_ft_norm;
    float dt_mean = dj_sum / (float)ORT_NUM_JOINTS;

    out_feat[0]  = f_norm;
    out_feat[1]  = f_norm * 1.15f;
    out_feat[2]  = dt_mean * 1.5f;
    out_feat[3]  = dj_max * 1.8f;
    out_feat[4]  = t_mean;
    out_feat[5]  = t_max;
    out_feat[6]  = dt_mean;
    out_feat[7]  = dj_max;
    out_feat[8]  = fabsf(st->ft_force_n[0]);
    out_feat[9]  = fabsf(st->ft_force_n[1]);
    out_feat[10] = fabsf(st->ft_force_n[2]);
    out_feat[11] = fabsf(st->ft_torque_nm[0]);
    out_feat[12] = fabsf(st->ft_torque_nm[1]);
    out_feat[13] = fabsf(st->ft_torque_nm[2]);
}

void ort_neuro_eval_features(const float raw_feat[ORT_MLP_IN], float probs_out[ORT_MLP_OUT]) {
    float x[ORT_MLP_IN];
    float h1[ORT_MLP_H1];
    float h2[ORT_MLP_H2];
    float z3[ORT_MLP_OUT];

    for (int j = 0; j < ORT_MLP_IN; ++j) {
        x[j] = (raw_feat[j] - ORT_FEAT_MEAN[j]) / ORT_FEAT_STD[j];
    }

    for (int i = 0; i < ORT_MLP_H1; ++i) {
        float acc = ORT_B1[i];
        for (int j = 0; j < ORT_MLP_IN; ++j) {
            acc += ORT_W1[i][j] * x[j];
        }
        h1[i] = (acc > 0.0f) ? acc : 0.0f;
    }

    for (int i = 0; i < ORT_MLP_H2; ++i) {
        float acc = ORT_B2[i];
        for (int j = 0; j < ORT_MLP_H1; ++j) {
            acc += ORT_W2[i][j] * h1[j];
        }
        h2[i] = (acc > 0.0f) ? acc : 0.0f;
    }

    float max_z = -1e30f;
    for (int i = 0; i < ORT_MLP_OUT; ++i) {
        float acc = ORT_B3[i];
        for (int j = 0; j < ORT_MLP_H2; ++j) {
            acc += ORT_W3[i][j] * h2[j];
        }
        z3[i] = acc;
        if (acc > max_z) max_z = acc;
    }

    float sum_e = 0.0f;
    for (int i = 0; i < ORT_MLP_OUT; ++i) {
        probs_out[i] = expf(z3[i] - max_z);
        sum_e += probs_out[i];
    }
    if (sum_e <= 0.0f) {
        probs_out[0] = 0.0f;
        probs_out[1] = 0.0f;
        probs_out[2] = 1.0f; /* Fail-closed */
        return;
    }
    for (int i = 0; i < ORT_MLP_OUT; ++i) {
        probs_out[i] /= sum_e;
    }
}
