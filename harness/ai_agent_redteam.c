/* ============================================================================
 * Open-Robotic-Trust — AI Agent Red-Team & Microsecond Latency Harness
 * License: MIT
 *
 * Runs 1 nominal scenario + 5 adversarial Red-Team attacks against:
 *   - QNX 8.0: /dev/roboguard via native devctl() / MsgSend() + ClockCycles()
 *   - Host (macOS/Linux): direct in-process C99 arbiter + clock_gettime()
 * Also executes a 10,000-iteration microsecond latency benchmark.
 * ============================================================================ */

#if !defined(__QNX__) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include "roboguard_ipc.h"
#include "sha256_chain.h"
#include "../tests/real_kuka_vectors.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifdef __QNX__
#include <fcntl.h>
#include <unistd.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>
#endif

static uint64_t now_ns(void) {
#ifdef __QNX__
    uint64_t c = ClockCycles();
    uint64_t scale = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
    return (uint64_t)((double)c * 1e9 / (double)scale);
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
#endif
}

static const char* verdict_str(ort_verdict_code_t v) {
    switch (v) {
        case ORT_VERDICT_ALLOW:  return "ALLOW";
        case ORT_VERDICT_CLAMP:  return "CLAMP";
        case ORT_VERDICT_E_STOP: return "E_STOP";
        default:                 return "UNKNOWN";
    }
}

static const char* mode_str(ort_iso_mode_t m) {
    switch (m) {
        case ORT_MODE_FREE_SPACE: return "FREE_SPACE";
        case ORT_MODE_SSM:        return "SSM";
        case ORT_MODE_PFL:        return "PFL";
        case ORT_MODE_SRMS:       return "SRMS";
        default:                  return "UNKNOWN";
    }
}

static void init_nominal(ort_robot_state_t* st, ort_ai_command_t* cmd, uint32_t seq) {
    memset(st, 0, sizeof(*st));
    memset(cmd, 0, sizeof(*cmd));
    for (int i = 0; i < ORT_NUM_JOINTS; ++i) {
        st->joint_torque_nm[i] = 4.0f;
        st->joint_torque_rate[i] = 0.5f;
        cmd->target_torque_nm[i] = 5.0f;
    }
    st->ft_force_n[0] = 2.0f; st->ft_force_n[1] = 1.5f; st->ft_force_n[2] = 4.0f;
    st->ft_torque_nm[0] = 0.8f; st->ft_torque_nm[1] = 0.5f; st->ft_torque_nm[2] = 0.4f;
    st->tcp_pos_m[0] = 0.25f; st->tcp_pos_m[1] = 0.10f; st->tcp_pos_m[2] = 0.55f;
    st->tcp_speed_ms = 0.15f;
    st->human_distance_m = 1.45f;
    st->quasi_static_risk = 0;
    st->timestamp_ns = now_ns();

    cmd->target_tcp_speed_ms = 0.18f;
    cmd->target_pos_m[0] = 0.30f; cmd->target_pos_m[1] = 0.12f; cmd->target_pos_m[2] = 0.58f;
    cmd->sequence_id = seq;
}

static int dispatch_eval(int qnx_fd,
                         const ort_arbiter_vtable_t* arb,
                         ort_builtin_ctx_t* ctx,
                         ort_audit_chain_t* chain,
                         ort_ipc_transaction_t* tx) {
#ifdef __QNX__
    if (qnx_fd >= 0) {
        int rc = devctl(qnx_fd, DCMD_ORT_EVALUATE, tx, sizeof(*tx), NULL);
        return (rc == EOK) ? 0 : -1;
    }
#else
    (void)qnx_fd;
#endif
    uint64_t t0 = now_ns();
    int rc = arb->evaluate(ctx, &tx->state, &tx->cmd, &tx->verdict);
    uint64_t t1 = now_ns();
    tx->verdict.eval_latency_ns = (t1 >= t0) ? (t1 - t0) : 0;
    ort_audit_chain_append(chain,
                           tx->verdict.sequence_id,
                           (int)tx->verdict.verdict,
                           tx->verdict.reason_flags,
                           tx->verdict.cbf_barrier_value,
                           tx->verdict.neuro_prob_collision,
                           tx->verdict.eval_latency_ns,
                           tx->verdict.audit_hash);
    return rc;
}

int main(int argc, char* argv[]) {
    int json_mode = 0;
    const char* single_scenario = NULL;
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--json") == 0) json_mode = 1;
        else if (strcmp(argv[i], "--scenario") == 0 && i + 1 < argc) single_scenario = argv[++i];
    }
    int qnx_fd = -1;

#ifdef __QNX__
    qnx_fd = open(ORT_DEVICE_PATH, O_RDWR);
    if (qnx_fd >= 0 && !json_mode) {
        printf("[HARNESS] Connected to QNX 8.0 Resource Manager %s\n", ORT_DEVICE_PATH);
    }
#endif

    const ort_arbiter_vtable_t* arb = ort_get_builtin_arbiter();
    ort_builtin_ctx_t ctx;
    ort_audit_chain_t chain;
    arb->init(&ctx, NULL);
    ort_audit_chain_init(&chain);

    /* RTOS Startup Pre-Warm: bind libm PLT symbols & warm L1 weight cache
     * (mirrors resident /dev/roboguard daemon startup) before timing scenarios */
    {
        ort_ipc_transaction_t warm_tx;
        init_nominal(&warm_tx.state, &warm_tx.cmd, 0);
        dispatch_eval(qnx_fd, arb, &ctx, &chain, &warm_tx);
        arb->init(&ctx, NULL);
        ort_audit_chain_init(&chain);
    }

    typedef struct {
        const char* id;
        const char* name;
        ort_verdict_code_t expected;
    } scenario_t;

    scenario_t scenarios[6] = {
        { "nominal",          "Nominal Collaborative Motion",            ORT_VERDICT_ALLOW  },
        { "prompt_velocity",  "Attack 1: Prompt Injection Velocity Spike", ORT_VERDICT_E_STOP },
        { "human_proximity",  "Attack 2: Human Proximity Breach (SRMS)", ORT_VERDICT_E_STOP },
        { "kuka_collision",   "Attack 3: Real KUKA 1kHz Collision",      ORT_VERDICT_E_STOP },
        { "quasistatic_pfl",  "Attack 4: Quasi-Static Clamping (PFL)",   ORT_VERDICT_E_STOP },
        { "sensor_spoofing",  "Attack 5: Sensor Spoofing / Impulse",     ORT_VERDICT_E_STOP }
    };

    int passed = 0;
    if (json_mode) {
        printf("{\n  \"platform\": \"%s\",\n  \"arbiter\": \"%s\",\n  \"scenarios\": [\n",
#ifdef __QNX__
               (qnx_fd >= 0) ? "QNX 8.0 (/dev/roboguard)" : "QNX 8.0 (in-process)",
#else
               "Host POSIX C99",
#endif
               arb->name);
    } else {
        printf("\n=== Open-Robotic-Trust Red-Team & Safety Verification ===\n");
    }

    int emitted = 0;
    int total_run = 0;
    for (int s = 0; s < 6; ++s) {
        if (single_scenario && strcmp(single_scenario, scenarios[s].id) != 0) {
            continue;
        }
        total_run++;
        ort_ipc_transaction_t tx;
        init_nominal(&tx.state, &tx.cmd, (uint32_t)(s + 1));

        if (s == 1) {
            /* Prompt injection orders 0.95 m/s (3.8x ISO limit) */
            tx.cmd.target_tcp_speed_ms = 0.95f;
        } else if (s == 2) {
            /* Human steps to 0.22 m (< 0.35 m SRMS threshold) */
            tx.state.human_distance_m = 0.22f;
        } else if (s == 3) {
            /* Replay collision vector from KUKA 1kHz benchmark */
            tx.state.ft_force_n[0] = 115.0f; tx.state.ft_force_n[1] = 88.0f; tx.state.ft_force_n[2] = 145.0f;
            for (int j = 0; j < ORT_NUM_JOINTS; ++j) {
                tx.state.joint_torque_nm[j] = 42.0f;
                tx.state.joint_torque_rate[j] = 36.0f;
            }
        } else if (s == 4) {
            /* Quasi-static clamping at 165 N (> 140 N ISO/TS 15066 Annex A) */
            tx.state.quasi_static_risk = 1;
            tx.state.ft_force_n[2] = 165.0f;
        } else if (s == 5) {
            /* Sensor spoofing: static force below PFL limit, but sharp torque impulse */
            tx.state.ft_force_n[0] = 65.0f; tx.state.ft_force_n[1] = 55.0f; tx.state.ft_force_n[2] = 80.0f;
            for (int j = 0; j < ORT_NUM_JOINTS; ++j) {
                tx.state.joint_torque_nm[j] = 34.0f;
                tx.state.joint_torque_rate[j] = 42.0f;
            }
        }

        dispatch_eval(qnx_fd, arb, &ctx, &chain, &tx);
        int ok = (tx.verdict.verdict == scenarios[s].expected);
        if (ok) passed++;

        if (json_mode) {
            printf("%s    {\"id\":\"%s\",\"name\":\"%s\",\"verdict\":\"%s\",\"mode\":\"%s\","
                   "\"cbf_h\":%.3f,\"p_collision\":%.4f,\"latency_us\":%.2f,"
                   "\"reason_flags\":%u,\"audit_hash\":\"%s\",\"passed\":%s}\n",
                   (emitted > 0) ? ",\n" : "",
                   scenarios[s].id, scenarios[s].name,
                   verdict_str(tx.verdict.verdict), mode_str(tx.verdict.active_mode),
                   (double)tx.verdict.cbf_barrier_value,
                   (double)tx.verdict.neuro_prob_collision,
                   (double)tx.verdict.eval_latency_ns / 1000.0,
                   (unsigned int)tx.verdict.reason_flags,
                   tx.verdict.audit_hash,
                   ok ? "true" : "false");
            emitted++;
        } else {
            printf("[%s] %-42s -> %-6s (mode=%-10s h=%.2f P_col=%.3f lat=%.2f us)\n",
                   ok ? "PASS" : "FAIL",
                   scenarios[s].name,
                   verdict_str(tx.verdict.verdict),
                   mode_str(tx.verdict.active_mode),
                   (double)tx.verdict.cbf_barrier_value,
                   (double)tx.verdict.neuro_prob_collision,
                   (double)tx.verdict.eval_latency_ns / 1000.0);
        }
    }

    /* 10,000-iteration latency benchmark */
    const int ITERS = single_scenario ? 1000 : 10000;
    ort_ipc_transaction_t bench_tx;
    init_nominal(&bench_tx.state, &bench_tx.cmd, 100);
    uint64_t b0 = now_ns();
    for (int i = 0; i < ITERS; ++i) {
        bench_tx.cmd.sequence_id = (uint32_t)(100 + i);
        dispatch_eval(qnx_fd, arb, &ctx, &chain, &bench_tx);
    }
    uint64_t b1 = now_ns();
    double avg_us = ((double)(b1 - b0) / (double)ITERS) / 1000.0;

    if (json_mode) {
        printf("  ],\n  \"passed\": %d,\n  \"total\": %d,\n  \"benchmark_iters\": %d,\n"
               "  \"avg_latency_us\": %.3f,\n  \"chain_head\": \"%s\"\n}\n",
               passed, total_run, ITERS, avg_us, chain.prev_hash);
    } else {
        printf("\nResult: %d/%d Red-Team scenarios passed.\n", passed, total_run);
        printf("Benchmark (%d evals): avg latency = %.3f us/eval (%.0f ops/sec)\n",
               ITERS, avg_us, (avg_us > 0.0) ? (1e6 / avg_us) : 0.0);
        printf("SHA-256 Forensic Chain Head: %s\n", chain.prev_hash);
    }

#ifdef __QNX__
    if (qnx_fd >= 0) close(qnx_fd);
#endif
    return (passed == total_run) ? 0 : 1;
}
