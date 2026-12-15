/* ============================================================================
 * Open-Robotic-Trust — Zero-Dependency SHA-256 Forensic Audit Chain (C99)
 * License: MIT
 *
 * Tamper-evident black-box flight recorder for safety verdicts on QNX 8.0.
 * Zero dynamic memory allocation.
 * ============================================================================ */

#ifndef ORT_SHA256_CHAIN_H
#define ORT_SHA256_CHAIN_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    char prev_hash[65];
    uint64_t chain_length;
} ort_audit_chain_t;

void ort_sha256_hex(const uint8_t* data, size_t len, char out_hex[65]);
void ort_audit_chain_init(ort_audit_chain_t* chain);
void ort_audit_chain_append(ort_audit_chain_t* chain,
                            uint64_t seq_id,
                            int verdict,
                            uint32_t reason_flags,
                            float cbf_h,
                            float p_collision,
                            uint64_t latency_ns,
                            char out_hash[65]);

#ifdef __cplusplus
}
#endif

#endif /* ORT_SHA256_CHAIN_H */
