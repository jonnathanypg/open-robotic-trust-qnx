/* ============================================================================
 * Open-Robotic-Trust — QNX 8.0 Native IPC & devctl Protocol (/dev/roboguard)
 * License: MIT
 * ============================================================================ */

#ifndef ROBOGUARD_IPC_H
#define ROBOGUARD_IPC_H

#include "roboguard_arbiter.h"

#define ORT_DEVICE_PATH "/dev/roboguard"

/* Combined request/reply payload for single-roundtrip QNX devctl / MsgSend */
typedef struct {
    ort_robot_state_t state;
    ort_ai_command_t  cmd;
    ort_verdict_t     verdict;
} ort_ipc_transaction_t;

#ifdef __QNX__
#include <devctl.h>
#define DCMD_ORT_EVALUATE __DIOTF(_DCMD_MISC, 1, ort_ipc_transaction_t)
#endif

#endif /* ROBOGUARD_IPC_H */
