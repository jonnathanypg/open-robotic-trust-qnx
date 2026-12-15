/* ============================================================================
 * Open-Robotic-Trust — QNX 8.0 Real-Time Safety Resource Manager (/dev/roboguard)
 * License: MIT
 *
 * QNX-specific capabilities demonstrated:
 *   - resmgr_attach() registering /dev/roboguard in the microkernel namespace
 *   - ChannelCreate(_NTO_CHF_FIXED_PRIORITY) preventing priority inversion
 *   - SCHED_FIFO real-time priority elevation for safety-critical arbitration
 *   - ClockCycles() + SYSPAGE_ENTRY(qtime)->cycles_per_sec for sub-us timing
 *   - Zero-heap C99 neuro-symbolic evaluation + SHA-256 forensic audit chain
 * ============================================================================ */

#include "roboguard_ipc.h"
#include "sha256_chain.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>

#ifdef __QNX__
#include <sys/dispatch.h>
#include <sys/iofunc.h>
#include <sys/resmgr.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>
#include <sched.h>
#include <unistd.h>

static ort_builtin_ctx_t       g_arbiter_ctx;
static const ort_arbiter_vtable_t* g_arbiter = NULL;
static ort_audit_chain_t       g_audit_chain;
static uint64_t                g_cycles_per_sec = 1000000000ULL;

static uint64_t cycles_to_ns(uint64_t cycles) {
    if (g_cycles_per_sec == 0) return 0;
    return (uint64_t)((double)cycles * 1e9 / (double)g_cycles_per_sec);
}

static int io_read(resmgr_context_t* ctp, io_read_t* msg, RESMGR_OCB_T* ocb) {
    int sts;
    if ((sts = iofunc_read_verify(ctp, msg, ocb, NULL)) != EOK) {
        return sts;
    }
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) {
        return ENOSYS;
    }

    char buf[512];
    int len = snprintf(
        buf, sizeof(buf),
        "{\"device\":\"%s\",\"arbiter\":\"%s\",\"version\":\"%s\","
        "\"total_evals\":%llu,\"total_estops\":%llu,\"total_clamps\":%llu,"
        "\"audit_chain_head\":\"%s\"}\n",
        ORT_DEVICE_PATH,
        g_arbiter ? g_arbiter->name : "none",
        g_arbiter ? g_arbiter->version : "0.0.0",
        (unsigned long long)g_arbiter_ctx.total_evals,
        (unsigned long long)g_arbiter_ctx.total_estops,
        (unsigned long long)g_arbiter_ctx.total_clamps,
        g_audit_chain.prev_hash);

    if (len < 0) return EIO;
    if (ocb->offset >= len) {
        _IO_SET_READ_NBYTES(ctp, 0);
        return _RESMGR_NPARTS(0);
    }

    int nleft = len - (int)ocb->offset;
    int nbytes = ((int)msg->i.nbytes < nleft) ? (int)msg->i.nbytes : nleft;
    SETIOV(ctp->iov, buf + ocb->offset, nbytes);
    _IO_SET_READ_NBYTES(ctp, nbytes);
    ocb->offset += nbytes;
    return _RESMGR_NPARTS(1);
}

static int io_devctl(resmgr_context_t* ctp, io_devctl_t* msg, RESMGR_OCB_T* ocb) {
    int sts;
    if ((sts = iofunc_devctl_default(ctp, msg, ocb)) != _RESMGR_DEFAULT) {
        return sts;
    }

    if (msg->i.dcmd == DCMD_ORT_EVALUATE) {
        ort_ipc_transaction_t* tx = (ort_ipc_transaction_t*)_DEVCTL_DATA(msg->i);

        uint64_t t0 = ClockCycles();
        g_arbiter->evaluate(&g_arbiter_ctx, &tx->state, &tx->cmd, &tx->verdict);
        uint64_t t1 = ClockCycles();

        uint64_t lat_ns = cycles_to_ns(t1 - t0);
        tx->verdict.eval_latency_ns = lat_ns;

        ort_audit_chain_append(&g_audit_chain,
                               tx->verdict.sequence_id,
                               (int)tx->verdict.verdict,
                               tx->verdict.reason_flags,
                               tx->verdict.cbf_barrier_value,
                               tx->verdict.neuro_prob_collision,
                               lat_ns,
                               tx->verdict.audit_hash);

        memset(&msg->o, 0, sizeof(msg->o));
        msg->o.ret_val = 0;
        msg->o.nbytes = sizeof(ort_ipc_transaction_t);
        return _RESMGR_PTR(ctp, &msg->o, sizeof(msg->o) + sizeof(ort_ipc_transaction_t));
    }

    return ENOSYS;
}

int main(int argc, char* argv[]) {
    (void)argc;
    (void)argv;

    /* 1. Elevate to real-time SCHED_FIFO priority (best-effort if non-root) */
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 40;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) == 0) {
        printf("[/dev/roboguard] Elevated to SCHED_FIFO priority %d\n", sp.sched_priority);
    }

    /* 2. Initialize hardware cycle timer scale */
    g_cycles_per_sec = SYSPAGE_ENTRY(qtime)->cycles_per_sec;

    /* 3. Initialize clean-room ISO/TS 15066 + Micro-MLP arbiter & SHA-256 chain */
    g_arbiter = ort_get_builtin_arbiter();
    g_arbiter->init(&g_arbiter_ctx, NULL);
    ort_audit_chain_init(&g_audit_chain);

    /* 4. Create fixed-priority QNX channel & resource manager dispatch */
    int chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
    if (chid == -1) {
        perror("ChannelCreate");
        return EXIT_FAILURE;
    }

    dispatch_t* dpp = dispatch_create_channel(chid, DISPATCH_FLAG_NOLOCK);
    if (!dpp) {
        perror("dispatch_create_channel");
        return EXIT_FAILURE;
    }

    resmgr_attr_t resmgr_attr;
    resmgr_connect_funcs_t connect_funcs;
    resmgr_io_funcs_t io_funcs;
    iofunc_attr_t io_attr;

    memset(&resmgr_attr, 0, sizeof(resmgr_attr));
    resmgr_attr.nparts_max = 1;
    resmgr_attr.msg_max_size = sizeof(io_devctl_t) + sizeof(ort_ipc_transaction_t) + 64;

    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs,
                     _RESMGR_IO_NFUNCS, &io_funcs);
    io_funcs.read = io_read;
    io_funcs.devctl = io_devctl;

    iofunc_attr_init(&io_attr, S_IFCHR | 0666, NULL, NULL);

    if (resmgr_attach(dpp, &resmgr_attr, ORT_DEVICE_PATH, _FTYPE_ANY, 0,
                      &connect_funcs, &io_funcs, &io_attr) == -1) {
        perror("resmgr_attach");
        return EXIT_FAILURE;
    }

    printf("[/dev/roboguard] QNX 8.0 Neuro-Symbolic Safety Arbiter READY (%s v%s)\n",
           g_arbiter->name, g_arbiter->version);
    fflush(stdout);

    dispatch_context_t* ctp = dispatch_context_alloc(dpp);
    while (1) {
        if ((ctp = dispatch_block(ctp)) == NULL) {
            perror("dispatch_block");
            break;
        }
        ctp = dispatch_handler(ctp);
    }

    return EXIT_SUCCESS;
}

#else
/* Host compilation stub so `make host` validates linkage cleanly on macOS/Linux */
int main(void) {
    printf("[ORT] roboguard_resmgr is a native QNX 8.0 Resource Manager.\n");
    printf("[ORT] Build with `make qnx` using QNX SDP 8.0 (qcc) to run /dev/roboguard.\n");
    printf("[ORT] For local host testing, run `./build/ai_agent_redteam`.\n");
    return 0;
}
#endif
