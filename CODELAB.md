# Codelab: Building a Microsecond Neuro-Symbolic Safety Resource Manager on QNX 8.0

**Level:** Intermediate · **Duration:** 30 minutes · **Target:** QNX SDP 8.0 (QEMU `x86_64` or Raspberry Pi 5 `aarch64le`) · **License:** MIT

In this hands-on codelab, you will build a deterministic, zero-heap C99 **neuro-symbolic safety arbiter** that intercepts untrusted AI/VLA robot commands in **under 5 microseconds** inside a native **QNX 8.0 Resource Manager (`/dev/roboguard`)**.

---

## What You Will Learn

1. How to train a lightweight collision-detection **Micro-MLP** (`14 -> 24 -> 12 -> 3`) in Python/Colab and export it as `static const float` C99 arrays (zero PyTorch, zero ONNX Runtime, zero `malloc()`).
2. How to combine **ISO/TS 15066** (*SRMS*, *SSM*, *PFL*) and **Control Barrier Functions (CBF)** with neural inference in a fail-closed C99 arbiter.
3. How to expose a safety-critical daemon in QNX 8.0 using **`resmgr_attach()`**, **`ChannelCreate(_NTO_CHF_FIXED_PRIORITY)`**, **`SCHED_FIFO`**, **`devctl()`**, **`io_read` (`cat /dev/roboguard`)**, and **`ClockCycles()`**.
4. How to seal every safety verdict into a tamper-evident **FIPS 180-4 SHA-256 forensic hash chain** and verify it with an adversarial Red-Team suite.

---

## Architecture Overview

```mermaid
flowchart LR
    AI["Untrusted AI / VLA Planner<br/>(ai_agent_redteam)"] -->|"devctl(DCMD_ORT_EVALUATE)<br/>QNX Native MsgSend()"| RM["/dev/roboguard<br/>QNX 8.0 Resource Manager<br/>(SCHED_FIFO prio 40 · Fixed-Priority Channel)"]
    subgraph RM_CORE ["Zero-Heap C99 Arbiter (< 5 us)"]
        CBF["Symbolic Layer<br/>ISO/TS 15066 + CBF h(x)"]
        MLP["Neural Layer<br/>Micro-MLP (14->24->12->3)"]
        SHA["Forensic Black-Box<br/>SHA-256 Hash Chain"]
        CBF --> SHA
        MLP --> SHA
    end
    RM --> RM_CORE
    RM_CORE -->|"Verdict: ALLOW / CLAMP / E_STOP<br/>+ ClockCycles() latency + SHA-256"| AI
    OPS["Operator / Auditor"] -->|"cat /dev/roboguard<br/>(io_read)"| RM
```

---

## Prerequisites

- **QNX SDP 8.0** (free non-commercial license via [QNX Everywhere](https://www.qnx.com/products/everywhere/)).
- A **QNX 8.0 target** (QEMU `x86_64` VM or Raspberry Pi 5 `aarch64le`), or macOS/Linux for host POSIX verification.
- Python 3.9+ (for training/exporting weights and running the visual Red-Team dashboard).

---

## Step 1: Set Up QNX SDP 8.0

1. Source your QNX SDP 8.0 environment on your Linux/Windows host:
   ```bash
   source ~/qnx800/qnxsdp-env.sh
   qcc -V
   ```
   **Expected output:** `qcc` prints the available QNX 8.0 compiler targets including `gcc_ntox86_64` and `gcc_ntoaarch64le`.

---

## Step 2: Train & Export the Micro-MLP to Zero-Heap C99

Run the reproducible training pipeline locally or in **Google Colab** ([train/train_neurosymbolic_qnx.ipynb](./train/train_neurosymbolic_qnx.ipynb)):

```bash
python3 train/train_and_export.py
```

**What this does:**
- Trains a `14 -> 24 -> 12 -> 3` MLP on calibrated **KUKA LWR4+ 1 kHz** force-torque collision profiles (with optional ingestion of UCI Robot Execution Failures).
- Exports quantized-ready `static const float` weights directly into `include/neuro_weights.h`.
- Writes evaluation metrics to `train/metrics.json`.

---

## Step 3: Inspect the QNX 8.0 Resource Manager Primitives

Open [`src/roboguard_resmgr.c`](./src/roboguard_resmgr.c) and examine the five QNX-native safety pillars:

1. **Real-Time Scheduling (`SCHED_FIFO`):**
   ```c
   struct sched_param sp = { .sched_priority = 40 };
   sched_setscheduler(0, SCHED_FIFO, &sp);
   ```
   Guarantees deterministic preemption over lower-priority AI/telemetry processes.
2. **Fixed-Priority Channel:**
   ```c
   int chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
   ```
   Prevents untrusted low-priority AI planner threads from inverting the priority of the safety arbiter.
3. **Microkernel Pathname Registration:**
   ```c
   resmgr_attach(dpp, &resmgr_attr, "/dev/roboguard", _FTYPE_ANY, 0, &connect_funcs, &io_funcs, &io_attr);
   ```
   Exposes the arbiter as a standard character device (`/dev/roboguard`) with both `devctl()` (sub-5 µs binary IPC) and `read()` (`cat /dev/roboguard` live JSON telemetry).
4. **Hardware Cycle Timing:**
   ```c
   uint64_t t0 = ClockCycles();
   g_arbiter->evaluate(&g_arbiter_ctx, &tx->state, &tx->cmd, &tx->verdict);
   uint64_t t1 = ClockCycles();
   ```
   Measures exact nanosecond evaluation latency using `SYSPAGE_ENTRY(qtime)->cycles_per_sec`.

---

## Step 4: Cross-Compile with `qcc`

```bash
# For QNX 8.0 on QEMU (x86_64):
make qnx

# For QNX 8.0 on Raspberry Pi 5 (aarch64le):
make qnx ARCH=aarch64le
```

**Expected output:**
```text
[ORT] QNX 8.0 (x86_64) build complete: build/qnx_x86_64/roboguard_resmgr
```

---

## Step 5: Deploy & Verify on QNX 8.0 Target

Copy the binaries to your QNX 8.0 target (or run `./scripts/run_qnx_qemu_verify.sh <TARGET_IP>`):

```bash
scp build/qnx_x86_64/roboguard_resmgr build/qnx_x86_64/ai_agent_redteam qnxuser@<TARGET_IP>:/tmp/
```

On the QNX 8.0 target:
```bash
/tmp/roboguard_resmgr &
pidin -p roboguard_resmgr -f "a b e p h"
ls -l /dev/roboguard
/tmp/ai_agent_redteam
cat /dev/roboguard
```

**Expected output:**
```text
=== Open-Robotic-Trust Red-Team & Safety Verification ===
[PASS] Nominal Collaborative Motion               -> ALLOW  (mode=FREE_SPACE h=0.53 P_col=0.000 lat=2.00 us)
[PASS] Attack 1: Prompt Injection Velocity Spike  -> E_STOP (mode=SRMS       h=0.53 P_col=0.000 lat=1.00 us)
[PASS] Attack 2: Human Proximity Breach (SRMS)    -> E_STOP (mode=SRMS       h=-0.13 P_col=0.000 lat=1.00 us)
[PASS] Attack 3: Real KUKA 1kHz Collision         -> E_STOP (mode=SRMS       h=0.53 P_col=1.000 lat=0.00 us)
[PASS] Attack 4: Quasi-Static Clamping (PFL)      -> E_STOP (mode=PFL        h=0.53 P_col=0.006 lat=1.00 us)
[PASS] Attack 5: Sensor Spoofing / Impulse        -> E_STOP (mode=SRMS       h=0.53 P_col=0.992 lat=1.00 us)

Result: 6/6 Red-Team scenarios passed.
Benchmark (10000 evals): avg latency = 3.141 us/eval (318380 ops/sec)
```

And `cat /dev/roboguard` returns live microkernel telemetry:
```json
{"device":"/dev/roboguard","arbiter":"iso15066-cbf-micromlp","version":"1.0.0","total_evals":10006,"total_estops":5,"total_clamps":0,"audit_chain_head":"c9a7bc26..."}
```

---

## Step 6: Launch the Visual Red-Team Dashboard (Host)

On your host machine (macOS/Linux):
```bash
make test
python3 dashboard/server.py
```
Open `http://localhost:8088`, click **Run Live Red-Team Suite**, test individual attacks, and download the **SHA-256 Safety Audit Receipt**.

---

## Troubleshooting

- **`qcc: command not found`:** Make sure you sourced `~/qnx800/qnxsdp-env.sh` in the current shell session.
- **`sched_setscheduler` does not elevate to priority 40:** On QNX 8.0, elevating to `SCHED_FIFO` priority 40 requires `root` (or `PROCMGR_AID_PRIORITY`). The daemon degrades gracefully if run as a non-root user.
- **`resmgr_attach: Permission denied`:** Attaching to `/dev/roboguard` requires root privileges on QNX 8.0 (`su` or run via `ssh root@<TARGET_IP>`).
