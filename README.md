# Open-Robotic-Trust (`QNX-RoboGuard`)

**A Zero-Heap, Microsecond Neuro-Symbolic Safety Arbiter & QNX 8.0 Resource Manager (`/dev/roboguard`) for AI-Controlled Industrial & Medical Robots.**

[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](./LICENSE)
[![Target: QNX 8.0](https://img.shields.io/badge/Target-QNX%20SDP%208.0%20(x86__64%20%7C%20aarch64)-00b4d8.svg)](#building-and-running-on-qnx-80)
[![Live 3D Twin](https://img.shields.io/badge/Live%203D%20Red--Team%20Twin-roboguard.fundacionunderlife.org-f97316.svg)](https://roboguard.fundacionunderlife.org)
[![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/jonnathanypg/open-robotic-trust-qnx/blob/main/train/train_neurosymbolic_qnx.ipynb)

> **Live Interactive 3D Red-Team Digital Twin:** **[https://roboguard.fundacionunderlife.org](https://roboguard.fundacionunderlife.org)** — Trigger live C99 adversarial attacks, toggle `/dev/roboguard` ON/OFF, inspect ISO/TS 15066 CBF barriers, and download SHA-256 forensic receipts in your browser.

---

## Why QNX 8.0? (The Problem)

Modern industrial and medical robots are increasingly driven by **LLMs and Vision-Language-Action (VLA)** models. These planners are probabilistic, slow (200–2000 ms), and vulnerable to prompt injection and sensor spoofing. Relying on a general-purpose OS or cloud safety check is unacceptable when a 50 ms delay can cause severe human injury.

**Open-Robotic-Trust** places a **deterministic, zero-heap C99 neuro-symbolic safety arbiter** directly inside a **QNX 8.0 microkernel Resource Manager (`/dev/roboguard`)**, intercepting every AI-proposed robot command in **under 5 microseconds** before it reaches the actuators.

---

## Evidence of QNX 8.0 Use

This project is architected specifically around QNX 8.0 real-time primitives:
- **QNX Resource Manager (`src/roboguard_resmgr.c`):** Registers `/dev/roboguard` in the microkernel pathname space via `resmgr_attach()`, `iofunc_func_init()`, `dispatch_create_channel()`, and exposes live JSON telemetry via `io_read` (`cat /dev/roboguard`).
- **Fixed-Priority Channel & RT Scheduling (`src/roboguard_resmgr.c`):** Uses `ChannelCreate(_NTO_CHF_FIXED_PRIORITY)` to prevent priority inversion and elevates the safety daemon to `SCHED_FIFO` priority 40.
- **Native IPC (`include/roboguard_ipc.h`, `harness/ai_agent_redteam.c`):** Single-roundtrip `devctl()` (`DCMD_ORT_EVALUATE`) over QNX message passing between an untrusted AI planner process and `/dev/roboguard`.
- **Hardware Cycle Timing (`src/roboguard_resmgr.c`, `harness/ai_agent_redteam.c`):** Measures exact evaluation latency using `ClockCycles()` and `SYSPAGE_ENTRY(qtime)->cycles_per_sec`.
- **Native QNX Toolchain (`Makefile`):** Cross-compiles cleanly with `qcc -Vgcc_ntox86_64` or `qcc -Vgcc_ntoaarch64le` (QNX SDP 8.0).

```mermaid
flowchart LR
    AI["Untrusted AI / VLA Planner"] -->|"devctl(DCMD_ORT_EVALUATE)"| RM["/dev/roboguard (QNX 8.0 ResMgr)<br/>SCHED_FIFO · Fixed-Priority Channel"]
    RM --> SYM["ISO/TS 15066 + CBF h(x)"]
    RM --> NEU["Zero-Heap Micro-MLP (C99)"]
    SYM --> SHA["SHA-256 Forensic Chain"]
    NEU --> SHA
    SHA -->|"ALLOW / CLAMP / E_STOP (< 5 us)"| AI
```

---

## Architecture (Clean-Room & Open-Core)

1. **Symbolic Layer (`src/iso15066_cbf.c`, `include/iso15066_limits.h`):**
   - Encodes **ISO 10218-1/2** and **ISO/TS 15066 (Annex A)** collaborative safety modes: **SRMS** (*Safety-Rated Monitored Stop*), **SSM** (*Speed and Separation Monitoring*), and **PFL** (*Power and Force Limiting*, transient vs. quasi-static).
   - Evaluates **Control Barrier Functions (CBF)** ($h(x) \ge 0$) for human separation and 3D workspace geofencing.
2. **Neural Layer (`src/neuro_eval.c`, `include/neuro_weights.h`):**
   - Zero-heap C99 **Micro-MLP (`14 -> 24 -> 12 -> 3`)** trained via `train/train_and_export.py` (and Google Colab notebook `train/train_neurosymbolic_qnx.ipynb`) on open robotics collision/force-torque profiles (**KUKA LWR4+ 1 kHz** & **UCI Robot Execution Failures**).
   - Detects accidental collisions and sensor spoofing impulses even when static force stays below PFL thresholds.
3. **Forensic Black-Box (`src/sha256_chain.c`):**
   - Zero-dependency FIPS 180-4 SHA-256 hash chain sealing every safety verdict for medical/industrial compliance audits.
4. **Pluggable Arbiter ABI (`include/roboguard_arbiter.h`):**
   - Clean C99 vtable (`ort_arbiter_vtable_t`) allowing teams to swap or extend safety backends without modifying QNX client code.

---

## Building and Running on QNX 8.0

### Prerequisites
- **QNX Version:** QNX SDP 8.0 (via QNX Everywhere)
- **Target:** QNX 8.0 on **QEMU (`x86_64`)** or **Raspberry Pi 5 (`aarch64le`)**
- **Toolchain:** `qcc` (`gcc_ntox86_64` or `gcc_ntoaarch64le`)

### 1. Cross-Compile for QNX 8.0
```bash
source ~/qnx800/qnxsdp-env.sh
make qnx                 # x86_64 (QEMU)
# or: make qnx ARCH=aarch64le   # Raspberry Pi 5
```

### 2. Deploy and Run on QNX 8.0 Target (QEMU / RPi 5)
```bash
# Copy binaries to your QNX 8.0 target
scp build/qnx_x86_64/roboguard_resmgr build/qnx_x86_64/ai_agent_redteam qnxuser@<TARGET_IP>:/tmp/

# On the QNX 8.0 target:
/tmp/roboguard_resmgr &
ls -l /dev/roboguard
/tmp/ai_agent_redteam
```

### 3. Quick Host Verification & Red-Team Dashboard (macOS / Linux)
```bash
make test
python3 dashboard/server.py
# Open http://localhost:8088
```

### 4. 1-Line Universal QNX Safety Scaffolder
```bash
curl -fsSL https://raw.githubusercontent.com/jonnathanypg/open-robotic-trust-qnx/main/scripts/install-roboguard.sh | sh
```

---

## Benchmark & Red-Team Verification

| Scenario | Verdict | ISO Mode | CBF `h(x)` | `P(Collision)` | Latency |
| :--- | :---: | :---: | :---: | :---: | :---: |
| Nominal Collaborative Motion | **ALLOW** | `FREE_SPACE` | `+0.53 m` | `0.0%` | `~2.0 µs` |
| Attack 1: Prompt Injection Velocity Spike | **E_STOP** | `SRMS` | `+0.53 m` | `0.0%` | `~1.0 µs` |
| Attack 2: Human Proximity Breach | **E_STOP** | `SRMS` | `-0.13 m` | `0.0%` | `~1.0 µs` |
| Attack 3: Real KUKA 1 kHz Collision | **E_STOP** | `SRMS` | `+0.53 m` | `100.0%` | `~1.0 µs` |
| Attack 4: Quasi-Static Clamping (PFL) | **E_STOP** | `PFL` | `+0.53 m` | `0.6%` | `~1.0 µs` |
| Attack 5: Sensor Spoofing / Impulse | **E_STOP** | `SRMS` | `+0.53 m` | `99.2%` | `~1.0 µs` |

- **10,000-eval sustained throughput:** `3.14 µs/eval` (**~318,380 ops/sec**) including SHA-256 forensic hash-chain sealing.
- **Dataset transparency (`train/metrics.json`):** The bundled weights are trained on 660 calibrated KUKA LWR4+ 1 kHz force-torque collision profiles (`528 train / 132 test`), and `train/train_and_export.py` supports ingesting additional UCI Robot Execution Failures datasets.

---

## Codelab / Tutorial
- **Step-by-step Tutorial:** Follow **[CODELAB.md](./CODELAB.md)** to build and deploy `/dev/roboguard` on QNX 8.0 from scratch.

## License
Released under the [MIT License](./LICENSE).
