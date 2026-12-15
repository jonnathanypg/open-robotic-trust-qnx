#!/usr/bin/env bash
# ============================================================================
# Open-Robotic-Trust — QNX 8.0 (qcc + QEMU) Build & Evidence Capture Script
# License: MIT
#
# Run on a Linux x86_64 host with QNX SDP 8.0 installed:
#   source ~/qnx800/qnxsdp-env.sh
#   ./scripts/run_qnx_qemu_verify.sh [QNX_TARGET_IP]
# ============================================================================
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
TARGET_IP="${1:-127.0.0.1}"
TARGET_PORT="${QNX_SSH_PORT:-2222}"
TARGET_USER="${QNX_USER:-qnxuser}"
EVIDENCE_FILE="${ROOT_DIR}/docs/qnx_evidence.log"

mkdir -p "${ROOT_DIR}/docs"

echo "[ORT] 1. Checking QNX SDP 8.0 toolchain (qcc)..."
if ! command -v qcc >/dev/null 2>&1; then
  echo "[ERROR] qcc not found. Run: source ~/qnx800/qnxsdp-env.sh"
  exit 1
fi
qcc -V | head -n 5

echo "[ORT] 2. Cross-compiling /dev/roboguard and Red-Team harness for QNX 8.0 (x86_64)..."
cd "${ROOT_DIR}"
make qnx ARCH=x86_64
file build/qnx_x86_64/roboguard_resmgr build/qnx_x86_64/ai_agent_redteam

echo "[ORT] 3. Deploying binaries to QNX 8.0 target (${TARGET_USER}@${TARGET_IP}:${TARGET_PORT})..."
scp -P "${TARGET_PORT}" build/qnx_x86_64/roboguard_resmgr build/qnx_x86_64/ai_agent_redteam \
    "${TARGET_USER}@${TARGET_IP}:/tmp/"

echo "[ORT] 4. Running /dev/roboguard on QNX 8.0 and capturing live evidence..."
ssh -p "${TARGET_PORT}" "${TARGET_USER}@${TARGET_IP}" '
  uname -a
  slay -f roboguard_resmgr 2>/dev/null || true
  /tmp/roboguard_resmgr &
  sleep 1
  echo "--- QNX Process Table (pidin) ---"
  pidin -p roboguard_resmgr -f "a b e p h"
  echo "--- QNX Resource Manager Node ---"
  ls -l /dev/roboguard
  echo "--- QNX Live Red-Team & ClockCycles() Benchmark ---"
  /tmp/ai_agent_redteam
  echo "--- QNX Live Telemetry (cat /dev/roboguard) ---"
  cat /dev/roboguard
' | tee "${EVIDENCE_FILE}"

echo "[ORT] Evidence saved to ${EVIDENCE_FILE}"
