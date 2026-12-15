#!/usr/bin/env sh
# ============================================================================
# Open-Robotic-Trust (QNX-RoboGuard) — 1-Line Universal QNX Safety Scaffolder
# License: MIT
#
# Usage:
#   curl -fsSL https://raw.githubusercontent.com/jonnathanypg/open-robotic-trust-qnx/main/scripts/install-roboguard.sh | sh
# ============================================================================
set -eu

REPO_URL="${ORT_REPO_URL:-https://github.com/jonnathanypg/open-robotic-trust-qnx.git}"
TARGET_DIR="${1:-./roboguard-qnx}"

echo "[ORT] Installing Open-Robotic-Trust (/dev/roboguard) into: $TARGET_DIR"

if [ -d "$TARGET_DIR" ]; then
  echo "[ORT] Directory already exists: $TARGET_DIR"
else
  git clone --depth 1 "$REPO_URL" "$TARGET_DIR"
fi

cd "$TARGET_DIR"

if command -v qcc >/dev/null 2>&1; then
  echo "[ORT] QNX SDP 8.0 detected (qcc). Building native QNX 8.0 Resource Manager..."
  make qnx
  echo "[ORT] Done! Deploy build/qnx_x86_64/roboguard_resmgr to your QNX 8.0 target."
else
  echo "[ORT] QNX SDP 8.0 (qcc) not in PATH — building Host POSIX verification suite..."
  make test
  echo "[ORT] To build for QNX 8.0: source ~/qnx800/qnxsdp-env.sh && make qnx"
fi
