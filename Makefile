# ============================================================================
# Open-Robotic-Trust (QNX-RoboGuard) — Dual QNX 8.0 / Host Makefile
# License: MIT
#
# Usage:
#   QNX 8.0 (x86_64):    source ~/qnx800/qnxsdp-env.sh && make qnx
#   QNX 8.0 (aarch64):   source ~/qnx800/qnxsdp-env.sh && make qnx ARCH=aarch64le
#   Host (macOS/Linux):  make host && make test
# ============================================================================

ARCH ?= x86_64
QCC  ?= qcc -Vgcc_nto$(ARCH)
CC   ?= cc

CFLAGS_COMMON = -std=c99 -O2 -Wall -Wextra -Iinclude
LDFLAGS_COMMON = -lm

CORE_SRCS = src/iso15066_cbf.c src/neuro_eval.c src/sha256_chain.c

.PHONY: all host qnx test clean

all: host

host:
	@mkdir -p build
	$(CC) $(CFLAGS_COMMON) $(CORE_SRCS) src/roboguard_resmgr.c -o build/roboguard_resmgr $(LDFLAGS_COMMON)
	$(CC) $(CFLAGS_COMMON) $(CORE_SRCS) harness/ai_agent_redteam.c -o build/ai_agent_redteam $(LDFLAGS_COMMON)
	@echo "[ORT] Host build complete: build/ai_agent_redteam"

qnx:
	@mkdir -p build/qnx_$(ARCH)
	$(QCC) $(CFLAGS_COMMON) $(CORE_SRCS) src/roboguard_resmgr.c -o build/qnx_$(ARCH)/roboguard_resmgr $(LDFLAGS_COMMON)
	$(QCC) $(CFLAGS_COMMON) $(CORE_SRCS) harness/ai_agent_redteam.c -o build/qnx_$(ARCH)/ai_agent_redteam $(LDFLAGS_COMMON)
	@echo "[ORT] QNX 8.0 ($(ARCH)) build complete: build/qnx_$(ARCH)/roboguard_resmgr"

test: host
	./build/ai_agent_redteam

clean:
	rm -rf build
