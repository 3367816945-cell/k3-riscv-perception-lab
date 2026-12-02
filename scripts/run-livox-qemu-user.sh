#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD="$ROOT/build/livox-sdk2-rv64"
PROBE="$ROOT/build/local/mid360_probe_rv64"
LIBRARY="$BUILD/sdk_core/liblivox_lidar_sdk_shared.so"
CONFIG="${1:-$ROOT/third_party/Livox-SDK2/samples/livox_lidar_quick_start/mid360_config.json}"
SYSROOT="/usr/riscv64-linux-gnu"

[[ -x "$PROBE" ]] ||
  { echo "ERROR: run scripts/run-mid360-rv64-probe.sh first" >&2; exit 1; }
[[ -f "$LIBRARY" ]] ||
  { echo "ERROR: RV64 Livox shared library is missing" >&2; exit 1; }
[[ -f "$CONFIG" ]] ||
  { echo "ERROR: Mid-360 config not found: $CONFIG" >&2; exit 1; }
command -v qemu-riscv64 >/dev/null ||
  { echo "ERROR: qemu-riscv64 is not installed" >&2; exit 1; }

echo "Executing RV64 Livox SDK2 in the host network namespace"
echo "Config: $CONFIG"
echo "This uses RISC-V machine code and real host network sockets."

export LD_LIBRARY_PATH="$BUILD/sdk_core${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec qemu-riscv64 -L "$SYSROOT" "$PROBE" "$CONFIG" "${2:-30}"

