#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SDK="$ROOT/third_party/Livox-SDK2"
SDK_BUILD="$ROOT/build/livox-sdk2-rv64"
PROBE="$ROOT/build/local/mid360_probe_rv64"
CONFIG="$ROOT/third_party/Livox-SDK2/samples/livox_lidar_quick_start/mid360_config.json"
SECONDS_TO_RUN="${1:-20}"
REPORT="$ROOT/reports/mid360-rv64-live.log"
SYSROOT="/usr/riscv64-linux-gnu"

[[ -f "$SDK/CMakeLists.txt" ]] ||
  { echo "ERROR: Livox SDK2 source is missing" >&2; exit 1; }
[[ -f "$SDK_BUILD/sdk_core/liblivox_lidar_sdk_shared.so" ]] ||
  { echo "ERROR: run scripts/run-livox-crosscheck.sh first" >&2; exit 1; }

mkdir -p "$(dirname "$PROBE")" "$(dirname "$REPORT")"
riscv64-linux-gnu-g++ -std=c++11 -O2 -pthread \
  -I"$SDK/include" \
  "$ROOT/src/mid360_probe.cpp" \
  -L"$SDK_BUILD/sdk_core" \
  -llivox_lidar_sdk_shared \
  -Wl,-rpath,'$ORIGIN/../../livox-sdk2-rv64/sdk_core' \
  -o "$PROBE"

echo "Running RV64 Mid-360 probe for ${SECONDS_TO_RUN} seconds"
export LD_LIBRARY_PATH="$SDK_BUILD/sdk_core${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
qemu-riscv64 -L "$SYSROOT" "$PROBE" "$CONFIG" "$SECONDS_TO_RUN" |
  tee "$REPORT"

