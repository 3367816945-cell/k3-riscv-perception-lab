#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SDK="$ROOT/third_party/Livox-SDK2"
SDK_BUILD="$ROOT/build/livox-sdk2-rv64"
CAPTURE="$ROOT/build/local/mid360_capture_rv64"
CONFIG="$ROOT/third_party/Livox-SDK2/samples/livox_lidar_quick_start/mid360_config.json"
OUTPUT="${1:-$ROOT/artifacts/mid360_live_cloud.pcd}"
SECONDS_TO_CAPTURE="${2:-2}"
SYSROOT="/usr/riscv64-linux-gnu"

[[ -f "$SDK_BUILD/sdk_core/liblivox_lidar_sdk_shared.so" ]] ||
  { echo "ERROR: run scripts/run-livox-crosscheck.sh first" >&2; exit 1; }

mkdir -p "$(dirname "$CAPTURE")" "$(dirname "$OUTPUT")"
riscv64-linux-gnu-g++ -std=c++11 -O2 -pthread \
  -I"$SDK/include" "$ROOT/src/mid360_capture.cpp" \
  -L"$SDK_BUILD/sdk_core" -llivox_lidar_sdk_shared \
  -o "$CAPTURE"

export LD_LIBRARY_PATH="$SDK_BUILD/sdk_core${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
qemu-riscv64 -L "$SYSROOT" "$CAPTURE" "$CONFIG" "$OUTPUT" "$SECONDS_TO_CAPTURE"

