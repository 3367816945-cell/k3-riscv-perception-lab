#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPORT_DIR="$ROOT/reports"
BUILD_DIR="$ROOT/build/local"
CAPTURE="$ROOT/artifacts/synthetic_capture/lidar/frame_000000.pcd"
mkdir -p "$REPORT_DIR" "$BUILD_DIR"

if [[ ! -f "$CAPTURE" ]]; then
  echo "ERROR: run the synthetic-capture step first" >&2
  exit 1
fi

g++ -std=c++17 -O3 -DNDEBUG "$ROOT/src/pointcloud_core.cpp" \
  -o "$BUILD_DIR/pointcloud_core_x86_64"
riscv64-linux-gnu-g++ -std=c++17 -O3 -DNDEBUG -static \
  "$ROOT/src/pointcloud_core.cpp" -o "$BUILD_DIR/pointcloud_core_rv64"

"$BUILD_DIR/pointcloud_core_x86_64" \
  --input "$CAPTURE" --frames 30 --leaf 0.15 --queries 2000 --k 10 |
  tee "$REPORT_DIR/pointcloud-core-x86_64.json"

qemu-riscv64 "$BUILD_DIR/pointcloud_core_rv64" \
  --input "$CAPTURE" --frames 2 --leaf 0.15 --queries 200 --k 10 |
  tee "$REPORT_DIR/pointcloud-core-riscv64-qemu.json"

