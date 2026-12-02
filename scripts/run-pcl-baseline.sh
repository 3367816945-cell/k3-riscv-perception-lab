#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="$ROOT/build/pcl"
REPORT_DIR="$ROOT/reports"
CAPTURE="$ROOT/artifacts/synthetic_capture"
mkdir -p "$BUILD_DIR" "$REPORT_DIR"

if [[ ! -f "$CAPTURE/lidar/frame_000000.pcd" ]]; then
  python3 "$ROOT/src/generate_capture.py" \
    --output "$CAPTURE" --frames 30 --points 20000
fi

rm -f "$BUILD_DIR/CMakeCache.txt"
cmake -S "$ROOT/src" -B "$BUILD_DIR" \
  -DCMAKE_BUILD_TYPE=Release \
  -DPCL_DEV_STAGE="$ROOT/build/deps/pcl"
cmake --build "$BUILD_DIR" --parallel

"$BUILD_DIR/pointcloud_pipeline" \
  --input "$CAPTURE/lidar/frame_000000.pcd" \
  --frames 30 --leaf 0.15 --knn-queries 5000 --k 10 |
  tee "$REPORT_DIR/pcl-pipeline-x86_64.json"

