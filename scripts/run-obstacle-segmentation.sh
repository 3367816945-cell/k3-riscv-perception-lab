#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD="$ROOT/build/pcl"
INPUT="${1:-$ROOT/artifacts/mid360_live_cloud_10s.pcd}"
JSON="$ROOT/artifacts/mid360_obstacles.json"
OBSTACLES="$ROOT/artifacts/mid360_obstacles.pcd"

[[ -f "$INPUT" ]] || { echo "ERROR: missing input $INPUT" >&2; exit 1; }
mkdir -p "$BUILD"

cmake -S "$ROOT/src" -B "$BUILD" \
  -DCMAKE_BUILD_TYPE=Release \
  -DPCL_DEV_STAGE="$ROOT/build/deps/pcl"
cmake --build "$BUILD" --target obstacle_segmenter --parallel

"$BUILD/obstacle_segmenter" \
  --input "$INPUT" \
  --json "$JSON" \
  --pcd "$OBSTACLES" \
  --leaf 0.08 \
  --ground-threshold 0.06 \
  --clearance 0.10 \
  --cluster-tolerance 0.25 \
  --min-points 30

echo "obstacle_json=$JSON"
echo "obstacle_pcd=$OBSTACLES"

