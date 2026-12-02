#!/usr/bin/env bash
set -euo pipefail

DATASET="${1:?usage: run-vgicp-probe.sh DATASET_DIR OUTPUT_DIR [PROBE]}"
OUTPUT="${2:?usage: run-vgicp-probe.sh DATASET_DIR OUTPUT_DIR [PROBE]}"
PROBE="${3:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/build/native/vgicp_probe}"

[[ -x "$PROBE" ]] || {
  echo "ERROR: missing probe executable: $PROBE" >&2
  exit 2
}
[[ -f "$DATASET/points.bin" && -f "$DATASET/imu.bin" ]] || {
  echo "ERROR: dataset must contain points.bin and imu.bin" >&2
  exit 2
}

"$PROBE" \
  --points "$DATASET/points.bin" \
  --imu "$DATASET/imu.bin" \
  --output "$OUTPUT" \
  --frame-ms 100 \
  --source-leaf 0.15 \
  --map-leaf 0.25 \
  --max-iterations 5 \
  --neighbors 7 \
  --min-frame-fill 0.8 \
  --print-every 100
