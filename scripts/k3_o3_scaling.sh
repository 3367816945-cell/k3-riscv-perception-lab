#!/bin/sh
set -eu

BIN=${BIN:-/root/k3-tools/vgicp_probe}
POINTS=${POINTS:-/root/k3-datasets/static_room_async_20261117/points.bin}
IMU=${IMU:-/root/k3-datasets/static_room_async_20261117/imu.bin}
OUT_ROOT=${OUT_ROOT:-/root/k3-datasets/vgicp_scaling}
THREADS=${THREADS:-"1 2 4 8"}
MAX_FRAMES=${MAX_FRAMES:-0}

for threads in $THREADS; do
  case "$threads" in
    1) cpus=0 ;;
    2) cpus=0-1 ;;
    4) cpus=0-3 ;;
    8) cpus=0-7 ;;
    *)
      echo "threads=$threads exceeds the X100 execution class; refusing to mislabel oversubscription as 16 hardware cores" >&2
      exit 2
      ;;
  esac

  out="$OUT_ROOT/t${threads}"
  mkdir -p "$OUT_ROOT"
  start=$(date +%s%N)
  taskset -c "$cpus" "$BIN" \
    --points "$POINTS" \
    --imu "$IMU" \
    --output "$out" \
    --frame-ms 100 \
    --source-leaf 0.15 \
    --map-leaf 0.25 \
    --max-iterations 5 \
    --neighbors 7 \
    --min-frame-fill 0.8 \
    --threads "$threads" \
    --max-frames "$MAX_FRAMES" \
    --print-every 1000 >"$out.run.log" 2>&1
  end=$(date +%s%N)
  echo "threads=$threads cpus=$cpus wall_ns=$((end - start))"
done
