#!/bin/sh
set -eu

BIN=${BIN:-/root/k3-tools/vgicp_probe}
POINTS=${POINTS:-/root/k3-datasets/static_room_async_20261117/points.bin}
IMU=${IMU:-/root/k3-datasets/static_room_async_20261117/imu.bin}
OUT_ROOT=${OUT_ROOT:-/root/k3-datasets/hmp_ab_v2}
MAX_FRAMES=${MAX_FRAMES:-60}

mkdir -p "$OUT_ROOT"

common_args() {
  echo \
    --points "$POINTS" \
    --imu "$IMU" \
    --frame-ms 100 \
    --source-leaf 0.15 \
    --map-leaf 0.25 \
    --max-iterations 5 \
    --neighbors 7 \
    --min-frame-fill 0.8 \
    --max-frames "$MAX_FRAMES" \
    --print-every 1000
}

run_x100() {
  threads=$1
  output="$OUT_ROOT/x100_t$threads"
  log="$OUT_ROOT/x100_t$threads.log"
  start=$(date +%s%N)
  # shellcheck disable=SC2046
  taskset -c 0-7 "$BIN" $(common_args) \
    --threads "$threads" --output "$output" >"$log" 2>&1
  end=$(date +%s%N)
  echo "x100_t$threads wall_ns=$((end - start))"
}

run_a100() {
  threads=$1
  output="$OUT_ROOT/a100_t$threads"
  log="$OUT_ROOT/a100_t$threads.log"
  start=$(date +%s%N)
  # Register the shell before exec so the benchmark and its inherited pthreads
  # use A100; ordinary taskset cannot cross the HMP execution-class boundary.
  # shellcheck disable=SC2046
  sh -c 'echo 0 > /proc/set_ai_thread; exec "$0" "$@"' "$BIN" \
    $(common_args) --threads "$threads" --output "$output" >"$log" 2>&1
  end=$(date +%s%N)
  echo "a100_t$threads wall_ns=$((end - start))"
}

for threads in 1 4; do
  run_x100 "$threads"
  run_a100 "$threads"
done

for variant in x100_t1 a100_t1 x100_t4 a100_t4; do
  sha256sum \
    "$OUT_ROOT/$variant/trajectory.csv" \
    "$OUT_ROOT/$variant/iterations.csv" \
    "$OUT_ROOT/$variant/map.pcd"
done
