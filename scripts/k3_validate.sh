#!/usr/bin/env bash
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${1:-$ROOT/out/k3-$(date +%Y%m%dT%H%M%S)}"
MODE="${K3_VALIDATION_MODE:-quick}"
DATASET="${K3_DATASET_DIR:-}"
BIN="$OUT/bin"

mkdir -p "$OUT" "$BIN"

status_file="$OUT/step-status.tsv"
printf 'step\tresult\tlog\n' >"$status_file"

run_step() {
  local name="$1"
  shift
  local log="$OUT/$name.log"
  "$@" >"$log" 2>&1
  local rc=$?
  if [[ $rc -eq 0 ]]; then
    printf '%s\tPASS\t%s\n' "$name" "$log" >>"$status_file"
  else
    printf '%s\tFAIL(%d)\t%s\n' "$name" "$rc" "$log" >>"$status_file"
  fi
  return $rc
}

snapshot_hardware() {
  local name="$1"
  {
    date -u
    uptime
    echo
    echo "== thermal =="
    for zone in /sys/class/thermal/thermal_zone*; do
      [[ -r "$zone/temp" ]] || continue
      printf '%s type=%s temp=%s\n' \
        "$zone" "$(cat "$zone/type" 2>/dev/null)" "$(cat "$zone/temp")"
    done
    echo
    echo "== fans =="
    for fan in /sys/class/hwmon/hwmon*/fan*_input; do
      [[ -r "$fan" ]] || continue
      echo "$fan=$(cat "$fan")"
    done
    echo
    echo "== cpu frequency =="
    for cpu in /sys/devices/system/cpu/cpu[0-9]*; do
      [[ -r "$cpu/cpufreq/scaling_cur_freq" ]] || continue
      echo "$(basename "$cpu") $(cat "$cpu/cpufreq/scaling_cur_freq") kHz"
    done
    echo
    echo "== cpu idle/allowed =="
    cat /proc/self/status | grep -E 'Cpus_allowed|Cpus_allowed_list'
    cat /sys/devices/system/cpu/online
  } >"$OUT/$name.txt" 2>&1
}

snapshot_hardware before

if [[ -f "$ROOT/scripts/k3_time_sync_probe.sh" ]]; then
  run_step time_sync_probe bash "$ROOT/scripts/k3_time_sync_probe.sh" \
    "$OUT/time-sync" end0 enP2p1s0 || true
fi

{
  uname -a
  echo
  lscpu
  echo
  cat /proc/device-tree/model 2>/dev/null || true
  echo
  cat /proc/meminfo
  echo
  df -h
  echo
  findmnt -T /
  echo
  lsblk -o NAME,ROT,RM,SIZE,TYPE,MOUNTPOINTS 2>/dev/null || true
  echo
  ip -br link 2>/dev/null || true
  echo
  ip -br address 2>/dev/null || true
  echo
  timedatectl 2>/dev/null || true
  echo
  hwclock -r 2>/dev/null || true
  echo
  cat /proc/cmdline
  echo
  cat /sys/devices/system/cpu/possible
  cat /sys/devices/system/cpu/present
  cat /sys/devices/system/cpu/online
} >"$OUT/platform.txt" 2>&1

run_step hmp_build g++ -O2 -fno-tree-vectorize -pthread \
  "$ROOT/tools/k3_hmp_probe.cpp" -o "$BIN/k3_hmp_probe"
run_step vector_build g++ -O3 -march=rv64gcv -mabi=lp64d \
  -fno-tree-vectorize "$ROOT/tools/k3_vector_throughput.cpp" \
  -o "$BIN/k3_vector_throughput"
run_step rvv_build g++ -O2 -march=rv64gcv -mabi=lp64d \
  "$ROOT/tools/rvv_intrinsic_probe.cpp" -o "$BIN/rvv_intrinsic_probe"
run_step platform_build g++ -std=c++20 -O3 -DNDEBUG \
  "$ROOT/src/platform_probe.cpp" -pthread -o "$BIN/platform_probe"

if [[ -x "$BIN/k3_hmp_probe" ]]; then
  run_step hmp_direct "$BIN/k3_hmp_probe" --workers 2 || true
  run_step hmp_main_ai "$BIN/k3_hmp_probe" --register-main --workers 2 || true
  run_step hmp_all_ai "$BIN/k3_hmp_probe" --register-main \
    --register-workers --workers 8 || true
  run_step hmp_mixed "$BIN/k3_hmp_probe" --register-workers --workers 8 || true
fi

if [[ -x "$BIN/k3_vector_throughput" ]]; then
  run_step vector_x100 taskset -c 0 "$BIN/k3_vector_throughput" 4096 || true
  run_step vector_a100 sh -c \
    'echo 0 > /proc/set_ai_thread; exec "$0" 4096' \
    "$BIN/k3_vector_throughput" || true
fi

if [[ -x "$BIN/rvv_intrinsic_probe" ]]; then
  run_step rvv_x100 taskset -c 0 "$BIN/rvv_intrinsic_probe" || true
  run_step rvv_a100 sh -c \
    'echo 0 > /proc/set_ai_thread; exec "$0"' \
    "$BIN/rvv_intrinsic_probe" || true
fi

if [[ -x "$BIN/platform_probe" ]]; then
  run_step platform_probe taskset -c 0-7 "$BIN/platform_probe" --quick || true
fi

opencl_log="$OUT/opencl.log"
if [[ -f /usr/include/CL/cl.h || -f /usr/local/include/CL/cl.h ]]; then
  if g++ -O2 "$ROOT/tools/opencl_probe.cpp" -lOpenCL \
      -o "$BIN/opencl_probe" >"$opencl_log" 2>&1; then
    run_step opencl_compute "$BIN/opencl_probe" || true
  else
    printf 'opencl_compute\tSKIP(build)\t%s\n' "$opencl_log" \
      >>"$status_file"
  fi
else
  echo "OpenCL headers not installed" >"$opencl_log"
  printf 'opencl_compute\tSKIP(no headers)\t%s\n' "$opencl_log" \
    >>"$status_file"
fi

{
  echo "== AI DMA nodes =="
  ls -l /dev/ai_dma /dev/aidma_list /dev/udma /dev/dma_msi 2>&1 || true
  echo
  echo "== ONNX Runtime =="
  find /usr/lib /usr/local/lib -maxdepth 3 \
    \( -name 'libonnxruntime*.so*' -o -name 'libspacemit_ep*.so*' \) \
    -print 2>/dev/null | sort
  echo
  echo "== ONNX headers =="
  find /usr/include /usr/local/include -maxdepth 5 \
    -name 'onnxruntime_c_api.h' -print 2>/dev/null | sort
  echo
  echo "== AI proc interface =="
  ls -l /proc/set_ai_thread 2>&1 || true
} >"$OUT/ai-runtime.txt" 2>&1

vgicp_build_log="$OUT/vgicp_build.log"
if [[ -f "$ROOT/include/livox_lidar_def.h" ]]; then
  if g++ -O3 -march=rv64gcv -mabi=lp64d -pthread -std=c++17 \
      -I"$ROOT/include" -I"$ROOT/src" \
      "$ROOT/src/vgicp_probe.cpp" -o "$BIN/vgicp_probe" \
      >"$vgicp_build_log" 2>&1; then
    printf 'vgicp_build\tPASS\t%s\n' "$vgicp_build_log" >>"$status_file"
  else
    printf 'vgicp_build\tFAIL\t%s\n' "$vgicp_build_log" >>"$status_file"
  fi
else
  echo "missing include/livox_lidar_def.h" >"$vgicp_build_log"
  printf 'vgicp_build\tSKIP(no header)\t%s\n' "$vgicp_build_log" \
    >>"$status_file"
fi

run_vgicp() {
  local name="$1"
  local threads="$2"
  local frames="$3"
  local output="$OUT/vgicp/$name"
  local log="$OUT/$name.log"
  mkdir -p "$OUT/vgicp"
  local start
  local end
  start=$(date +%s%N)
  taskset -c 0-7 "$BIN/vgicp_probe" \
    --points "$DATASET/points.bin" \
    --imu "$DATASET/imu.bin" \
    --output "$output" \
    --frame-ms 100 \
    --source-leaf 0.15 \
    --map-leaf 0.25 \
    --max-iterations 5 \
    --neighbors 7 \
    --min-frame-fill 0.8 \
    --max-frames "$frames" \
    --print-every 1000 \
    --threads "$threads" >"$log" 2>&1
  local rc=$?
  end=$(date +%s%N)
  if [[ $rc -eq 0 ]]; then
    printf 'wall_ns=%d\n' "$((end - start))" >>"$log"
    printf '%s\tPASS(%d ns)\t%s\n' "$name" "$((end - start))" "$log" \
      >>"$status_file"
  else
    printf '%s\tFAIL(%d)\t%s\n' "$name" "$rc" "$log" >>"$status_file"
  fi
  return $rc
}

if [[ -x "$BIN/vgicp_probe" && -f "$DATASET/points.bin" &&
      -f "$DATASET/imu.bin" ]]; then
  if [[ "$MODE" == "full" || "$MODE" == "stress" ]]; then
    run_vgicp vgicp_600_t4 4 600 || true
    run_vgicp vgicp_600_t8 8 600 || true
    if [[ -d "$OUT/vgicp/vgicp_600_t4" &&
          -d "$OUT/vgicp/vgicp_600_t8" ]]; then
      sha256sum \
        "$OUT/vgicp/vgicp_600_t4/trajectory.csv" \
        "$OUT/vgicp/vgicp_600_t4/iterations.csv" \
        "$OUT/vgicp/vgicp_600_t4/map.pcd" \
        "$OUT/vgicp/vgicp_600_t8/trajectory.csv" \
        "$OUT/vgicp/vgicp_600_t8/iterations.csv" \
        "$OUT/vgicp/vgicp_600_t8/map.pcd" \
        >"$OUT/vgicp-hashes.txt" 2>&1
      for artifact in trajectory.csv iterations.csv map.pcd; do
        if cmp -s "$OUT/vgicp/vgicp_600_t4/$artifact" \
            "$OUT/vgicp/vgicp_600_t8/$artifact"; then
          printf 'vgicp_hash_%s\tPASS(identical)\t%s\n' \
            "$artifact" "$OUT/vgicp-hashes.txt" >>"$status_file"
        else
          printf 'vgicp_hash_%s\tFAIL(mismatch)\t%s\n' \
            "$artifact" "$OUT/vgicp-hashes.txt" >>"$status_file"
        fi
      done
    fi
  else
    run_vgicp vgicp_60_t1 1 60 || true
    run_vgicp vgicp_60_t4 4 60 || true
    run_vgicp vgicp_60_t8 8 60 || true
    if [[ -d "$OUT/vgicp/vgicp_60_t1" &&
          -d "$OUT/vgicp/vgicp_60_t8" ]]; then
      sha256sum \
        "$OUT/vgicp/vgicp_60_t1/trajectory.csv" \
        "$OUT/vgicp/vgicp_60_t1/iterations.csv" \
        "$OUT/vgicp/vgicp_60_t1/map.pcd" \
        "$OUT/vgicp/vgicp_60_t8/trajectory.csv" \
        "$OUT/vgicp/vgicp_60_t8/iterations.csv" \
        "$OUT/vgicp/vgicp_60_t8/map.pcd" \
        >"$OUT/vgicp-hashes.txt" 2>&1
      for artifact in trajectory.csv iterations.csv map.pcd; do
        if cmp -s "$OUT/vgicp/vgicp_60_t1/$artifact" \
            "$OUT/vgicp/vgicp_60_t8/$artifact"; then
          printf 'vgicp_hash_%s\tPASS(identical)\t%s\n' \
            "$artifact" "$OUT/vgicp-hashes.txt" >>"$status_file"
        else
          printf 'vgicp_hash_%s\tFAIL(mismatch)\t%s\n' \
            "$artifact" "$OUT/vgicp-hashes.txt" >>"$status_file"
        fi
      done
    fi
  fi
else
  printf 'vgicp\tSKIP(no binary or dataset)\t\n' >>"$status_file"
fi

if [[ "$MODE" == "stress" ]]; then
  duration="${K3_STRESS_SECONDS:-1800}"
  run_step stress_load bash -c \
    'end=$((SECONDS + $1)); for c in 0 1 2 3 4 5 6 7; do taskset -c "$c" bash -c '\''limit=$1; while ((SECONDS < limit)); do :; done'\'' bash "$end" & done; wait' \
    bash "$duration" || true
fi

snapshot_hardware after

echo "validation_mode=$MODE" >"$OUT/summary.txt"
echo "dataset=$DATASET" >>"$OUT/summary.txt"
echo "result_dir=$OUT" >>"$OUT/summary.txt"
printf 'passed=%s failed=%s skipped=%s\n' \
  "$(grep -c $'\tPASS' "$status_file" || true)" \
  "$(grep -c $'\tFAIL' "$status_file" || true)" \
  "$(grep -c $'\tSKIP' "$status_file" || true)" \
  >>"$OUT/summary.txt"

cat "$OUT/summary.txt"
cat "$status_file"
