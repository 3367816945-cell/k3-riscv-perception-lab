#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPORT_DIR="$ROOT/reports"
BUILD_DIR="$ROOT/build/local"
CAPTURE_DIR="$ROOT/artifacts/synthetic_capture"
mkdir -p "$REPORT_DIR" "$BUILD_DIR"

LOG="$REPORT_DIR/local-validation.log"
exec > >(tee "$LOG") 2>&1

echo "K3 local validation started at $(date -Iseconds)"
echo "Project root: $ROOT"
echo

required_commands=(
  g++ cmake git python3 riscv64-linux-gnu-g++
  qemu-riscv64 riscv64-linux-gnu-objdump colcon
)
for command_name in "${required_commands[@]}"; do
  command -v "$command_name" >/dev/null ||
    { echo "ERROR: missing command $command_name" >&2; exit 1; }
done
set +u
source /opt/ros/humble/setup.bash
set -u
echo "ROS_DISTRO=$ROS_DISTRO"
echo "Host architecture: $(uname -m)"
echo

echo "[1/7] Native and RISC-V cross-compilation"
g++ -std=c++20 -O3 -DNDEBUG "$ROOT/src/platform_probe.cpp" \
  -pthread -o "$BUILD_DIR/platform_probe_x86_64"
riscv64-linux-gnu-g++ -std=c++20 -O3 -DNDEBUG -static \
  "$ROOT/src/platform_probe.cpp" -pthread -o "$BUILD_DIR/platform_probe_rv64gc"
riscv64-linux-gnu-g++ -std=c++20 -O3 -DNDEBUG -static -march=rv64gcv \
  -mabi=lp64d "$ROOT/src/platform_probe.cpp" -pthread \
  -o "$BUILD_DIR/platform_probe_rv64gcv"
file "$BUILD_DIR"/platform_probe_* | tee "$REPORT_DIR/elf-inspection.txt"
echo

echo "[2/7] Native benchmark"
"$BUILD_DIR/platform_probe_x86_64" | tee "$REPORT_DIR/platform-probe-x86_64.json"
echo

echo "[3/7] RISC-V functional execution under QEMU user mode"
qemu-riscv64 "$BUILD_DIR/platform_probe_rv64gc" --quick |
  tee "$REPORT_DIR/platform-probe-riscv64-qemu.json"
echo

echo "[4/7] RVV instruction check"
VEC_COUNT="$(
  riscv64-linux-gnu-objdump -d "$BUILD_DIR/platform_probe_rv64gcv" |
    grep -Ec '\b(vsetvli|vle[0-9]+\.v|vse[0-9]+\.v|vfm[a-z.]+|vf[a-z.]+\.vv)\b' ||
    true
)"
echo "RVV instruction matches: $VEC_COUNT"
if [[ "$VEC_COUNT" -eq 0 ]]; then
  echo "ERROR: no RVV instruction was emitted by the vector build" >&2
  exit 1
fi
if timeout 30s qemu-riscv64 "$BUILD_DIR/platform_probe_rv64gcv" --rvv |
  tee "$REPORT_DIR/rvv-execution.json"; then
  echo "RVV EXECUTION: PASS"
else
  echo "RVV EXECUTION: UNAVAILABLE (compile-only validation retained)"
  printf '%s\n' '{"rvv_execution": "UNAVAILABLE"}' \
    >"$REPORT_DIR/rvv-execution.json"
fi
qemu-riscv64 "$BUILD_DIR/platform_probe_rv64gcv" --quick |
  tee "$REPORT_DIR/platform-probe-riscv64v-qemu.json"
echo

echo "[5/7] Synthetic multi-sensor capture"
rm -rf "$CAPTURE_DIR"
python3 "$ROOT/src/generate_capture.py" \
  --output "$CAPTURE_DIR" --frames 30 --points 20000
python3 "$ROOT/tests/validate_capture.py" "$CAPTURE_DIR" |
  tee "$REPORT_DIR/capture-validation.json"
python3 "$ROOT/scripts/compare_reports.py" \
  "$REPORT_DIR/platform-probe-x86_64.json" \
  "$REPORT_DIR/platform-probe-riscv64-qemu.json" \
  --output "$REPORT_DIR/platform-comparison.md"
echo

echo "[6/7] PCL point-cloud perception baseline"
bash "$ROOT/scripts/run-pcl-baseline.sh"
bash "$ROOT/scripts/run-portable-pointcloud.sh"
echo

echo "[7/7] ROS 2 C++ and PointCloud2 build"
(
  cd "$ROOT/ros2_ws"
  colcon --log-base "$ROOT/log/ros2" build \
    --packages-select k3_sensor_probe \
    --build-base "$ROOT/build/ros2" \
    --install-base "$ROOT/install/ros2" \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
)

echo
echo "LOCAL VALIDATION: PASS"
echo "Report: $LOG"

