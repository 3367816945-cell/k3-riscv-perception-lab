#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SOURCE="$ROOT/third_party/Livox-SDK2"
BUILD="$ROOT/build/livox-sdk2-rv64"
REPORT="$ROOT/reports/livox-sdk2-rv64-build.txt"
TOOLCHAIN="$ROOT/toolchains/riscv64-linux-gnu.cmake"

if [[ ! -f "$SOURCE/CMakeLists.txt" ]]; then
  echo "ERROR: Livox SDK2 source is missing at $SOURCE" >&2
  exit 1
fi

rm -f "$BUILD/CMakeCache.txt"
cmake -S "$SOURCE" -B "$BUILD" \
  -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN" \
  -DCMAKE_BUILD_TYPE=Release
cmake --build "$BUILD" --parallel

{
  echo "Livox SDK2 RISC-V cross-compilation"
  echo "timestamp_utc=$(date -Iseconds)"
  echo "source=$SOURCE"
  echo
  find "$BUILD" -type f \
    \( -name 'liblivox_lidar_sdk_*.a' -o -name 'liblivox_lidar_sdk_*.so' \) \
    -print -exec file {} \;
  echo
  SAMPLE="$BUILD/samples/livox_lidar_quick_start/livox_lidar_quick_start"
  if [[ -f "$SAMPLE" ]]; then
    file "$SAMPLE"
    riscv64-linux-gnu-readelf -h "$SAMPLE" |
      grep -E 'Class:|Machine:|Type:'
  fi
} | tee "$REPORT"

echo "Livox SDK2 RV64 cross-check: PASS"

