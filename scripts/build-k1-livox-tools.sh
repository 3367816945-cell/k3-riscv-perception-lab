#!/usr/bin/env bash
set -euo pipefail

SDK_ROOT="${1:-/opt/livox-sdk2}"
SOURCE_ROOT="${2:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
OUT="${3:-/opt/livox-sdk2/bin}"
MARCH="${MARCH:-rv64gcv_zba_zbb_zbc_zbs_zfh_zvfh}"

mkdir -p "$OUT"

g++ -std=c++17 -O3 -DNDEBUG \
  -march="$MARCH" -mabi=lp64d \
  -I"$SDK_ROOT/include" \
  "$SOURCE_ROOT/src/livox_record.cpp" \
  -L"$SDK_ROOT/lib" -llivox_lidar_sdk_shared \
  -Wl,-rpath,"$SDK_ROOT/lib" -pthread \
  -o "$OUT/livox_record"

g++ -std=c++17 -O3 -DNDEBUG \
  -march="$MARCH" -mabi=lp64d \
  -I"$SOURCE_ROOT/src" \
  "$SOURCE_ROOT/src/livox_inspect.cpp" \
  -o "$OUT/livox_inspect"

g++ -std=c++17 -O3 -DNDEBUG \
  -march="$MARCH" -mabi=lp64d \
  -I"$SDK_ROOT/include" -I"$SOURCE_ROOT/src" \
  "$SOURCE_ROOT/src/livox_offline_deskew.cpp" \
  -o "$OUT/livox_offline_deskew"

g++ -std=c++17 -O3 -DNDEBUG \
  -march="$MARCH" -mabi=lp64d \
  -I"$SDK_ROOT/include" -I"$SOURCE_ROOT/src" \
  "$SOURCE_ROOT/src/vgicp_probe.cpp" \
  -o "$OUT/vgicp_probe"

"$OUT/livox_record" 2>&1 | head -n 2 || true
"$OUT/livox_inspect" 2>&1 | head -n 2 || true
"$OUT/livox_offline_deskew" 2>&1 | head -n 2 || true
"$OUT/vgicp_probe" 2>&1 | head -n 2 || true
