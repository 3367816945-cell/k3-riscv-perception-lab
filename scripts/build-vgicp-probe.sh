#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CXX="${CXX:-g++}"
OUTPUT="${1:-$ROOT/build/native/vgicp_probe}"
LIVOX_SDK2_ROOT="${LIVOX_SDK2_ROOT:-$ROOT/third_party/Livox-SDK2}"
LIVOX_HEADER="$LIVOX_SDK2_ROOT/include/livox_lidar_def.h"

[[ -f "$LIVOX_HEADER" ]] || {
  echo "ERROR: missing Livox SDK2 header: $LIVOX_HEADER" >&2
  echo "Set LIVOX_SDK2_ROOT or clone Livox-SDK2 under third_party." >&2
  exit 2
}

ARCH_FLAGS=()
if [[ "$(uname -m)" == "riscv64" && -z "${VGICP_CXXFLAGS:-}" ]]; then
  # K3 supports RVV. Use VGICP_CXXFLAGS to select a different ISA.
  ARCH_FLAGS=(-march=rv64gcv -mabi=lp64d)
fi
USER_FLAGS=()
if [[ -n "${VGICP_CXXFLAGS:-}" ]]; then
  read -r -a USER_FLAGS <<<"$VGICP_CXXFLAGS"
fi

mkdir -p "$(dirname "$OUTPUT")"
"$CXX" "${USER_FLAGS[@]}" "${ARCH_FLAGS[@]}" \
  -std=c++17 -O3 -DNDEBUG -pthread \
  -I"$LIVOX_SDK2_ROOT/include" \
  -I"$ROOT/src" \
  "$ROOT/src/vgicp_probe.cpp" \
  -o "$OUTPUT"

echo "$OUTPUT"
