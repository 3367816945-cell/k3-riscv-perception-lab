#!/usr/bin/env bash
set -euo pipefail

PROBE="/opt/livox-sdk2/bin/mid360_probe_k1"
CAPTURE="/opt/livox-sdk2/bin/mid360_capture_k1"
CONFIG="/opt/livox-sdk2/config/k1_mid360_config.json"
DURATION="${1:-20}"
CAPTURE_SECONDS="${2:-10}"
OUT="/root/k1-mid360-$(date -u +%Y%m%dT%H%M%SZ)"

mkdir -p "$OUT"
exec > >(tee -a "$OUT/run.log") 2>&1

echo "K1_OFFLINE_CAPTURE_BEGIN"
echo "output=$OUT"
echo "duration_s=$DURATION"
echo "capture_s=$CAPTURE_SECONDS"

for path in "$PROBE" "$CAPTURE" "$CONFIG"; do
  if [[ ! -e "$path" ]]; then
    echo "ERROR: missing $path"
    exit 2
  fi
done

ip link set end0 up
if ! ip -4 addr show dev end0 | grep -q '192\.168\.1\.6/24'; then
  nmcli connection up k1-direct ||
    ip address replace 192.168.1.6/24 dev end0
fi

{
  date -u
  uname -a
  ip -br addr show end0
  ip route
  ip neigh show dev end0
  free -h
  df -h /
  for zone in /sys/class/thermal/thermal_zone*; do
    [[ -e "$zone/temp" ]] || continue
    printf '%s type=%s temp=%s\n' \
      "$zone" \
      "$(cat "$zone/type" 2>/dev/null || true)" \
      "$(cat "$zone/temp" 2>/dev/null || true)"
  done
} >"$OUT/platform.txt"

set +e
"$PROBE" "$CONFIG" "$DURATION" | tee "$OUT/probe.log"
probe_status=${PIPESTATUS[0]}
set -e
echo "probe_status=$probe_status" | tee "$OUT/status.txt"

if [[ "$probe_status" -eq 0 ]]; then
  set +e
  "$CAPTURE" "$CONFIG" "$OUT/cloud.pcd" "$CAPTURE_SECONDS" |
    tee "$OUT/capture.log"
  capture_status=${PIPESTATUS[0]}
  set -e
  echo "capture_status=$capture_status" | tee -a "$OUT/status.txt"
else
  echo "capture_status=skipped" | tee -a "$OUT/status.txt"
fi

{
  ip -br addr show end0
  ip route
  ip neigh show dev end0
  free -h
  for zone in /sys/class/thermal/thermal_zone*; do
    [[ -e "$zone/temp" ]] || continue
    printf '%s type=%s temp=%s\n' \
      "$zone" \
      "$(cat "$zone/type" 2>/dev/null || true)" \
      "$(cat "$zone/temp" 2>/dev/null || true)"
  done
} >"$OUT/platform-after.txt"

echo "K1_OFFLINE_CAPTURE_END $OUT"
