#!/usr/bin/env bash
set -euo pipefail

CONFIG="${1:-/opt/livox-sdk2/config/k1_mid360_config.json}"
OUT="${2:-/root/k3-datasets/capture-$(date -u +%Y%m%dT%H%M%SZ)}"
DURATION="${3:-60}"
INTERFACE="${4:-end0}"
RECORDER="/opt/livox-sdk2/bin/livox_record"
INSPECT="/opt/livox-sdk2/bin/livox_inspect"
CONTRACT="${SENSOR_CLOCK_CONTRACT:-}"

[[ -x "$RECORDER" ]] || {
  echo "ERROR: missing $RECORDER" >&2
  exit 2
}
[[ -x "$INSPECT" ]] || {
  echo "ERROR: missing $INSPECT" >&2
  exit 2
}
if [[ -n "$CONTRACT" && ! -f "$CONTRACT" ]]; then
  echo "ERROR: SENSOR_CLOCK_CONTRACT is not a file: $CONTRACT" >&2
  exit 2
fi

mkdir -p "$OUT"
ip link set "$INTERFACE" up
if ! ip -4 addr show dev "$INTERFACE" | grep -q '192\.168\.1\.6/24'; then
  nmcli connection up k1-direct ||
    ip address replace 192.168.1.6/24 dev "$INTERFACE"
fi

timeout --signal=TERM "$((DURATION + 5))" \
  tcpdump -i "$INTERFACE" -U -w "$OUT/raw.pcap" \
  'udp and host 192.168.1.102' </dev/null >"$OUT/tcpdump.log" 2>&1 &
TCPDUMP_PID=$!

cleanup() {
  wait "$TCPDUMP_PID" 2>/dev/null || true
}
trap cleanup EXIT

sleep 1
set +e
"$RECORDER" "$CONFIG" "$OUT" "$DURATION" | tee "$OUT/record.log"
RECORD_STATUS=${PIPESTATUS[0]}
set -e

wait "$TCPDUMP_PID" 2>/dev/null || true
trap - EXIT

set +e
"$INSPECT" "$OUT/points.bin" "$OUT/imu.bin" |
  tee "$OUT/inspect.json"
INSPECT_STATUS=${PIPESTATUS[0]}
set -e

pcap_packets=0
if [[ -s "$OUT/raw.pcap" ]]; then
  pcap_packets="$(tcpdump -nn -r "$OUT/raw.pcap" 2>/dev/null | wc -l || true)"
fi

{
  echo "record_status=$RECORD_STATUS"
  echo "inspect_status=$INSPECT_STATUS"
  echo "pcap_packets=$pcap_packets"
  echo "duration_s=$DURATION"
  echo "interface=$INTERFACE"
  echo "sensor_clock_contract=${CONTRACT:-unset}"
  ip -br addr show "$INTERFACE"
  ip route
  ip neigh show dev "$INTERFACE"
  for zone in /sys/class/thermal/thermal_zone*; do
    [[ -e "$zone/temp" ]] || continue
    printf '%s type=%s temp=%s\n' \
      "$zone" \
      "$(cat "$zone/type" 2>/dev/null || true)" \
      "$(cat "$zone/temp" 2>/dev/null || true)"
  done
} | tee "$OUT/validation.txt"

(
  cd "$OUT"
  sha256sum points.bin imu.bin raw.pcap summary.json inspect.json
  if [[ -f sensor_clock_contract.json ]]; then
    sha256sum sensor_clock_contract.json
  fi
) >"$OUT/SHA256SUMS"

echo "DATASET_RECORD_END output=$OUT"
echo "record_status=$RECORD_STATUS inspect_status=$INSPECT_STATUS pcap_packets=$pcap_packets"
exit "$RECORD_STATUS"
