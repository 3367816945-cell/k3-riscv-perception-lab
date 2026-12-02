#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPORT_DIR="$ROOT/reports"
INSTALL_ROOT="$ROOT/install/ros2"
mkdir -p "$REPORT_DIR"

set +u
source /opt/ros/humble/setup.bash
source "$INSTALL_ROOT/setup.bash"
set -u
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export ROS_LOCALHOST_ONLY=1

SUB_LOG="$REPORT_DIR/ros2-subscriber.log"
PUB_LOG="$REPORT_DIR/ros2-publisher.log"

timeout --signal=INT 13s ros2 run k3_sensor_probe cloud_subscriber \
  >"$SUB_LOG" 2>&1 &
SUB_PID=$!
sleep 2

timeout --signal=INT 9s ros2 run k3_sensor_probe cloud_publisher \
  --ros-args -p points:=64000 -p hz:=10.0 -p duration_s:=7.0 \
  >"$PUB_LOG" 2>&1 || true

sleep 1
wait "$SUB_PID" || true

python3 - "$SUB_LOG" "$PUB_LOG" <<'PY'
import re
import sys
from pathlib import Path

text = Path(sys.argv[1]).read_text(encoding="utf-8", errors="replace")
publisher_text = Path(sys.argv[2]).read_text(encoding="utf-8", errors="replace")
matches = re.findall(
    r"RESULT received=(\d+) bytes=(\d+) mean_latency_ms=([0-9.]+)",
    text,
)
if not matches:
    print(text[-3000:])
    raise SystemExit("ROS 2 probe did not produce a RESULT line")
received, total_bytes, latency = matches[-1]
received = int(received)
sent_matches = re.findall(r"RESULT sent=(\d+)", publisher_text)
expected = int(sent_matches[-1]) if sent_matches else 64
ratio = received / expected
print(
    f"ROS 2 probe: sent={expected} received={received} "
    f"ratio={ratio:.3f} bytes={total_bytes} mean_latency_ms={latency}"
)
if ratio < 0.95:
    raise SystemExit("ROS 2 receive ratio below 95%")
if float(latency) > 100.0:
    raise SystemExit("ROS 2 PointCloud2 mean latency above 100 ms")
print("ROS 2 PROBE: PASS")
PY

