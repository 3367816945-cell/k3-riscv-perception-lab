#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
STAMP="$(date -u +%Y%m%dT%H%M%SZ)"
OUT="$ROOT/reports/k3-$STAMP"
mkdir -p "$OUT"

{
  echo "timestamp_utc=$STAMP"
  echo "hostname=$(hostname)"
  uname -a
  echo
  cat /proc/cpuinfo
  echo
  cat /proc/meminfo
  echo
  df -h
  echo
  lscpu
} >"$OUT/platform.txt" 2>&1 || true

g++ -std=c++20 -O3 -DNDEBUG "$ROOT/src/platform_probe.cpp" \
  -pthread -o "$OUT/platform_probe"
"$OUT/platform_probe" | tee "$OUT/platform_probe.json"

if [[ -f /opt/ros/humble/setup.bash ]]; then
  set +u
  source /opt/ros/humble/setup.bash
  set -u
  {
    echo "ROS_DISTRO=$ROS_DISTRO"
    echo "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-unset}"
    ros2 pkg list | grep -E '^(rclcpp|sensor_msgs|rmw_cyclonedds_cpp)$' || true
  } >"$OUT/ros2.txt" 2>&1
else
  echo "ROS 2 Humble not installed" >"$OUT/ros2.txt"
fi

echo "K3 preflight report: $OUT"

