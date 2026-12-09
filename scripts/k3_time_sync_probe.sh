#!/usr/bin/env bash
set -u

OUT="${1:?usage: k3_time_sync_probe.sh OUTPUT_DIR [INTERFACE ...]}"
shift
OUT_INTERFACES=("$@")
if [[ ${#OUT_INTERFACES[@]} -eq 0 ]]; then
  while IFS= read -r interface; do
    [[ -n "$interface" ]] && OUT_INTERFACES+=("$interface")
  done < <(
    ip -o link show up 2>/dev/null |
      awk -F': ' '{print $2}' |
      sed 's/@.*//' |
      grep -vx 'lo'
  )
fi
if [[ ${#OUT_INTERFACES[@]} -eq 0 ]]; then
  OUT_INTERFACES=(end0)
fi

mkdir -p "$OUT"

{
  date -u
  echo
  timedatectl 2>&1 || true
  echo
  hwclock -r 2>&1 || true
  echo
  echo "== clock devices =="
  ls -l /dev/ptp* /dev/pps* 2>&1 || true
  find /sys/class/ptp /sys/class/pps -maxdepth 2 -type f -print 2>/dev/null |
    sort | while read -r file; do
      printf '%s=' "$file"
      cat "$file" 2>/dev/null || true
    done
  echo
  echo "== clock services =="
  systemctl status systemd-timesyncd chrony ptp4l phc2sys 2>&1 || true
  ps -eo pid,comm,args | grep -E 'ptp4l|phc2sys|chronyd|gpsd|ts2phc' |
    grep -v grep || true
  echo
  echo "== clock tools =="
  for tool in ethtool ptp4l pmc phc2sys ts2phc chronyc gpsd; do
    if command -v "$tool" >/dev/null 2>&1; then
      echo "$tool=$(command -v "$tool")"
    else
      echo "$tool=MISSING"
    fi
  done
  if command -v chronyc >/dev/null 2>&1; then
    echo
    echo "== chrony tracking =="
    chronyc tracking 2>&1 || true
    echo
    echo "== chrony sources =="
    chronyc sources -v 2>&1 || true
  fi
} >"$OUT/clock-system.txt" 2>&1

for interface in "${OUT_INTERFACES[@]}"; do
  {
    echo "== interface $interface =="
    ip -details address show dev "$interface" 2>&1 || true
    echo
    ip -s link show dev "$interface" 2>&1 || true
    echo
    if command -v ethtool >/dev/null 2>&1; then
      ethtool -T "$interface" 2>&1 || true
      echo
      ethtool -S "$interface" 2>&1 |
        grep -Ei 'ptp|hwtstamp|tx.*time|rx.*time|timestamp' || true
    else
      echo "ethtool=MISSING"
    fi
  } >"$OUT/interface-$interface.txt" 2>&1
done

if command -v pmc >/dev/null 2>&1; then
  timeout 3 pmc -u -b 0 'GET TIME_STATUS_NP' \
    >"$OUT/ptp-time-status.txt" 2>&1 || true
  timeout 3 pmc -u -b 0 'GET PORT_DATA_SET' \
    >"$OUT/ptp-port-data.txt" 2>&1 || true
else
  echo "pmc=MISSING" >"$OUT/ptp-time-status.txt"
  echo "pmc=MISSING" >"$OUT/ptp-port-data.txt"
fi

{
  echo "interfaces=${OUT_INTERFACES[*]}"
  echo "ptp_devices=$(find /dev -maxdepth 1 -name 'ptp*' -print 2>/dev/null | tr '\n' ' ')"
  echo "pps_devices=$(find /dev -maxdepth 1 -name 'pps*' -print 2>/dev/null | tr '\n' ' ')"
  echo "ptp4l_present=$(command -v ptp4l >/dev/null 2>&1 && echo yes || echo no)"
  echo "phc2sys_present=$(command -v phc2sys >/dev/null 2>&1 && echo yes || echo no)"
  echo "chronyc_present=$(command -v chronyc >/dev/null 2>&1 && echo yes || echo no)"
  echo
  echo "This probe records capabilities and live state only."
  echo "It does not repair clock policy or prove LiDAR/camera hardware synchronization."
} >"$OUT/summary.txt"

cat "$OUT/summary.txt"
