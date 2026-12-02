#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VM_DIR="$ROOT/artifacts/rv64-vm"
BASE_IMAGE="$VM_DIR/debian-13-generic-riscv64.qcow2"
DISK="$VM_DIR/k3-rv64-lab.qcow2"
SEED="$VM_DIR/seed.iso"
IMAGE_URL="https://cloud.debian.org/images/cloud/trixie/latest/debian-13-generic-riscv64.qcow2"
OPEN_SBI="/usr/lib/riscv64-linux-gnu/opensbi/generic/fw_jump.bin"
U_BOOT="/usr/lib/u-boot/qemu-riscv64_smode/u-boot.bin"
BOOT_LOG="$ROOT/reports/riscv-vm-boot.log"
VERIFY_LOG="$ROOT/reports/riscv-vm-probe.log"
VM_POINTCLOUD_LOG="$ROOT/reports/pointcloud-core-riscv64-vm.json"
LIVOX_SMOKE_LOG="$ROOT/reports/livox-sdk2-riscv64-vm-smoke.log"
SSH_OPTIONS=(
  -o StrictHostKeyChecking=no
  -o UserKnownHostsFile=/dev/null
  -o ConnectTimeout=3
  -p 2222
)

mode="${1:-run}"
mkdir -p "$VM_DIR" "$(dirname "$BOOT_LOG")"

for command_name in qemu-system-riscv64 qemu-img cloud-localds curl; do
  command -v "$command_name" >/dev/null ||
    { echo "ERROR: missing command $command_name" >&2; exit 1; }
done
[[ -f "$OPEN_SBI" ]] || { echo "ERROR: OpenSBI not found at $OPEN_SBI" >&2; exit 1; }
[[ -f "$U_BOOT" ]] || { echo "ERROR: U-Boot not found at $U_BOOT" >&2; exit 1; }

if [[ ! -s "$BASE_IMAGE" ]]; then
  echo "Downloading Debian 13 RISC-V cloud image (~414 MB)"
  curl -L --fail --retry 3 --continue-at - \
    --output "$BASE_IMAGE.part" "$IMAGE_URL"
  mv "$BASE_IMAGE.part" "$BASE_IMAGE"
fi

if [[ ! -s "$SEED" || "$ROOT/vm/user-data.yaml" -nt "$SEED" ||
      "$ROOT/vm/meta-data.yaml" -nt "$SEED" ]]; then
  cloud-localds "$SEED" "$ROOT/vm/user-data.yaml" "$ROOT/vm/meta-data.yaml"
fi

if [[ ! -s "$DISK" ]]; then
  qemu-img create -f qcow2 -F qcow2 -b "$BASE_IMAGE" "$DISK" 32G
fi

qemu_args=(
  -machine virt
  -cpu rv64
  -bios "$OPEN_SBI"
  -smp 4
  -m 4096
  -kernel "$U_BOOT"
  -drive "file=$DISK,format=qcow2,if=virtio"
  -drive "file=$SEED,format=raw,if=virtio,readonly=on"
  -netdev user,id=net0,hostfwd=tcp::2222-:22
  -device virtio-net-device,netdev=net0
  -nographic
)

case "$mode" in
  run)
    echo "Booting Debian 13 riscv64 under QEMU."
    echo "Exit QEMU with Ctrl-A then X."
    exec qemu-system-riscv64 "${qemu_args[@]}"
    ;;
  check)
    echo "Boot-checking Debian 13 riscv64 for up to 5 minutes"
    qemu-system-riscv64 "${qemu_args[@]}" >"$BOOT_LOG" 2>&1 &
    QEMU_PID=$!
    booted=0
    for _ in $(seq 1 150); do
      if grep -q "rv64-lab login:" "$BOOT_LOG" 2>/dev/null; then
        booted=1
        break
      fi
      if ! kill -0 "$QEMU_PID" 2>/dev/null; then
        break
      fi
      sleep 2
    done
    if kill -0 "$QEMU_PID" 2>/dev/null; then
      kill -TERM "$QEMU_PID" 2>/dev/null || true
    fi
    wait "$QEMU_PID" 2>/dev/null || true
    if [[ "$booted" -eq 1 ]]; then
      echo "RISCV VM BOOT: PASS"
    else
      tail -n 80 "$BOOT_LOG" >&2
      echo "RISCV VM BOOT: FAILED OR TIMED OUT" >&2
      exit 1
    fi
    ;;
  verify)
    command -v sshpass >/dev/null ||
      { echo "ERROR: missing command sshpass" >&2; exit 1; }
    [[ -x "$ROOT/build/local/platform_probe_rv64gc" ]] ||
      { echo "ERROR: run local validation first" >&2; exit 1; }

    echo "Booting RV64 VM and waiting for SSH"
    qemu-system-riscv64 "${qemu_args[@]}" >"$BOOT_LOG" 2>&1 &
    QEMU_PID=$!
    ssh_ready=0
    for _ in $(seq 1 150); do
      if sshpass -p k3lab ssh "${SSH_OPTIONS[@]}" k3@127.0.0.1 true \
        >/dev/null 2>&1; then
        ssh_ready=1
        break
      fi
      if ! kill -0 "$QEMU_PID" 2>/dev/null; then
        break
      fi
      sleep 2
    done

    if [[ "$ssh_ready" -eq 1 ]]; then
      sshpass -p k3lab scp -P 2222 \
        -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null \
        "$ROOT/build/local/platform_probe_rv64gc" k3@127.0.0.1:/tmp/k3_probe
      {
        sshpass -p k3lab ssh "${SSH_OPTIONS[@]}" k3@127.0.0.1 \
          'uname -a; uname -m; cat /etc/debian_version; chmod +x /tmp/k3_probe; /tmp/k3_probe --quick'
      } | tee "$VERIFY_LOG"
      if grep -q '"architecture": "riscv64"' "$VERIFY_LOG"; then
        echo "RISCV VM USERLAND: PASS"
      else
        echo "RISCV VM USERLAND: FAILED" >&2
        ssh_ready=0
      fi
    fi

    if kill -0 "$QEMU_PID" 2>/dev/null; then
      kill -TERM "$QEMU_PID" 2>/dev/null || true
    fi
    wait "$QEMU_PID" 2>/dev/null || true
    if [[ "$ssh_ready" -ne 1 ]]; then
      tail -n 80 "$BOOT_LOG" >&2
      echo "RISCV VM USERLAND: FAILED OR TIMED OUT" >&2
      exit 1
    fi
    ;;
  pcl-verify)
    command -v sshpass >/dev/null ||
      { echo "ERROR: missing command sshpass" >&2; exit 1; }
    [[ -x "$ROOT/build/local/pointcloud_core_rv64" ]] ||
      { echo "ERROR: run local validation first" >&2; exit 1; }
    [[ -f "$ROOT/artifacts/synthetic_capture/lidar/frame_000000.pcd" ]] ||
      { echo "ERROR: run local validation first" >&2; exit 1; }

    echo "Booting RV64 VM for the portable point-cloud baseline"
    qemu-system-riscv64 "${qemu_args[@]}" >"$BOOT_LOG" 2>&1 &
    QEMU_PID=$!
    ssh_ready=0
    for _ in $(seq 1 150); do
      if sshpass -p k3lab ssh "${SSH_OPTIONS[@]}" k3@127.0.0.1 true \
        >/dev/null 2>&1; then
        ssh_ready=1
        break
      fi
      if ! kill -0 "$QEMU_PID" 2>/dev/null; then
        break
      fi
      sleep 2
    done

    if [[ "$ssh_ready" -eq 1 ]]; then
      sshpass -p k3lab ssh "${SSH_OPTIONS[@]}" k3@127.0.0.1 \
        'mkdir -p /tmp/k3_pcl && rm -f /tmp/k3_pcl/pointcloud_core /tmp/k3_pcl/frame_000000.pcd'
      sshpass -p k3lab scp -P 2222 \
        -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null \
        "$ROOT/build/local/pointcloud_core_rv64" \
        "$ROOT/artifacts/synthetic_capture/lidar/frame_000000.pcd" \
        k3@127.0.0.1:/tmp/k3_pcl/
      sshpass -p k3lab ssh "${SSH_OPTIONS[@]}" k3@127.0.0.1 \
        'set -e; chmod +x /tmp/k3_pcl/pointcloud_core_rv64; /tmp/k3_pcl/pointcloud_core_rv64 --input /tmp/k3_pcl/frame_000000.pcd --frames 5 --leaf 0.15 --queries 1000 --k 10' |
        tee "$VM_POINTCLOUD_LOG"
      if grep -q '"implementation": "portable-kdtree"' "$VM_POINTCLOUD_LOG"; then
        echo "RISCV VM POINT-CLOUD PIPELINE: PASS"
      else
        echo "RISCV VM POINT-CLOUD PIPELINE: FAILED" >&2
        ssh_ready=0
      fi
    fi

    if kill -0 "$QEMU_PID" 2>/dev/null; then
      kill -TERM "$QEMU_PID" 2>/dev/null || true
    fi
    wait "$QEMU_PID" 2>/dev/null || true
    if [[ "$ssh_ready" -ne 1 ]]; then
      tail -n 80 "$BOOT_LOG" >&2
      echo "RISCV VM POINT-CLOUD PIPELINE: FAILED OR TIMED OUT" >&2
      exit 1
    fi
    ;;
  livox-smoke)
    command -v sshpass >/dev/null ||
      { echo "ERROR: missing command sshpass" >&2; exit 1; }
    LIVOX_BUILD="$ROOT/build/livox-sdk2-rv64"
    [[ -x "$LIVOX_BUILD/samples/livox_lidar_quick_start/livox_lidar_quick_start" ]] ||
      { echo "ERROR: run scripts/run-livox-crosscheck.sh first" >&2; exit 1; }

    echo "Booting RV64 VM for the Livox SDK2 loader smoke test"
    qemu-system-riscv64 "${qemu_args[@]}" >"$BOOT_LOG" 2>&1 &
    QEMU_PID=$!
    ssh_ready=0
    for _ in $(seq 1 150); do
      if sshpass -p k3lab ssh "${SSH_OPTIONS[@]}" k3@127.0.0.1 true \
        >/dev/null 2>&1; then
        ssh_ready=1
        break
      fi
      if ! kill -0 "$QEMU_PID" 2>/dev/null; then
        break
      fi
      sleep 2
    done

    if [[ "$ssh_ready" -eq 1 ]]; then
      sshpass -p k3lab ssh "${SSH_OPTIONS[@]}" k3@127.0.0.1 \
        'mkdir -p /tmp/livox && rm -f /tmp/livox/*'
      sshpass -p k3lab scp -P 2222 \
        -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null \
        "$LIVOX_BUILD/samples/livox_lidar_quick_start/livox_lidar_quick_start" \
        "$LIVOX_BUILD/sdk_core/liblivox_lidar_sdk_shared.so" \
        "$ROOT/third_party/Livox-SDK2/samples/livox_lidar_quick_start/mid360_config.json" \
        k3@127.0.0.1:/tmp/livox/
      sshpass -p k3lab ssh "${SSH_OPTIONS[@]}" k3@127.0.0.1 \
        'set -e; chmod +x /tmp/livox/livox_lidar_quick_start; export LD_LIBRARY_PATH=/tmp/livox; timeout 8s /tmp/livox/livox_lidar_quick_start /tmp/livox/mid360_config.json' \
        >"$LIVOX_SMOKE_LOG" 2>&1 || true
      cat "$LIVOX_SMOKE_LOG"
      if grep -Eqi 'illegal instruction|cannot execute binary|error while loading|symbol lookup error' \
        "$LIVOX_SMOKE_LOG"; then
        echo "LIVOX SDK2 RV64 SMOKE: FAILED" >&2
        ssh_ready=0
      else
        echo "LIVOX SDK2 RV64 SMOKE: PASS"
      fi
    fi

    if kill -0 "$QEMU_PID" 2>/dev/null; then
      kill -TERM "$QEMU_PID" 2>/dev/null || true
    fi
    wait "$QEMU_PID" 2>/dev/null || true
    if [[ "$ssh_ready" -ne 1 ]]; then
      tail -n 80 "$BOOT_LOG" >&2
      echo "LIVOX SDK2 RV64 SMOKE: FAILED OR TIMED OUT" >&2
      exit 1
    fi
    ;;
  *)
    echo "Usage: $0 [run|check|verify|pcl-verify|livox-smoke]" >&2
    exit 2
    ;;
esac

