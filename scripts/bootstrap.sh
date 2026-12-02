#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export DEBIAN_FRONTEND=noninteractive
export PIP_CACHE_DIR="$ROOT/cache/pip"
export XDG_CACHE_HOME="$ROOT/cache/xdg"
mkdir -p "$PIP_CACHE_DIR" "$XDG_CACHE_HOME" "$ROOT/build" "$ROOT/reports"

if [[ "$(id -u)" -ne 0 ]]; then
  echo "bootstrap.sh must run as root inside the K3-Lab WSL distribution" >&2
  exit 1
fi

# A stale ROS source must not break the base Ubuntu dependency install.
rm -f /etc/apt/sources.list.d/ros2.list
apt-get update
apt-get install -y --no-install-recommends \
  build-essential cmake git curl wget ca-certificates gnupg lsb-release \
  file jq python3 python3-pip python3-venv \
  binutils-riscv64-linux-gnu gcc-riscv64-linux-gnu g++-riscv64-linux-gnu \
  qemu-user qemu-user-static qemu-system-misc binfmt-support \
  opensbi u-boot-qemu cloud-image-utils qemu-utils sshpass \
  libeigen3-dev libtbb-dev libboost-dev libflann1.9 \
  libpcl-common1.12 libpcl-filters1.12 libpcl-kdtree1.12 \
  libpcl-features1.12 libpcl-search1.12 libpcl-octree1.12 \
  libpcl-sample-consensus1.12

PCL_STAGE="$ROOT/build/deps/pcl"
if [[ ! -f "$PCL_STAGE/usr/include/pcl-1.12/pcl/point_types.h" ]]; then
  mkdir -p "$ROOT/build/deps/downloads" "$PCL_STAGE"
  (
    cd "$ROOT/build/deps/downloads"
    apt-get download libpcl-dev libflann-dev
    for package in libpcl-dev_*.deb libflann-dev_*.deb; do
      dpkg-deb -x "$package" "$PCL_STAGE"
    done
  )
fi
ln -sfn "$PCL_STAGE/usr/include/pcl-1.12" /usr/local/include/pcl-1.12
ln -sfn "$PCL_STAGE/usr/include/flann" /usr/local/include/flann

ROS_KEY_FPR="C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654"
gpg --keyserver hkps://keyserver.ubuntu.com \
  --recv-keys "$ROS_KEY_FPR"
gpg --keyserver hkps://keyserver.ubuntu.com \
  --refresh-keys "$ROS_KEY_FPR"
gpg --batch --yes --export "$ROS_KEY_FPR" |
  gpg --batch --yes --dearmor \
    -o /usr/share/keyrings/ros-archive-keyring.gpg

cat > /etc/apt/sources.list.d/ros2.list <<EOF
deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main
EOF

apt-get update
apt-get install -y --no-install-recommends \
  python3-colcon-common-extensions python3-rosdep python3-vcstool \
  ros-humble-ros-base ros-humble-demo-nodes-cpp \
  ros-humble-rmw-cyclonedds-cpp

cat > /etc/profile.d/k3-ros.sh <<'EOF'
if [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
fi
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}
EOF

if ! grep -q "Managed by K3-Lab" /etc/wsl.conf 2>/dev/null; then
  cat >> /etc/wsl.conf <<'EOF'

# Managed by K3-Lab: do not inherit the long Windows PATH in this distro.
[interop]
appendWindowsPath=false
EOF
fi

printf '%s\n' "K3-Lab bootstrap completed at $(date -Iseconds)" > "$ROOT/reports/bootstrap.complete"
echo
echo "Installed:"
riscv64-linux-gnu-g++ --version | head -n 1
qemu-riscv64 --version | head -n 1
grep -m1 '^PRETTY_NAME=' /etc/os-release
set +u
source /opt/ros/humble/setup.bash
set -u
echo "ROS_DISTRO=$ROS_DISTRO"

