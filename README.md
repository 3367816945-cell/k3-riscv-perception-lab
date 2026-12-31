# RISC-V K3 LiDAR-Inertial Odometry

**English** | [简体中文](README.zh-CN.md)

A pure C++17 **3D LiDAR-Inertial Odometry (LIO) and real-time mapping engine** targeting **SpacemiT K3** (8-core RISC-V `RV64GCV` + `RVA23` X100), written from scratch without ROS, Eigen, or PCL.

The core SLAM pipeline and RISC-V optimizations are **sensor-agnostic** and work with mainstream 3D LiDARs via a pluggable packet-decoder interface (`include/k3_lio/lidar_source.hpp`), including **Livox Mid-360** (`--lidar mid360`), **SkylandX C01 / RoboLidar V65** (`--lidar skylandx_c01`), and arbitrary 3D LiDARs over a generic binary UDP stream (`--lidar generic`).

All real-time localization and mapping run exclusively on K3's 8 X100 cores (33.2 MB peak RSS), leaving **all 8 A100 AI/vector cores 100% free** for vision and detection models.

![3D Voxel Map on SpacemiT K3](docs/assets/skylandx-c01-high-precision-map.png)

## Measured Benchmarks on SpacemiT K3

Measured on **SpacemiT K3** (8× X100, Bianbu 4.0.8 Linux, `g++ 15.2.0`) with **SkylandX C01 / RoboLidar V65** (216k pts/s + 200 Hz IMU):

| Workload | Mode | Voxel Size | Latency P50 / P99 | Accuracy & Throughput |
| --- | --- | ---: | ---: | --- |
| Indoor static, 10 s (81,211 voxels) | 10 Hz Point-to-Plane ICP | 6 cm | **4.25 / 6.97 ms** | 1.30 mm drift, **23.3× real-time** |
| Indoor static, 10 s (80,967 voxels) | 10 Hz 18-DoF ES-IEKF (`--deskew-se3`) | 6 cm | **4.63 / 9.33 ms** | **0.86 mm** drift, **21.6× real-time** |
| Handheld 3-axis motion, 25 s (5,929 voxels) | 10 Hz ES-IEKF + SE(3) deskew + ZUPT | 8 cm | **1.53 / 4.16 ms** | **98.8%** convergence (247/250), **65.4× real-time** |
| Live UDP stream, 10 s (real radar) | 10 Hz Point-to-Plane ICP | 6 cm | **5.52 ms** (1.59 ms compute) | 2.08 mm drift, 97.9% convergence |
| Single-core RVV 1.0 kernel, 4,096 pairs | `accumulate_p2p_chunk` (FP64) | — | **147.4 µs** (scalar 702.7 µs) | **4.77×** speedup, max rel error `1.41e-15` |
| Single-core SE(3) Pose Graph, 60 m 3D loop | 60 keyframes, 7 LM iters | — | **142.2 ms** (background) | **822.8 mm → 0.000 mm** closure (`jac_err=3.19e-10`) |
| **ROS 2 Jazzy Node** (`live_10s`, 62k voxels) | 10 Hz ES-IEKF + RVV 1.0 + 8-core voxelizer | 6 cm | **6.00 ms** (5.77 ms LIO + 0.23 ms ROS I/O) | **0.74 mm** drift @ 4 s, **57.2 MB** RSS (**16.7× RT**) |

- **Memory footprint**: **33.2 MB** peak Max RSS at 6 cm / 81k voxels (0.21% of K3's 16 GB RAM).
- **K3 X100 hardware probe**: `tools/k3_uarch_probe.cpp` measures L1D/L2/DDR latency & bandwidth, dual-cluster coherency, `futex` vs `Zihintpause` barrier cost, and RVV 1.0 throughput. See [docs/K3_X100_UARCH.md](docs/K3_X100_UARCH.md).

## Architecture & Key Optimizations

```text
3D LiDAR + IMU (Livox Mid-360 / SkylandX C01 / Generic K3LI UDP / Offline Binary)
  ├── Sensor Adapter Layer (include/k3_lio/lidar_source.hpp)
  ├── Range Filtering & IMU Motion Deskew
  ├── Lock-Free 8-Core Spatial-Slab Voxel-Grid Downsampling
  ├── 4×4×4 Voxel Block Hash Map (64-bit Occupancy Bitmask + RVA23 ctz + 44 B FP32 Storage)
  ├── Point-to-Plane ICP + RVV 1.0 SoA Hessian Reduction (Zero Vector Register Spills)
  ├── 18-DoF Error-State IEKF (Gravity Alignment + ZUPT)
  └── Incremental PCD Map + Zero-Dependency WebGL2 Viewer (HTTP/SSE)
```

- **Sensor-Agnostic Core**: All 6 headers in `include/k3_lio/` are pure C++17 with zero ROS, Eigen, PCL, or vendor SDK dependencies. `LivoxCompatibleUdpDecoder` decodes both Livox Mid-360 (64-bit timestamps) and SkylandX C01/V65 (32-bit unwrapped timestamps) directly from UDP; `GenericBinaryUdpDecoder` (`K3LI` format) accepts arbitrary 3D LiDARs.
- **4×4×4 Voxel Block Hash Map**: Groups 64 voxels per hash entry with a `uint64_t` occupancy bitmask and RVA23 `Zbb ctz` bit-scan, cutting 27-neighbor hash probes from 27 down to an average of 2.4, reducing L1 cache misses by 33.1% and branch misses by 40.8%. Mixed-precision 44-byte `float32` storage with `float64` math cuts map RAM by 61% with zero drift regression.
- **RVV 1.0 & RVA23 Execution**: Structure-of-Arrays (SoA) FP64 point-to-plane Hessian accumulation achieves 4.85× single-core speedup with zero vector register spills (`vfmacc.vv=35`, `vfredusum=28`). Full RVA23 flags (`-march=rv64gcv_zba_zbb_zbc_zbs_zfa_zicond`) eliminate software `floor()` calls.
- **Locality-Preserving Concurrency**: 8-core lock-free voxelization partitions points by 32 cm spatial slabs rather than random hashes, preserving 3D cache locality. A `Zihintpause` spin-then-park barrier (`seq_cst` for RVWMO safety) cuts 8-thread barrier latency from 33.2 µs (`futex`) to 0.83 µs while idling at 0% CPU between frames.
- **Targetless Calibration**: `tools/calibrate_lidar_imu.py` estimates LiDAR-IMU rotation, time offset, and biases from 25 s of handheld 3-axis motion using Wahba/SVD and angular-velocity cross-correlation (`cos_sim=0.970`, `-4.0 ms` offset).

## Quick Start

### 1. Build & Run Unit Tests (CMake on K3 / Linux)
```bash
git clone https://github.com/3367816945-cell/k3-riscv-perception-lab.git
cd k3-riscv-perception-lab

# Auto-enables RV64GCV + RVA23 on riscv64
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j

# Run all 6 unit tests (RVV kernels, VoxelBlockMap, gravity alignment, ZUPT, LiDAR adapters)
ctest --test-dir build --output-on-failure

# Standalone benchmarks
./build/rvv_kernel_bench
./build/k3_uarch_probe
```

### 2. Live UDP Mapping (Livox Mid-360, SkylandX C01, or Generic LiDAR)
```bash
# Livox Mid-360 (64-bit timestamps, default ports 56301 / 56401)
./build/vgicp_probe --live-udp 192.168.1.50 --lidar mid360 \
  --seconds 30 --high-precision --threads 8 --output ./out_mid360

# SkylandX C01 / RoboLidar V65
./build/vgicp_probe --live-udp 192.168.100.150 --lidar skylandx_c01 \
  --seconds 30 --high-precision --threads 8 --output ./out_c01

# Any 3D LiDAR via generic K3LI UDP stream (custom ports optional)
./build/vgicp_probe --live-udp 0.0.0.0 --lidar generic \
  --point-port 56301 --imu-port 56401 --seconds 30 --high-precision --output ./out_generic
```

### 3. Offline Replay with 18-DoF ES-IEKF
```bash
./build/vgicp_probe \
  --points /path/to/points.bin \
  --imu /path/to/imu.bin \
  --calib config/skylandx_imu_calib.json \
  --output /path/to/output \
  --high-precision --lio-iekf --align-gravity --zupt --threads 8
```

### 4. Targetless Hand-Eye Calibration & WebGL2 Live Viewer
```powershell
# 25 s handheld LiDAR-IMU calibration
.\scripts\k3-calibrate-imu.ps1 -Seconds 25

# Live 30 s mapping streamed to http://127.0.0.1:8088/
.\scripts\k3-digital-twin.ps1 -Mode live -Seconds 30
```

## Repository Structure

| Path | Description |
| --- | --- |
| `include/k3_lio/` | 9 zero-dependency C++17 headers: `lidar_source.hpp`, `deskew_se3.hpp`, `pose_graph_se3.hpp`, `loop_closure.hpp`, `voxel_block_map.hpp`, `rvv_p2p_kernels.hpp`, `zihintpause_pool.hpp`, `es_iekf.hpp`, `math_types.hpp` |
| `ros2/k3_lio_ros2/` | Optional thin ROS 2 (Humble/Jazzy) `ament_cmake` wrapper publishing `/k3_lio/odom`, `/k3_lio/cloud_registered`, and `/tf` (zero Eigen/PCL) |
| `src/` | CLI and live UDP engine (`vgicp_probe.cpp`), deskew, obstacle segmentation |
| `tools/` | RVV kernel & adapter test suite (`rvv_kernel_bench.cpp`), K3 X100 silicon probe (`k3_uarch_probe.cpp`), hand-eye calibrator |
| `demo_web/` | Zero-dependency Python HTTP/SSE server and WebGL2 point-cloud viewer |
| `scripts/` | Build, K3 validation, calibration, live mapping, and SHA256 dataset packaging scripts |
| `docs/` & `reports/` | K3 X100 microarchitecture characterization (`K3_X100_UARCH.md`) and benchmark JSON evidence |
| `PROJECT_LOG.md` | Chronological engineering log of optimizations and hardware measurements |

## Roadmap

- **LiDAR-Vision Fusion on K3 A100**: Attach a USB camera and run detection on the 8 idle A100 cores alongside X100 LIO.
- **Loop Closure & Pose-Graph Optimization**: Add lightweight loop detection and global pose-graph optimization for large-scale maps.
- **Outdoor & Ground-Truth Evaluation**: Benchmark ATE/RPE against external motion-capture / RTK ground truth and evaluate sustained thermal behavior.

## License

Apache-2.0, see [LICENSE](LICENSE).
