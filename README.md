# RISC-V K3 LiDAR-Inertial Odometry

A lightweight, C++17 **LiDAR-Inertial Odometry (LIO)** and 3D mapping stack targeting **SpacemiT K3** (8-core RISC-V `RV64GCV` X100) and the **SkylandX C01 / RoboLidar V65** solid-state LiDAR (216k pts/s + 200 Hz IMU), built for quadruped robot perception.

K3 handles localization, 3D mapping, obstacle perception, and high-level planning; real-time joint control, gait balance, and safety e-stop remain on the lower-level motion controller.

![SkylandX C01 3D Voxel Map on SpacemiT K3](docs/assets/skylandx-c01-high-precision-map.png)

## System Overview

```text
SkylandX C01 (UDP: 216k pts/s + 200 Hz IMU)
  ├── Point Cloud & IMU Ingestion / Range Filtering / Motion Deskew
  ├── Voxel-Grid Downsampling (Flat Open-Addressing Hash Table)
  ├── Local Plane Estimation (3x3 Symmetric Eigendecomposition)
  ├── Point-to-Plane Registration + 18-DoF Error-State IEKF
  │     • Geman-McClure M-estimator for outlier rejection
  │     • Deterministic multithreaded Gauss-Newton / Hessian reduction
  │     • Online estimation of pose, velocity, IMU biases, and gravity
  └── Incremental Voxel Hash Map (PCD) + WebGL2 Live Viewer (HTTP/SSE)
```

### Key Technical Components
- **State Estimation**: Point-to-Plane scan-to-map registration tightly coupled with an 18-DoF Error-State Iterated Extended Kalman Filter (ES-IEKF) over `[R, p, v, b_g, b_a, g]`.
- **Spatial Indexing**: `4×4×4` dense voxel block hash map (`VoxelBlockMap`, 64-bit occupancy bitmask + 44-byte symmetric `float32` voxel storage promoted to `float64` during math), reducing 27-neighbor hash probes from 27 down to 1–8 (avg 2.4) and cutting L1 cache misses by 33% and branch misses by 41% with zero drift regression.
- **Systems Optimization**: Lock-free 8-thread spatial-slab parallel voxelization (preserving 3D cache locality), Structure-of-Arrays (SoA) `RVV 1.0` kernels (zero vector register spills), hybrid `Zihintpause` spin-then-park thread barrier (0.83 µs vs 33.2 µs `futex`), full K3 RVA23 ISA targeting (`zba/zbb/zbc/zbs/zfa/zicond`), single-pass origin-shifted covariance aggregation, and pointer-aliasing elimination. See [docs/K3_X100_UARCH.md](docs/K3_X100_UARCH.md) for full silicon micro-characterization.
- **Targetless Calibration**: Motion-based hand-eye calibration (`tools/calibrate_lidar_imu.py`) using Wahba/SVD alignment and cross-correlation to estimate LiDAR-IMU extrinsic rotation, time offset, gyro bias, and accelerometer scale without a turntable or calibration target.
- **Live Visualization**: Zero-dependency browser WebGL2 point-cloud and trajectory viewer (`demo_web/`) streamed over HTTP Server-Sent Events (SSE).

## Measured Benchmarks (SpacemiT K3 · 8-Core X100 · RV64GCV + RVA23)

All numbers below are measured on real K3 hardware using live SkylandX C01 captures (`docs/K3_X100_UARCH.md`, `reports/skylandx-c01-k3-high-precision-20261225.json`, and `PROJECT_LOG.md`).

| Workload | Mode | Voxel Size | Latency P50 / P99 | Static Drift (10 s) / Convergence | Map Voxels |
| --- | --- | ---: | ---: | --- | ---: |
| Indoor static (10 s) | 10 Hz Point-to-Plane | 6 cm | 4.25 / 6.97 ms | 1.30 mm final (23.3× real-time) | 81,211 |
| Indoor static (10 s) | 10 Hz 18-DoF ES-IEKF | 6 cm | 4.39 / 7.94 ms | 1.34 mm final (22.1× real-time) | 81,215 |
| Indoor static (10 s) | 5 Hz 18-DoF ES-IEKF | 6 cm | 7.94 / 12.33 ms | 0.57 mm final (24.7× real-time) | 81,156 |
| Handheld 3-axis motion (25 s) | 10 Hz 18-DoF ES-IEKF (`--align-gravity --zupt`) | 8 cm | 1.50 / 4.22 ms | 98.4% frame convergence (243/247) | 5,990 |
| Live UDP stream (10 s, real radar) | 10 Hz Point-to-Plane | 6 cm | 5.52 / 10.19 ms (1.59 ms compute) | 2.08 mm final / 97.9% convergence | 7,426 |

- **Standalone RVV 1.0 Kernel Benchmark** (`tools/rvv_kernel_bench.cpp` on single K3 X100 core, 4,096 matched pairs): `accumulate_p2p_chunk` achieves **`4.85×`** speedup over scalar (`706.30 µs → 145.57 µs`, max relative error `1.41e-15`), with all 5 unit tests (RVV kernels, `VoxelBlockMap`, 25° gravity alignment, and ZUPT gate) passing on K3.
- **Calibration result** (`config/skylandx_imu_calib.json`): 25 s handheld 3-axis excitation yielded `0.970` angular-velocity cosine similarity, `1.43°` extrinsic yaw offset, and `-4.0 ms` LiDAR-IMU time offset.

## Quick Start

### 1. Build (CMake or Direct g++ on Linux / K3 Native)
Requires a C++17 compiler (`g++` or `clang++`) and Livox SDK2 headers (`third_party/Livox-SDK2/include`):

```bash
# Recommended: CMake (auto-enables RV64GCV + RVA23 on riscv64, builds engine + kernel tests + uarch probe)
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure

# Or direct single-command compile:
g++ -O3 -std=c++17 -march=rv64gcv_zba_zbb_zbc_zbs_zfa_zicond -pthread \
  -Iinclude -Ithird_party/Livox-SDK2/include -Isrc \
  src/vgicp_probe.cpp -o build/vgicp_probe
```

### 2. LiDAR-IMU Hand-Eye Calibration (25 s, Targetless)
```powershell
.\scripts\k3-calibrate-imu.ps1 -Seconds 25
```
Hold the sensor stationary for 3 s, then smoothly rotate across all three axes (yaw, pitch, roll, figure-8). The script computes and syncs `config/skylandx_imu_calib.json` to K3.

### 3. Live 3D Mapping & WebGL2 Viewer
```powershell
# Live 30 s handheld mapping on K3 (opens at http://127.0.0.1:8088/)
.\scripts\k3-digital-twin.ps1 -Mode live -Seconds 30

# Offline local preview from saved PCD map (no K3 required)
.\scripts\k3-digital-twin.ps1 -Mode preview
```

### 4. Offline Replay with ES-IEKF (Gravity Alignment & ZUPT)
```bash
./build/vgicp_probe \
  --points /path/to/points.bin \
  --imu /path/to/imu.bin \
  --calib config/skylandx_imu_calib.json \
  --output /path/to/output \
  --high-precision --lio-iekf --align-gravity --zupt --threads 8
```
- `--align-gravity`: aligns startup roll/pitch to world `+Z` from static IMU specific force (yaw remains `0`), keeping maps vertical even when starting on a slope.
- `--zupt`: applies Zero-Velocity Updates when IMU standstill is detected, suppressing standstill drift without triggering under dynamic motion.

### 5. Reproducible Dataset Packaging & Checksum Verification
```powershell
# Pack K3 datasets into release zips + SHA256SUMS.txt
.\scripts\k3-repro-bundle.ps1 -Action pack

# Verify downloaded release zips against SHA256SUMS.txt
.\scripts\k3-repro-bundle.ps1 -Action verify -BundleDir artifacts\repro_bundle
```

## Repository Layout

| Path | Description |
| --- | --- |
| `include/k3_lio/` | Reusable zero-dependency C++17 header-only modules (`voxel_block_map.hpp`, `rvv_p2p_kernels.hpp`, `zihintpause_pool.hpp`, `es_iekf.hpp`, `math_types.hpp`) |
| `src/` | Core LIO / ES-IEKF CLI & live UDP engine (`vgicp_probe.cpp`), deskew, obstacle segmentation |
| `tools/` | RVV kernel equivalence benchmark (`rvv_kernel_bench.cpp`), K3 X100 silicon probe (`k3_uarch_probe.cpp`), SkylandX C01 recorder, hand-eye calibrator |
| `CMakeLists.txt` | Cross-platform CMake build & CTest configuration with automatic K3 RVA23 ISA flags |
| `demo_web/` | Zero-dependency HTTP/SSE streaming server and WebGL2 3D point-cloud viewer |
| `scripts/` | Build, K3 real-board validation, calibration, and live mapping scripts |
| `config/` | Sensor calibration (`skylandx_imu_calib.json`), perception contracts, and operator budgets |
| `docs/` & `reports/` | Architecture notes, hardware bring-up reports, and benchmark JSON evidence |
| `PROJECT_LOG.md` | Chronological engineering log of bottlenecks, changes, and real-board measurements |

## Known Limitations

- **No external ground-truth ATE/RPE**: Current dynamic validation measures registration convergence and residual cost; motion-capture or RTK ground-truth trajectory evaluation is pending.
- **No loop closure**: The current pipeline is a local odometry and mapping front-end without pose-graph optimization.
- **Indoor-only validation**: Outdoor sunlight noise, feature-sparse terrain (open grass/fields), and long-duration thermal throttling on K3 have not yet been evaluated.
- **Extrinsic translation**: `t_imu_in_lidar_m` is currently set to `[0, 0, 0]` (collocated enclosure assumption); lever-arm calibration is not yet estimated.

## License

Apache-2.0, see [LICENSE](LICENSE).
