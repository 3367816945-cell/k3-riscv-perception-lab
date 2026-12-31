# RISC-V K3 激光雷达实时 3D 建图与里程计

[English](README.md) | **简体中文**

一套面向 **SpacemiT K3**（8 核 X100 `RV64GCV + RVA23`）与 **SpacemiT K1**（8 核 X60 `RV64GCV + Zba/b/c/s + Zicond`）的纯 C++17 **激光雷达与 IMU 融合实时 3D 定位建图引擎**，从零编写，不依赖 Eigen 和 PCL，同时支持**裸机纯 C++ 运行**与**原生 ROS 2 节点运行**。

核心 SLAM 算法与 RISC-V 底层优化**完全不绑定特定雷达型号**，通过可插拔传感器接入接口 `include/k3_lio/lidar_source.hpp`，原生支持 **Livox Mid-360**（`--lidar mid360`）、**SkylandX C01 / RoboLidar V65**（`--lidar skylandx_c01`）以及任意 3D 激光雷达通用二进制 UDP 协议（`--lidar generic`）。

在 K3 上仅占用 8 颗 X100 核心与 33.2 MB 内存，**8 颗 A100 核心全程空闲**；同一套引擎在 **SpacemiT K1（MUSE Pi Pro）** 上同样达到 **11.8 倍实时**（单帧中位数 `8.48 ms`，10 秒漂移 `0.87 mm`，峰值内存 `33.0 MB`）。

![SpacemiT K3 实时 3D 体素建图](docs/assets/skylandx-c01-high-precision-map.png)

## K3 与 K1 真机实测性能对比

以下全部数据均在 **SpacemiT K3**（8 核 X100 @ 2.0 GHz，Bianbu 4.0.8，`g++ 15.2.0`）和 **SpacemiT K1**（MUSE Pi Pro，8 核 X60 @ 1.6 GHz，每 4 核 512 KB L2，Bianbu 2.3.5，`g++ 13.2.0`）上对接 **SkylandX C01 / RoboLidar V65**（216k 点/秒 + 200 Hz IMU）实测得到：

| 平台 | 测试场景与模式 | 体素边长 | 单帧耗时 中位数 / P95 | 精度、内存与实时倍率 |
| --- | --- | ---: | ---: | --- |
| **K3 (X100)** | 室内静止 10 秒，10 Hz 点到平面 ICP，8.1 万体素 | 6 cm | **4.25 / 6.97 ms** (P99) | 漂移 `1.30 mm`，内存 `33.2 MB`，**23.3 倍实时** |
| **K3 (X100)** | 室内静止 10 秒，10 Hz ES-IEKF + SE(3) 去畸变 | 6 cm | **4.63 / 9.33 ms** (P99) | 漂移 **`0.86 mm`**，内存 `33.2 MB`，**21.6 倍实时** |
| **K3 (X100)** | 手持三轴旋转 25 秒，10 Hz ES-IEKF + ZUPT | 8 cm | **1.53 / 4.16 ms** (P99) | 收敛率 **`98.8%`**，**65.4 倍实时** |
| **K3 (X100)** | **原生 ROS 2 Jazzy 节点**，6.2 万体素 | 6 cm | **6.00 ms**（计算 5.77 + ROS 0.23） | 4 秒漂移 **`0.74 mm`**，内存 `57.2 MB`，**16.7 倍实时** |
| **K1 (X60)** | 室内静止 10 秒，10 Hz ES-IEKF + SE(3) 去畸变 | 6 cm | **8.48 / 9.39 ms** | 漂移 **`0.87 mm`**，内存 `33.0 MB`，**11.8 倍实时** |
| **K1 (X60)** | 室内静止 10 秒，5 Hz ES-IEKF，8.1 万体素 | 6 cm | **14.66 / 20.18 ms** | 漂移 **`0.62 mm`**，内存 `38.6 MB`，**13.6 倍实时** |
| **K1 (X60)** | 手持三轴旋转 25 秒，10 Hz ES-IEKF + ZUPT | 8 cm | **2.43 / 3.43 ms** | 内存 `10.3 MB`，**41.2 倍实时** |
| **K1 (X60)** | **真实雷达 UDP 实时直播 10 秒**，10 Hz ES-IEKF | 6 cm | **4.47 / 5.06 ms**（纯计算） | 漂移 `3.63 mm`，内存 **`9.7 MB`**，**22.4 倍实时** |
| **K3 / K1** | 单核 RVV 1.0 `accumulate_p2p_chunk`，4,096 对点 | — | **147.4 µs** (K3) / **413.1 µs** (K1) | 单核提速 **4.77×** / **2.28×**，相对误差 `1.41e-15` |
| **K3 / K1** | 单核 SE(3) 位姿图优化，60 m 3D 闭环 | — | **142.2 ms** (K3) / **387.8 ms** (K1) | 闭环误差 **`822.8 mm → 0.000 mm`** |

- **K1 与 K3 硬件微架构对比探针**：`tools/k3_uarch_probe.cpp` 自动读取平台主频并实测各级缓存延迟、内存带宽、跨簇通信与 RVV 1.0 吞吐，完整数据见 [docs/K3_X100_UARCH.md](docs/K3_X100_UARCH.md) 与 [docs/K1_VS_K3_UARCH.md](docs/K1_VS_K3_UARCH.md)。

## 系统架构与核心优化

```text
3D 激光雷达 + IMU（Livox Mid-360 / SkylandX C01 / 通用 K3LI UDP / 离线二进制回放）
  ├── 通用传感器接入层（include/k3_lio/lidar_source.hpp）
  ├── 距离滤波与 IMU 运动去畸变
  ├── 保持空间局部性的 8 核无锁并行体素下采样
  ├── 4×4×4 体素块哈希表（64 位占用位图 + RVA23 ctz 指令 + 44 字节混合精度存储）
  ├── 点到平面 ICP + RVV 1.0 SoA 海森矩阵累加（无向量寄存器溢出）
  ├── 18 维误差状态迭代扩展卡尔曼滤波 ES-IEKF（开机重力对齐 + 静止零速更新 ZUPT）
  └── 增量 PCD 地图导出 + 零依赖 WebGL2 实时可视化（HTTP/SSE）
```

- **与雷达解耦的模块化内核**：`include/k3_lio/` 下的 6 个头文件均为纯 C++17 实现，不依赖 ROS、Eigen、PCL 或厂商 SDK。`LivoxCompatibleUdpDecoder` 同时兼容 Livox Mid-360（64 位时间戳）与 SkylandX C01/V65（32 位时间戳解绕）；`GenericBinaryUdpDecoder` 提供极简 `K3LI` 二进制协议，方便接入速腾、禾赛、Ouster 等任意 3D 激光雷达。
- **4×4×4 体素块哈希表与混合精度存储**：每 4×4×4 共 64 个体素打包为一个哈希块，配合 64 位占用位图与 RVA23 `Zbb ctz` 指令，将 27 邻域平均哈希查询次数从 27 次降至 **2.4 次**，L1 缓存未命中下降 **33.1%**，分支预测失败下降 **40.8%**；地图存储压缩为 44 字节对称 `float32`，计算时提升至 `float64`，节省 **61% 内存**且无精度损失。
- **RVV 1.0 与 RVA23 指令优化**：点到平面海森矩阵累加采用结构体数组 SoA 布局与两阶段双精度向量归约，汇编审计确认 `vfmacc.vv=35`、`vfredusum=28` 且无向量寄存器溢出，单核提速 **4.85 倍**；开启 `-march=rv64gcv_zba_zbb_zbc_zbs_zfa_zicond` 后消除数学库 `floor` 调用。
- **缓存友好的多线程并发**：8 核并行下采样按 32 cm 空间切片分桶，避免随机哈希破坏 3D 空间局部性；`Zihintpause` 自旋-休眠混合屏障将 8 线程同步延迟从 `futex` 的 **33.2 µs** 降至 **0.83 µs**，帧间自动休眠保持空闲 CPU 占用为 0%。
- **无标定板外参标定**：`tools/calibrate_lidar_imu.py` 只需手持雷达做 25 秒三轴旋转，通过 SVD 与角速度互相关自动求取雷达-IMU 旋转外参、时间偏移与零偏（实测角速度余弦相似度 `0.970`，时间偏移 `-4.0 ms`）。

## 快速开始

### 1. 编译与单元测试（K3 / Linux）
```bash
git clone https://github.com/3367816945-cell/k3-riscv-perception-lab.git
cd k3-riscv-perception-lab

# riscv64 平台自动开启 RV64GCV 与 RVA23 编译选项
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j

# 运行全部 6 项单元测试：RVV 数值等价性、体素块哈希表、重力对齐、ZUPT、通用雷达适配器
ctest --test-dir build --output-on-failure

# 运行单核 RVV 算子测试与 K3 X100 缓存/指令基准测试
./build/rvv_kernel_bench
./build/k3_uarch_probe
```

### 2. 实时 UDP 建图（支持 Mid-360 / SkylandX C01 / 通用雷达）
```bash
# Livox Mid-360（64 位时间戳，默认端口 56301 / 56401）
./build/vgicp_probe --live-udp 192.168.1.50 --lidar mid360 \
  --seconds 30 --high-precision --threads 8 --output ./out_mid360

# SkylandX C01 / RoboLidar V65
./build/vgicp_probe --live-udp 192.168.100.150 --lidar skylandx_c01 \
  --seconds 30 --high-precision --threads 8 --output ./out_c01

# 其他任意 3D 激光雷达（通用 K3LI UDP 格式，支持自定义端口）
./build/vgicp_probe --live-udp 0.0.0.0 --lidar generic \
  --point-port 56301 --imu-port 56401 --seconds 30 --high-precision --output ./out_generic
```

### 3. 离线回放（18 维 ES-IEKF + 重力对齐 + ZUPT）
```bash
./build/vgicp_probe \
  --points /path/to/points.bin \
  --imu /path/to/imu.bin \
  --calib config/skylandx_imu_calib.json \
  --output /path/to/output \
  --high-precision --lio-iekf --align-gravity --zupt --threads 8
```

### 4. 外参标定与 WebGL2 实时可视化
```powershell
# 25 秒手持无标定板外参标定
.\scripts\k3-calibrate-imu.ps1 -Seconds 25

# 30 秒实时建图并推流至浏览器 http://127.0.0.1:8088/
.\scripts\k3-digital-twin.ps1 -Mode live -Seconds 30
```

## 仓库目录结构

| 路径 | 说明 |
| --- | --- |
| `include/k3_lio/` | 9 个零依赖 C++17 头文件模块：`lidar_source.hpp`、`deskew_se3.hpp`、`pose_graph_se3.hpp`、`loop_closure.hpp`、`voxel_block_map.hpp`、`rvv_p2p_kernels.hpp`、`zihintpause_pool.hpp`、`es_iekf.hpp`、`math_types.hpp` |
| `ros2/k3_lio_ros2/` | 可选 ROS 2（Humble/Jazzy）薄壳包装节点，发布 `/k3_lio/odom`、`/k3_lio/cloud_registered` 与 `/tf`（零 Eigen/PCL） |
| `src/` | 主程序与实时 UDP 引擎 `vgicp_probe.cpp`、运动去畸变、障碍物分割 |
| `tools/` | RVV 算子与雷达适配器测试套件 `rvv_kernel_bench.cpp`、K3 X100 探针 `k3_uarch_probe.cpp`、外参标定脚本 |
| `demo_web/` | 零依赖 Python HTTP/SSE 推流服务与 WebGL2 点云可视化界面 |
| `scripts/` | 编译、K3 真机验证、外参标定、实时建图与 SHA256 数据集打包脚本 |
| `docs/` 与 `reports/` | K3 X100 硬件参数实测报告 `K3_X100_UARCH.md` 与基准测试 JSON 数据 |
| `PROJECT_LOG.md` | 按阶段记录的工程优化日志与真机对比数据 |

## 后续计划

- **激光雷达与视觉融合**：利用空闲的 8 颗 A100 核心与 15 GB 可用内存，接入 USB 相机做四足机器人多传感器融合感知。
- **回环检测与位姿图优化**：在现有前端里程计与局部增量建图基础上补齐回环检测与后端优化。
- **室外与外部真值评测**：补充室外强光、空旷场景与长时热稳态测试，并接入动捕/RTK 评测绝对轨迹误差 ATE/RPE。

## 开源协议

Apache-2.0，详见 [LICENSE](LICENSE)。
