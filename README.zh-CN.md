# RISC-V K3 激光雷达实时 3D 建图与里程计

[English](README.md) | **简体中文**

一套面向 **SpacemiT K3**（8 核 RISC-V `RV64GCV` + `RVA23` X100）的纯 C++17 **激光雷达与 IMU 融合实时 3D 定位建图引擎**，从零编写，不依赖 ROS、Eigen 和 PCL。

核心 SLAM 算法与 K3 底层优化**完全不绑定特定雷达型号**，通过可插拔的传感器接入接口 `include/k3_lio/lidar_source.hpp`，原生支持 **Livox Mid-360**（`--lidar mid360`）、**SkylandX C01 / RoboLidar V65**（`--lidar skylandx_c01`），以及通过通用二进制 UDP 协议接入任意 3D 激光雷达（`--lidar generic`）。

整套定位与建图流程仅使用 K3 的 8 颗 X100 核心，峰值内存仅 33.2 MB，**8 颗 A100 AI 核心全程空闲**，可直接留给视觉与目标检测模型。

![SpacemiT K3 实时 3D 体素建图](docs/assets/skylandx-c01-high-precision-map.png)

## K3 真机实测性能

以下全部数据均在 **SpacemiT K3**（8 核 X100，Bianbu 4.0.8 Linux，`g++ 15.2.0`）上对接 **SkylandX C01 / RoboLidar V65**（216k 点/秒 + 200 Hz IMU）实测得到：

| 测试场景 | 运行模式 | 体素边长 | 单帧耗时 中位数 / P99 | 精度与运行速率 |
| --- | --- | ---: | ---: | --- |
| 室内静止 10 秒，81,211 个体素 | 10 Hz 点到平面 ICP | 6 cm | **4.25 / 6.97 ms** | 10 秒位置漂移 **1.30 mm**，**23.3 倍实时** |
| 室内静止 10 秒，80,967 个体素 | 10 Hz 18 维 ES-IEKF + SE(3) 去畸变 | 6 cm | **4.63 / 9.33 ms** | 10 秒位置漂移 **0.86 mm**，**21.6 倍实时** |
| 手持三轴快速旋转 25 秒，5,929 个体素 | 10 Hz ES-IEKF + SE(3) 去畸变 + ZUPT | 8 cm | **1.53 / 4.16 ms** | 帧收敛率 **98.8%**（247/250），**65.4 倍实时** |
| 真实雷达 UDP 实时数据流 10 秒 | 10 Hz 点到平面 ICP | 6 cm | **5.52 ms**，纯计算 **1.59 ms** | 位置漂移 **2.08 mm**，收敛率 97.9% |
| 单核 RVV 1.0 算子测试，4,096 对点 | `accumulate_p2p_chunk` FP64 | — | **147.4 µs**，标量版 702.7 µs | 单核提速 **4.77 倍**，相对误差 `1.41e-15` |
| 单核 SE(3) 位姿图优化，60 m 3D 闭环 | 60 关键帧，7 次 LM 迭代 | — | **142.2 ms**（后台线程） | 闭环误差 **822.8 mm → 0.000 mm**（雅可比误差 `3.19e-10`） |
| **ROS 2 Jazzy 节点**（`live_10s`，62k 体素） | 10 Hz ES-IEKF + RVV 1.0，FastRTPS DDS | 6 cm | **8.79 ms**（计算 5.44 ms + ROS 3.35 ms） | 4 秒漂移 **0.74 mm**，内存 **67.0 MB**（**11.4 倍实时**） |

- **内存占用**：6 cm 分辨率、8.1 万个体素下，ES-IEKF 全流程峰值物理内存为 **33.2 MB**，仅占 K3 16 GB 总内存的 **0.21%**。
- **K3 X100 硬件实测探针**：`tools/k3_uarch_probe.cpp` 可实测各级缓存延迟与带宽、跨核通信延迟、`futex` 与 `Zihintpause` 同步开销以及 RVV 1.0 浮点吞吐，完整报告见 [docs/K3_X100_UARCH.md](docs/K3_X100_UARCH.md)。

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
