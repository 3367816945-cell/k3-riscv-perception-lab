# RISC-V K3 Perception Lab

面向 SpacemiT K3（RISC-V RV64GCV，X100 8 核）、**SkylandX C01 / RoboLidar V65 固态激光雷达**与四足机器人自主感知的开源系统软件与实时 3D 数字孪生工作台。仓库所有性能、精度与标定指标均来自 **K3 真机实测**（绝不伪造），工程迭代流水账见 [PROJECT_LOG.md](PROJECT_LOG.md)。

K3 承担感知、3D 建图、避障规划与高层任务决策；底层 1 kHz 关节力控、步态平衡与硬件急停留在下位机运控侧。

![SkylandX C01 K3 6cm 高精度实时 3D 建图](docs/assets/skylandx-c01-high-precision-map.png)

## 当前实板核心成果（SpacemiT K3 · X100 8 核 · RV64GCV）

- **18× 精度跃升 + 10.9× 地图体素密度 + 比旧粗基线更快**：在 SkylandX C01（21.6 万点/秒 + 200 Hz IMU）上，通过紧凑 16 B/slot `VoxelMap`、扁平 O1 哈希表、无三角快速 Jacobi、跨迭代平面缓存、Rank-1 并行 O6 归约，以及针对 `spacemit-x100` 4 项 LSQ 的去别名优化：
  - **10 Hz · 6 cm 高精度建图（81,240 体素）**：K3 实测 **P50 = `9.75 ms` / P99 = `10.95 ms`**（10 秒数据仅用 `966.5 ms`，**>10× 实时**），末帧位移 `1.004 mm`；
  - **5 Hz · 6 cm 极致精度（18 维紧耦合 IEKF）**：**P50 = `19.37 ms` / P99 = `22.07 ms`**，末帧位移 **`0.515 mm`（18.1× 提升）**、最大位移 **`1.118 mm`（15.1× 提升）**、最大旋转误差 **`0.012°–0.019°`**。
- **零标定板 25 秒自动 LiDAR-IMU 轴向/外参标定 + 18 维紧耦合 LIO IEKF**：
  - 实板 25 秒三轴手持激励标出 `R_imu_to_lidar`（`1.43°` 安装偏航微偏）、`-4.0 ms` 时间偏移与陀螺零偏（激光-IMU 角速度余弦相似度 **`97.0%`**）；
  - 同一份剧烈三轴旋转手持数据上，紧耦合 IEKF 将帧收敛率从 **67.6% → 95.5%**、平均点面残差下降 **32%**、转弯重影体素减少 **21.5%**，单帧耗时仅 **`3.29 ms`**。
- **纯 RISC-V 实时 3D 数字孪生展示层（零依赖 WebGL2）**：
  - 原生 C++ `--live-udp --handheld --stream-json` 直收雷达 UDP（K3 实测 **P50 = `6.58–8.12 ms`**）并推流至零 CDN/零 ROS 的 60 FPS 浏览器 WebGL2 3D 数字孪生前端（`demo_web/`）。
- **历史基线与异构验证**：早期 Livox Mid-360 确定性验证与 K3 A100/X100 HMP 围栏分析（`/proc/set_ai_thread`）均保持兼容并归档可查。

### SkylandX C01 K3 实板前后对比（8 线程 RV64GCV）

| 模式（`live_10s` 10 秒实连数据） | 帧耗时 P50 | 帧耗时 P99 | 10 秒总计算 | 末帧 / 最大位移 | 最大旋转 | 地图体素 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 原 25 cm 粗基线（10 Hz） | 13.56 ms | 21.76 ms | 1,406.7 ms | 9.341 / 16.901 mm | 0.2739° | 7,458 |
| **高精度点面优化版（10 Hz, 6 cm）** | **9.75 ms** | **10.95 ms** | **966.5 ms** | **1.004 / 2.453 mm** | **0.0155°** | **81,240** |
| **18 维紧耦合 IEKF（5 Hz, 6 cm）** | **19.37 ms** | **22.07 ms** | **952 ms** | **0.515 / 1.118 mm** | **0.0191°** | **81,184** |

### 一键上手（K3 + SkylandX C01）

```powershell
# 1. 无需 K3，直接在本机浏览器预览真实 6 cm 高精度 3D 数字孪生（http://127.0.0.1:8088/）
.\scripts\k3-digital-twin.ps1 -Mode preview

# 2. 接上 K3 + 雷达，25 秒无标定板自动标定 IMU 轴向/外参/时间偏移
.\scripts\k3-calibrate-imu.ps1 -Seconds 25

# 3. 一键启动 30 秒手持 K3 实时扫实验室 3D 数字孪生（自动同步编译并转发 8088 端口）
.\scripts\k3-digital-twin.ps1 -Mode live -Seconds 30
```

## 代码架构

```text
               ┌───────────────────────┐
Livox Mid-360 ─┤ livox_record / capture├─> livox-record-v1
IMU ───────────┤ timestamp + framing   │      points.bin + imu.bin
               └───────────┬───────────┘
                           │
                    O0 frame assembly
                    O1 source voxelize
                           │
          VoxelMap + VGICP scan matching
          O2 neighbor query
          O3 candidate aggregation
          O4 covariance / Mahalanobis
          O5 Jacobian
          O6 Hessian reduction (RVV)
          O7 solve, O8 update, O9 map commit
                           │
             pose / map / stage metrics / hashes
                           │
                 ROS 2 adapter and perception outputs
```

代码级分层、数据结构、线程模型和硬件映射见
[docs/CODE_ARCHITECTURE.md](docs/CODE_ARCHITECTURE.md)。
产品边界与输出契约见 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)。

## 性能基线

| 平台/版本 | wall time | 平均帧时 | 帧 P95 | 帧 P99 |
| --- | ---: | ---: | ---: | ---: |
| K3，首版单线程 | 30.806 s | 51.34 ms | 63.71 ms | 74.73 ms |
| K3，O3 并行 | 24.041 s | 40.07 ms | 48.55 ms | — |
| K3，当前 8 线程 | **11.106 s** | **18.51 ms** | **20.41 ms** | **22.98 ms** |

该数据来自静止房间回放，证明确定性、执行时间和瓶颈变化，不证明动态场景轨迹
精度。完整分析见
[docs/K3_HMP_AND_VGICP_OPTIMIZATION.md](docs/K3_HMP_AND_VGICP_OPTIMIZATION.md)。

## 目录

| 路径 | 内容 |
| --- | --- |
| `src/` | Livox 数据链、去畸变、VGICP probe、PCL 与平台基准 |
| `ros2_ws/` | ROS 2 PointCloud2 发布/订阅探针 |
| `tools/` | K3 HMP、RVV、OpenCL、时钟和点云分析工具 |
| `scripts/` | 构建、回放、采集、K1/K3 验证与扩展性实验 |
| `config/` | 感知接口契约、性能预算和传感器配置 |
| `docs/` | 架构、平台准入、算法决策和实测报告 |
| `reports/` | 不含原始数据集的精简实验证据 |
| `tests/` | 记录格式和采集结果校验 |

仓库不包含 WSL 镜像、传感器数据集、PCAP、模型、本机构建产物或第三方 SDK
源码；这些路径已列入 `.gitignore`。

## 构建与运行

基础依赖为 CMake、支持 C++17 的编译器、PCL/FLANN/Eigen。VGICP probe 另需
Livox SDK2 头文件：

```bash
mkdir -p third_party
git clone https://github.com/Livox-SDK/Livox-SDK2.git third_party/Livox-SDK2
./scripts/build-vgicp-probe.sh
```

回放标准数据集：

```bash
./scripts/run-vgicp-probe.sh /path/to/dataset /path/to/output
```

数据集必须包含 `points.bin` 和 `imu.bin`，格式见
[docs/LIVOX_RECORD_FORMAT.md](docs/LIVOX_RECORD_FORMAT.md)。

K3 上默认按当前 CPU 亲和域启用至多 8 个 worker：

```bash
./build/native/vgicp_probe \
  --points /path/to/points.bin \
  --imu /path/to/imu.bin \
  --output /path/to/output \
  --frame-ms 100
```

单线程参考基线使用 `--threads 1`。

K3 实板一键准入：

```powershell
.\scripts\k3-validate.ps1 -Mode quick
```

完整回归使用 `-Mode full`，30 分钟压力测试使用 `-Mode stress`。执行细节和
验收门槛见 [docs/K3_REAL_BOARD_VALIDATION.md](docs/K3_REAL_BOARD_VALIDATION.md)。

## 重要文档

- [工程迭代与实测日志（PROJECT_LOG）](PROJECT_LOG.md)
- [SkylandX C01 高精度建图与标定](docs/SKYLANDX_C01.md)
- [代码架构](docs/CODE_ARCHITECTURE.md)
- [K3 平台准入](docs/K3_BRINGUP_REPORT.md)
- [SkylandX C01 接入与首次建图](docs/SKYLANDX_C01.md)
- [K3 实板验证准备](docs/K3_REAL_BOARD_VALIDATION.md)
- [K3 HMP 与 VGICP 优化](docs/K3_HMP_AND_VGICP_OPTIMIZATION.md)
- [K3 PTP、PPS 与 OpenCL](docs/K3_PTP_PPS_OPENCL.md)
- [VGICP 算子预算](docs/VGICP_OPERATOR_BUDGET.md)
- [Mid-360 接入边界](docs/K3_LIVOX.md)
- [GLIM 校准与替代方案](docs/GLIM_CALIBRATION_AND_ALTERNATIVES.md)
- [限制与未证明项](docs/LIMITATIONS.md)

## 状态

这是研究/竞赛平台工程，不是可直接上机器狗的生产 SLAM 栈。当前仍缺少运动场景
精度验证、平移去畸变、IMU 零偏/外参估计、长时间温升与降频验证，以及经过
真实模型证明的 NPU execution provider。

## License

Apache-2.0，见 [LICENSE](LICENSE)。
