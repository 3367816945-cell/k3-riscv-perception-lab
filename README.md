# RISC-V K3 Perception Lab

面向 SpacemiT K1/K3、Livox Mid-360 与四足机器人感知的 RISC-V
系统软件与算法验证工作台。仓库重点不是“在板子上跑通一个 demo”，而是把
传感器时序、RISC-V 软件移植、性能预算、异构调度、确定性和回归证据连成一条
可重复验证的工程链。

K3 只承担感知；步态、关节控制、急停和控制器级失效保护留在 Unitree 运动控制侧。

## 当前结果

- Livox Mid-360 原始包、200 Hz IMU 和逐点时间戳可在 RV64 Linux 上采集与回放。
- VGICP probe 在 x86、K1、K3 上产生逐字节一致的轨迹、迭代数值和最终地图。
- K3 上完成 X100 多线程、分块调度、开放寻址 active map 和 RVV O6 优化。
- 同一 600 帧、8 线程 K3 回路达到 wall time **11.106 s**、帧 P95
  **20.41 ms**、P99 **22.98 ms**。
- SkylandX C01 / RoboLidar V65 已在 K3 上完成 UDP 解码、21.6 万槽位/秒
  原始接入和 10 秒静态 VGICP 回放，地图 7,403 个体素，帧阶段 P99 约
  20 ms；这是新传感器的静态基线，不是动态定位精度结论。
- 已确认 K3 的 CPU8–15 是受 HMP 围栏保护的 A100 执行域，必须通过
  `/proc/set_ai_thread` 注册；普通 `taskset` 不能跨域调度。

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
