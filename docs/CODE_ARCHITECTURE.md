# 代码架构

本文描述仓库中**已经实现**的代码结构。产品边界和未来感知接口见
[ARCHITECTURE.md](ARCHITECTURE.md)，算法预算见
[VGICP_OPERATOR_BUDGET.md](VGICP_OPERATOR_BUDGET.md)。

## 1. 总览

```text
┌──────────────────────────────────────────────────────────────┐
│ 数据源                                                       │
│ Mid-360 UDP / IMU / livox-record-v1 / 合成数据               │
└───────────────────────┬──────────────────────────────────────┘
                        │
┌───────────────────────▼──────────────────────────────────────┐
│ 传感器与记录层                                               │
│ mid360_capture  livox_record  livox_inspect                  │
│ livox_offline_deskew  analyze_livox_record                   │
└───────────────────────┬──────────────────────────────────────┘
                        │ Frame { XYZI, per-point time }
┌───────────────────────▼──────────────────────────────────────┐
│ 感知核心                                                     │
│ vgicp_probe: O0–O9                                           │
│ VoxelMap + WorkerPool + RVV Hessian reduction                │
└───────────────┬────────────────────────────┬─────────────────┘
                │                            │
┌───────────────▼──────────────┐  ┌──────────▼─────────────────┐
│ 可移植点云原型               │  │ ROS 2 适配层                │
│ pointcloud_core              │  │ PointCloud2 publisher /     │
│ pointcloud_pipeline          │  │ subscriber latency probe    │
│ obstacle_segmenter           │  │ k3_sensor_probe             │
└───────────────┬──────────────┘  └──────────┬─────────────────┘
                │                            │
┌───────────────▼────────────────────────────▼─────────────────┐
│ 平台与证据层                                                 │
│ platform_probe  k3_hmp_probe  rvv probes  OpenCL probe       │
│ scripts  config  reports  docs                               │
└──────────────────────────────────────────────────────────────┘
```

## 2. 分层职责

### 2.1 传感器与记录层

| 模块 | 职责 |
| --- | --- |
| `src/mid360_probe.cpp` | Livox SDK2 最小数据通路和断流探针 |
| `src/mid360_capture.cpp` | 真实雷达点云/IMU 采集 |
| `src/livox_record.cpp` | 原始记录器；时间戳、有界队列和异步写盘 |
| `src/livox_inspect.cpp` | 记录完整性、频率、间隔和丢包分析 |
| `src/livox_offline_deskew.cpp` | 10 Hz 帧组装和陀螺旋转去畸变 |
| `src/livox_record_format.h` | `livox-record-v1` 二进制契约 |
| `tools/analyze_livox_record.py` | 记录统计与报告生成 |

该层只负责把真实世界数据变成可重复回放的时间序列，不把雷达、ROS 2 和匹配
算法耦成不可拆的黑盒。

### 2.2 VGICP 感知核心

主实现为单文件、无 ROS 依赖的 `src/vgicp_probe.cpp`：

```text
O0  读取记录、10 Hz 帧组装、陀螺旋转去畸变
O1  源点体素化、均值/协方差
O2  位姿变换、3×3×3 active-map 邻域查询
O3  最近邻选择、高斯混合聚合
O4  协方差组合、3×3 逆、Mahalanobis 鲁棒权重
O5  残差与 6 维雅可比
O6  Hessian / gradient 累加，可选 RVV
O7  6×6 归一化高斯牛顿求解
O8  位姿更新和收敛判断
O9  体素地图提交
```

核心数据结构：

| 类型 | 作用 |
| --- | --- |
| `Frame` | 一帧 XYZI 点及逐点时间 |
| `SourceVoxel` | 源体素均值、协方差、强度和权重 |
| `MapVoxel` | 目标地图体素均值、协方差、强度和权重 |
| `VoxelMap` | 2 的幂容量、最大 50% 负载率的开放寻址哈希表 |
| `CandidateSet` | 最多 27 个邻域候选 |
| `Correspondence` | 源/目标、残差、信息矩阵和鲁棒权重 |

`VoxelMap` 和 `WorkerPool` 是性能关键基础设施；算法层通过原始索引访问它们，
因此并行阶段可以保持确定性，而不依赖无序归约。

### 2.3 线程与硬件映射

`WorkerPool` 是常驻线程池，支持按任务形态指定分块大小：

| 阶段 | 调度 |
| --- | --- |
| O2 | 分块并行邻域查询 |
| O3 | 分块并行候选聚合 |
| O4 | 分块并行协方差/马氏距离 |
| O5 | 大块并行短任务 |
| O6 | 单归约线程，可选 RVV |
| O7/O8 | 串行控制 |
| O9 | 串行地图提交 |

当前 VGICP 生产路径运行在 X100 CPU0–7。A100 CPU8–15 不是普通可调度核：

- 普通线程默认只能使用 CPU0–7；
- `/proc/set_ai_thread` 将线程注册到 CPU8–15；
- 注册不可逆；
- X100 与 A100 的 `vlenb` 分别为 32 和 128。

`tools/k3_hmp_probe.cpp` 验证了两种可行拓扑：

```text
主线程 X100 + AI workers 各自注册到 cpu8–15
主线程注册 A100 + 后续 pthread 继承 A100 类型
```

现有 VGICP 仍以 X100 为主。整链 A/B 表明当前 double/哈希链路在 A100 上更慢；
A100 的扩展点应放在规则 FP32/BF16/INT8 相机推理，而不是直接搬 VGICP。

### 2.4 可移植点云层

| 模块 | 职责 |
| --- | --- |
| `src/pointcloud_core.cpp` | 无 PCL 依赖的可移植体素化和 kNN |
| `src/pointcloud_pipeline.cpp` | PCL 滤波、邻域、法向等基线 |
| `src/obstacle_segmenter.cpp` | 点云障碍物分割原型 |

这一层用于 x86/K1/K3 算法对照和 RISC-V 可移植性验证，不直接决定最终
VGICP 实现。

### 2.5 ROS 2 适配层

`ros2_ws/src/k3_sensor_probe/` 只包含：

- `cloud_publisher.cpp`；
- `cloud_subscriber.cpp`；
- PointCloud2/DDS 吞吐与延迟测试。

设计原则是算法核心不依赖 ROS 2。ROS 2 负责消息、参数、时间戳和健康状态，
离线回放和单元基准可以直接运行核心可执行文件。

### 2.6 平台与验证工具

| 工具 | 用途 |
| --- | --- |
| `src/platform_probe.cpp` | CPU/内存/点云代理微基准 |
| `tools/k3_hmp_probe.cpp` | X100/A100 注册、继承和亲和性 |
| `tools/k3_vector_throughput.cpp` | X100/A100 FP32、FP64、memcpy |
| `tools/rvv_intrinsic_probe.cpp` | RVV 指令冒烟测试 |
| `tools/opencl_probe.cpp` | PowerVR OpenCL 计算验证 |
| `tools/clock_probe.cpp` | 时钟源与时间戳检查 |

脚本和研究报告共同构成证据层。性能结论至少需要：

- 固定输入；
- 明确线程/CPU class；
- P50/P95/P99；
- 结果哈希；
- 硬件和编译参数；
- 可回退的参考实现。

## 3. 数据流与契约

### 离线回放

```text
points.bin + imu.bin
  -> vgicp_probe
  -> trajectory.csv
  -> iterations.csv
  -> per-frame metrics
  -> map.pcd
  -> summary.json
```

同一输入在不同平台和线程数下必须保持三个数值文件逐字节一致。线程池只改变
工作分配，不改变对应关系的源索引顺序和浮点归约顺序。

### 实时采集

```text
Mid-360 UDP -> parser -> bounded queue -> record writer
IMU packets -> timestamp normalization ----^
```

记录器必须同时保留原始载荷、逐包时间、接收时间和元数据；只保存聚合 PCD
会丢失运动补偿所需信息。

### 未来机器人输出

目标接口是带时间戳、置信度和 `valid_until` 的低频感知结果。K3 不直接发布
关节命令，也不替代运动控制器的安全回路。

## 4. 构建边界

- `src/CMakeLists.txt` 构建依赖 PCL/FLANN 的点云原型；
- `scripts/build-vgicp-probe.sh` 构建无 ROS 依赖的 VGICP probe；
- `ros2_ws/` 独立使用 `colcon` 构建；
- `third_party/`、数据集和构建产物不进入仓库；
- RVV 编译参数只在实际 RISC-V 主机启用。

## 5. 扩展点

新增传感器或加速器时应遵守以下顺序：

1. 定义时间戳、数据布局和失效语义；
2. 保留 CPU 标量参考；
3. 加运行时 capability detection；
4. 记录端到端时延、P99、内存搬运和结果差异；
5. 达标后替换生产路径，原实现继续作为可回退基线。

相机链路的推荐方向是 X100/VPU 负责控制与时序，GPU 做规则预处理，A100 worker
在独立线程中注册后执行 FP16/INT8 推理。NPU/IME provider 必须用真实模型和
逐层输出证明，不能以设备节点存在代替可用性。

## 6. 当前限制

- 静态房间数据只能证明稳定性和确定性，不能证明动态建图精度；
- 平移去畸变、IMU 零偏、LiDAR-IMU 外参和回环尚未完成；
- 当前 VGICP 仍是研究 probe，不是完整生产 SLAM；
- A100/GPU/NPU 尚未进入 VGICP 生产链路；
- 尚未完成长时间温升、降频、功耗和大场景内存测试。

