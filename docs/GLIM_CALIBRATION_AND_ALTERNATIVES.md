# GLIM 高精度来源、Kalibr 审计与替代方案

调查日期：2026-12-02

## 结论先行

“Kalibr”不是某种神秘的板级硬件修正器，而是 ETH ASL 的离线时空标定工具。
它主要解决相机-IMU 的空间、时间和 IMU 内参问题，不直接标定 Mid-360 与 IMU。

GLIM 的高精度不是靠单一技巧，而是以下条件叠加：

```text
正确的硬件时间基准
  + LiDAR-IMU 外参和时偏
  + IMU 噪声与偏差建模
  + 逐点去畸变
  + 多分辨率 VGICP
  + 固定滞后平滑与关键帧
  + 局部/全局多扫描配准误差优化
  + 可选 GPU 和人工闭环/平面 BA
```

任何一项错误，精度都会从厘米级退化到米级。

## GLIM 官方是否提到 Kalibr

对当前 `koide3/glim` 主仓库、官方文档和 GitHub Wiki 检索 `Kalibr` 为 0 命中，
对仓库 issue 检索也为 0 命中。GLIM 官方传感器设置只要求：

- 设置 `T_lidar_imu`；
- Livox MID-360 设置 `acc_scale=9.80665`；
- 设置 `imu_time_offset` 和点云/IMU topic；
- `fix_imu_bias=false` 时在线估计 IMU bias；
- 使用 `glim_ext/imu_validator` 检查加速度方向、角速度和 LiDAR-IMU 同步；
- 开始时保持静止几秒，或手工提供 `init_T_world_imu`。

所以不能把 Kalibr 说成 GLIM 的组成部分。更可能是某个团队先用 Kalibr 标定
相机-IMU/IMU 内参，再把修正后的数据和变换输入 GLIM，看起来就像“神秘修正”。

## Kalibr 实际能做什么

Kalibr 官方支持：

- 相机内参和多相机外参；
- 相机-IMU 的空间外参与固定时间偏移；
- IMU 噪声密度和 bias random walk；
- 使用 `scale-misalignment` 等模型估计 IMU 标度、轴间失准和部分尺寸效应；
- 多 IMU 的时空标定；
- 滚动快门相机参数。

Kalibr 的 `camera-imu` 工具默认假设 IMU 已经做过内参校正；需要至少一路相机
作为 aiding sensor。它没有标准、稳定的 Mid-360 + IMU 标定入口。仓库中的
LRF 扩展只针对二维激光测距仪，而且官方明确标记为实验性、非确定性支持。

因此本项目应分工：

| 标定目标 | 首选工具 |
| --- | --- |
| 相机内参 | Kalibr / OpenCV |
| 相机-IMU 外参与时偏 | Kalibr |
| IMU 噪声 | Allan variance / `allan_variance_ros` |
| IMU 标度/轴间失准 | Kalibr `scale-misalignment` 或专用 IMU 内参工具 |
| LiDAR-IMU 外参、时偏、重力和 bias | LI-Init |
| LiDAR-相机外参 | FAST-Calib 或 `direct_visual_lidar_calibration` |

## GLIM 的高精度机制

### 1. 固定滞后平滑而非纯滤波

FAST-LIO2 使用 iterated EKF 和 frame-to-model matching，计算高效，但当前帧状态
会随着新观测被立即固定。LiDAR 短暂完全退化时，错误位姿可能直接污染地图模型。

GLIM 使用 fixed-lag smoothing 和 keyframe-based active target model：

- 优化窗口内的旧状态仍可被更新；
- 新的 LiDAR/IMU 约束可以回传并修正过去几秒的位姿；
- 临时退化恢复后，过去状态和速度可以被拉回；
- 当前帧与多个关键帧建立匹配代价因子，降低长期漂移。

### 2. 直接多扫描配准误差因子

GLIM 不把前端两两配准结果当作不可修改的 pose-graph 边，而是在因子图中直接
最小化多扫描的 VGICP 配准误差。

这样避免两个常见问题：

- 两两配准协方差难以准确建模；
- 小重叠场景的相对位姿本身就有较大偏差。

局部地图对子地图内多帧做 all-to-all 配准优化，全局地图直接最小化高重叠
子地图之间的配准误差。

### 3. 多分辨率、方向验证的 VGICP

GLIM 使用并扩展 VGICP：

- 多分辨率体素地图，改善大位移和室内小尺度收敛；
- surface-orientation-based correspondence validation，降低错误关联；
- 预处理阶段估计点协方差，后续使用体素近似最近邻；
- GPU 上可做全采样、全量配准误差评估；
- CPU backend 支持 GICP/VGICP。

### 4. 完整 LiDAR-IMU 状态

状态包含位姿、速度和六维 IMU bias。IMU 因子贯穿 odometry、local mapping 和
global mapping，不是只用来预测下一帧。

### 5. 人工闭环与平面 BA

GLIM viewer 提供：

- 人工闭环因子；
- Plane Bundle Adjustment；
- 地图点选择和对象删除；
- 多次建图合并。

因此部分公开演示的最终地图精度还包含离线人工修正。车载实时定位不能把
这类人工步骤算进在线能力。

## 论文中的量化证据

GLIM 论文在 Multi-Camera Newer College 数据集的平均 ATE：

| 方法 | 平均 ATE |
| --- | ---: |
| GLIM | 0.088 m |
| DLO | 0.210 m |
| FAST-LIO2 | 0.242 m |
| LIO-SAM | 0.454 m |

在重度 LiDAR 退化真实序列中，论文报告 FAST-LIO2 ATE 为 0.297 到 15.551 m，
GLIM 为 0.017 到 0.389 m。GLIM 在 Livox Avia 跨传感器试验中的 ATE 为
0.041 m。

这些数字只能证明“在该论文传感器和测试条件下有效”，不能保证比赛场地同样
达到厘米级。

## 硬件同步才是被低估的“黑科技”

GLIM 论文实验使用 IEEE 1588 PTP 统一主机、LiDAR 和相机时钟，并用直接
LiDAR-camera 对齐方法标定外参。

FAST-LIVO2 官方开源硬件 `LIV_handhold` 则提供：

- STM32 生成 PPS；
- 为 Livox 生成/补偿 GPRMC 时间；
- 相机硬件触发；
- Mid-360 的 PPS 接法；
- 修改后的 Livox 驱动；
- 硬件原理、线序和 STM32 源码。

这比单纯更换 SLAM 算法更能解释很多高精度演示。尤其对于 Mid-360，当前 K1
实测 `time_type=0`，说明现有采集没有雷达硬件时间戳，仍需补 PPS/GPS/PTP
链路。

## 替代方案审计

| 方案 | 传感器 | 已经验证的优势 | 主要风险 | 对本项目的定位 |
| --- | --- | --- | --- | --- |
| GLIM | LiDAR+IMU，可选视觉扩展 | 固定滞后、全局多帧配准、退化恢复强；论文精度高 | CUDA 官方只支持 NVIDIA；GTSAM 依赖重；人工修正不等于在线 | 7840 精度上限和全局优化基准；K3 先评估 CPU 构建 |
| FAST-LIO2 | LiDAR+IMU | 成熟、计算高效、直接原始点匹配、100 Hz 以上能力、CPU 友好 | frame-to-model，重度退化时易污染；依赖逐点时间和外参 | K3 首选功能/性能对照和快速回退 |
| Point-LIO | LiDAR+IMU | 4–8 kHz 输出，抗严重振动和 IMU 饱和，逐点更新 | 设置 IMU 饱和量和重力单位；地图/通用性需实测 | 四足冲击、高动态和高频状态输出重点候选 |
| DLIO | LiDAR+IMU | 轻量、连续时间运动校正、支持 Livox | 强依赖时间同步、外参和 IMU 内参；ROS2 为分支 | 运动去畸变和轻量前端对照 |
| FAST-LIVO2 | LiDAR+IMU+相机 | T-RO 2024；直接紧耦合 LIV；退化环境鲁棒；官方硬同步设计 | 相机需全局快门/硬件触发；算力要求高；ROS1 主入口 | 7840 高精度主方案候选；K3 后评估 |
| R3LIVE | LiDAR+IMU+相机 | LIO+VIO 紧耦合，LiDAR/纹理同时退化也鲁棒，RGB 地图 | ROS1、GPLv2、外参标定要求高、软件维护较早 | 7840 对照和退化场景验证 |
| LVI-SAM | LiDAR+IMU+相机 | LIO-SAM 与 VINS-Mono 因子图组合，多场景验证 | 依赖回环、GPS/旧 ROS，状态接口复杂 | 因子图/回环对照，不作为首选移植 |
| VINS-Fusion/OpenVINS | 相机+IMU | 成熟的视觉惯性估计、时间/空间在线校准、回环/多传感器扩展 | 无 LiDAR；纹理不足或光照变化会失败 | 相机子系统、VIO 回退和健康监测 |
| KISS-ICP | LiDAR | 无参数、鲁棒、轻量，适合作为 LiDAR-only 基线 | 不用 IMU，高速/退化/纯几何场景有限 | 标定和算法回归的独立基线 |

## 推荐的双平台架构

### 7840 主赛

7840 可以承担较重的参考实现：

```text
Mid-360 + IMU
  → FAST-LIO2 / Point-LIO 基线
  → GLIM CPU 或 GPU（仅在有受支持 NVIDIA GPU 时）
  → FAST-LIVO2 / R3LIVE 精度对照（若相机满足全局快门和硬同步）
  → OAK-D 语义与障碍物输出
```

若是 Ryzen 7 7840HS/7840U 的 Radeon 780M 核显，GLIM 官方 CUDA backend 不能
直接使用；应优先跑 CPU backend，或单独验证 ROCm/HIP 移植。不要按“有 GPU”
就假设 CUDA 可用。

### K3 狗赛

K3 第一版应坚持 CPU/RVV 可移植路径：

```text
Mid-360 + IMU
  → 共同的逐点时间/去畸变处理器
  → FAST-LIO2 或 Point-LIO 的 RISC-V 适配版
  → CPU VGICP/GICP 局部图
  → 低频全局因子图和回环

OAK-D
  → NPU 语义分割/障碍物检测
  → 通过位姿有效期和置信度接入局部地图
```

GLIM 可作为精度上限和离线/低频全局优化工具，但不能假设 CUDA 在 K3 上可用。
K3 PowerVR/A100 需要单独后端和基准，不能直接运行 NVIDIA CUDA。

## 相机方案的关键风险

- OAK-D 型号必须确认全局快门还是滚动快门；
- 必须确认是否能接受外部硬件触发；
- RGB、双目、深度和 IMU 的各自时间戳来源要统一；
- 如果相机只能提供主机到达时间，不要把它当成 tight-LIVO 的硬同步输入；
- FAST-LIVO2/R3LIVE 的精度建立在相机标定、曝光和硬同步上，不只是代码。

第一阶段建议相机主要承担语义和障碍物，不把“相机紧耦合定位”作为 K3 的
实时硬要求。7840 上先验证 tight-LIVO 的精度上限。

## 必须完成的标定链

1. 静止录 2 小时 IMU，计算 Allan variance；
2. 标定相机内参、畸变和滚动快门参数；
3. Kalibr 标定相机-IMU 外参、时偏和 IMU 内参；
4. LI-Init 标定 Mid-360-IMU 时偏、外参、重力和 bias；
5. FAST-Calib/direct visual LiDAR calibration 标定 LiDAR-相机外参；
6. 用 `imu_validator` 检查重力方向、角速度和 bias；
7. PPS/GPS/PTP 后确认 Livox `time_type != 0`；
8. 同一物理传感器安装只复用同一组标定文件；拆装后重新标定外参。

## 下一步实验顺序

1. 先补硬件时间戳链路，录制 `time_type != 0` 的 Mid-360+IMU 数据；
2. 用同一运动数据回放 FAST-LIO2、Point-LIO、GLIM CPU，比较 ATE/RTE/P99；
3. 在 7840 上增加 FAST-LIVO2/R3LIVE 作为相机融合精度参照；
4. K3 到货后先复跑 FAST-LIO2/Point-LIO，不直接移植 CUDA；
5. 相机基础链路稳定后，再决定 NPU 语义与紧耦合 VIO 的优先级。

高精度不是某个算法名字带来的，而是“时间、标定、模型、优化和硬件平台”
同时正确后的系统结果。
