# 进迭时空 K3 定位导航资产复用审计

审计范围：

- K3 定位导航文档 5.3.1-5.3.5；
- SpacemiT Robot SDK 公开仓库；
- `ros2_spacemit_vslam` 公开源码和预编译 RV64 SDK；
- 机器感知、双目深度、语义/实例分割、Unitree Go2 和 Nav2 相关仓库。

## 结论

有四类东西可以直接复用：

1. **SpacemiT 的 RGB-D Mapping / ESDF C++ SDK**；
2. **SpacemiT VSLAM 的双目 VIO C++ SDK**；
3. **NPU 视觉推理和 ROS 2 节点骨架**；
4. **Unitree Go2 的 K3 ROS 2 控制桥接**。

有两类只能借鉴：

- RTAB-Map/Nav2 的 launch 和参数；
- 相机标定、时间戳、录制回放、构建部署流程。

有三类不应作为本项目核心：

- Cartographer、slam_toolbox：2D 激光；
- ORB-SLAM3：RGB-D 稀疏视觉 SLAM；
- `peripherals-lidar`：目前只支持 YDLIDAR/RPLIDAR，不支持 Mid-360。

## 可直接使用的核心资产

### 1. `spacemit_mapping`：RGB-D TSDF/ESDF

公开头文件和 RV64 预编译库：

```text
third_party/spacemit-vslam/modules/mapping/include/spacemit_mapping.h
third_party/spacemit-vslam/modules/mapping/lib/libspacemit_mapping.so
```

重要接口：

- `spacemit_mapping::sdk::Map::integrate(RgbdFrame)`
- `DistanceField::update()`
- `DistanceField::query()`
- `Map::surface_points()`

`RgbdFrame` 接收任意来源的：

- `float` 深度图，单位米；
- RGB8；
- 相机内参；
- `map_from_camera` 位姿；
- 可选排除掩码。

这意味着它**不限定必须是原厂 UVC 相机**。可以把 OAK-D 输出的
深度、RGB 和来自 Mid-360 LIO 的位姿直接喂入，得到 TSDF、表面点和 ESDF。

`DistanceField::query()` 给规划器输出空间距离，可直接用于：

- 障碍物距离查询；
- 可通行区域；
- 机器人足端/机身安全距离；
- 梅花桩和轮胎周围的禁入区域。

许可证：仓库和头文件声明 Apache-2.0；预编译库的第三方授权汇总在
`NOTICE`，分发前必须再次核对。

### 2. `spacemit_vslam`：双目 VO/VIO

公开头文件：

```text
third_party/spacemit-vslam/modules/vslam/include/spacemit_vslam.h
```

关键接口：

- `spacemit_vslam::localization::Session`
- `submit_imu(InertialSample)`
- `process(vector<InputImage>, masks)`
- `trajectory()`
- `map_stats()`

`InputImage` 接收宿主内存中的 Mono8/RGB8 像素、pitch 和纳秒时间戳，
不是 UVC 专用的 DMA-BUF 类型。因此从 DepthAI/OAK-D 提供双目帧是理论
可行的，不一定需要复用原厂 `camera_io` 的相机协议。

当前预编译版本能力：

- 双目；
- 双目惯性；
- RVV 实现；
- 在线全局 SLAM；
- 回环事件接口：否；
- 地图保存/加载：否；
- 重定位：否；
- 单目：否。

因此它能作为实时 VIO/SLAM 核心，但不能指望它直接提供可长期保存并
重定位的完整地图。

### 3. 相机、时间戳和标定代码

`modules/camera` 是完整源码，覆盖：

- Kalibr 内外参读取；
- 相机-IMU 时间偏移；
- 外参；
- 时间戳展开；
- IMU 去重和频率检查；
- MJPEG/MPP 采集；
- DMA-BUF 输入池。

其中 Kalibr、时间对齐和无效时间戳处理可以直接借鉴。原厂相机协议、
MJPEG 打包和 MPP 配置不能假设适用于 OAK-D。

### 4. NPU 双目深度与语义节点

`spacemit-robotics/perception` 提供 LAS2 双目深度：

```text
stereo_matching/include/stereo_matching.h
stereo_matching/lib/libstereo_matching.so
stereo_matching/model/LAS2_M_288x384.fp16.onnx
```

可直接复用：

- NPU/ORT 模型加载；
- 双目视差推理；
- 深度输出；
- 图像预处理。

`ros2_instance_seg` 已实现：

- `/camera/image_raw` 输入；
- YOLOv8-Seg；
- `/perception/instance_segmentation` 的 Mono16 实例掩码；
- 目标框、类别、置信度元数据；
- 可视化调试图像。

把默认 COCO/YOLOv8-Seg 模型替换为自训练的“轮胎、梅花桩、围栏、坑”
数据后，节点主体和消息接口可以直接复用。

`ros2_semantic_seg` 可作为 PP-LiteSeg 区域分割骨架。

许可证：Apache-2.0，最终以各仓库 LICENSE 为准。

### 5. Unitree Go2 的 K3 桥接

官方公开仓库：

```text
spacemit-robotics/unitree-go2
```

支持：

- Go2 定制底板；
- 普通 K3/CoM260 USB；
- 大核/小核通信模式；
- ROS 2 服务 `/go2/set_mode`；
- Wi-Fi/热点；
- 网页和 App 控制；
- 姿态、地形模式和运动策略。

如果本项目的机器狗是 Go2，这是最值得直接复用的软件资产，能避免重新
开发 Unitree 通信和基础控制桥。源码和项目自训模型为 Apache-2.0，
第三方综合地形模型为 MIT。

## 可以借鉴但不能直接运行

### RTAB-Map

文档提供：

- RGB-D SLAM；
- 3D LiDAR `/points` 建图入口；
- 回环检测；
- 障碍物/地面分割；
- Nav2 联动。

可借鉴 launch、话题和参数组织，但 3D LiDAR 入口默认链路较简化，
也没有针对 Mid-360 的非重复扫描和高速运动补偿。

### Nav2

可复用：

- 全局路径规划；
- TF 组织；
- 局部 costmap；
- 速度限制与恢复行为。

不适合直接承担：

- 四足机器人足端落点；
- 轮胎/梅花桩支撑面规划；
- 高动态步态控制。

Nav2 更适合给运动控制器提供全局航点，足端规划由运控或独立落脚模块完成。

### 原厂相机采集

`camera_io` 的录放、时间对齐和标定流程很有价值，但前置条件写明需要
支持内嵌曝光时间戳/IMU 的双目 UVC 相机。OAK-D 使用 XLink/DepthAI，
不能假设原厂采集节点可直接工作。

## 不建议复用

### Cartographer / slam_toolbox

两者都是 2D `/scan` SLAM，依赖轮式里程计和平面 TF。它们可以用于比赛场地
的二维俯视定位参考，但不能解决 Mid-360 三维高速建图、运动畸变和足端障碍物。

### ORB-SLAM3

它能提供 RVV 优化的 RGB-D 视觉里程计和稀疏地图，但输出不是 Nav2 2D
栅格，也不是机器人足端需要的稠密局部地形。可作为视觉位姿备选，不适合做主
障碍物地图。使用前还要单独核对其许可证。

### `peripherals-lidar`

当前公开版本明确只支持：

- YDLIDAR；
- RPLIDAR。

以太网激光雷达接口虽有预留，但没有 Mid-360 驱动，不能直接替代
`Livox-SDK2`。

## 推荐组合

```text
Mid-360 + IMU
  → Livox-SDK2
  → LiDAR-Inertial Odometry
  → 机器人位姿 + LiDAR 几何

OAK-D
  → DepthAI RGB/双目/深度
  ├→ SpacemiT VSLAM Session（若双目/IMU 标定满足）
  └→ YOLOv8-Seg NPU（轮胎/桩/围栏）

位姿 + OAK-D 深度 + RGB + 语义掩码
  → SpacemiT Mapping Map / DistanceField
  → TSDF/表面点/ESDF
  → 障碍物和可通行区域

Unitree 现有运动控制
  ← ROS 2 安全接口 / 候选落点 / 禁入区
```

## 复用优先级

| 优先级 | 资产 | 动作 |
| --- | --- | --- |
| P0 | `unitree-go2` | 确认狗型号，直接适配通信桥 |
| P0 | `spacemit_mapping` 头文件和 RV64 库 | 用 OAK-D 深度 + LIO 位姿接入 |
| P0 | `ros2_instance_seg` | 训练轮胎/围栏/桩模型并接 NPU |
| P1 | `spacemit_vslam::Session` | 实现 OAK-D 双目/IMU 输入桥 |
| P1 | LAS2 stereo matching | 评估 OAK-D 双目深度和 NPU 时延 |
| P2 | RTAB-Map 3D launch | 作为快速建图对照 |
| P2 | Nav2 | 仅做全局路径和二维代价地图参考 |
| 停止 | Cartographer/slam_toolbox | 不作为 3D 主方案 |

## 必须自研的部分

官方资产仍不能直接解决：

1. Mid-360 到 K3 的 ROS 2 适配；
2. Mid-360、OAK-D、IMU 的硬件时间同步；
3. 相机-LiDAR-IMU 三传感器外参标定；
4. 高动态运动畸变补偿；
5. FAST-LIO2/GLIM CPU 的 RISC-V 移植和性能优化；
6. 轮胎、梅花桩、围栏的专用数据集与模型；
7. 轮胎中心/半径、桩顶面、围栏缺口的几何提取；
8. 足端候选落点、支撑面置信度和运控安全接口。

这几项才是本项目真正需要投入研发的部分，也是和普通 ROS 2 小车方案拉开差距的地方。

