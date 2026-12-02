# 离线帧组装与陀螺去畸变

## 当前范围

`livox_offline_deskew` 从 `livox-record-v1` 的点云和 IMU 文件生成 10 Hz 帧。
当前实现只做陀螺积分产生的旋转补偿：

```text
原始点云包
  → 按时间戳组装 100 ms 帧
  → IMU 四元数轨迹
  → 帧时间与逐点时间之间插值姿态
  → 变换到帧起始坐标系
  → PCD
```

尚未包含：

- 加速度积分产生的平移补偿；
- 陀螺零偏估计；
- LiDAR-IMU 外参；
- 扫描匹配、速度估计或全局位姿；
- PTP/GPS 硬件时钟同步。

因此它是后续 VGICP/GICP 的输入层，不是完整 LIO。

## 逐点时间

点云包基准时间来自记录头。包内第 `i` 个点的时间为：

```text
packet_timestamp + i * time_interval * 100 / dot_num
```

时间单位均为纳秒。当前 Mid-360 的 `time_type=0`，所以包基准时间是主机接收
单调钟，不是雷达硬件时间。该路径可用于功能验证，但最终硬件时间基准必须补
PTP/GPS。

## 姿态处理

- 以 IMU 第一帧为单位四元数；
- 用相邻 IMU 样本的平均角速度做四元数积分；
- 通过 `lower_bound + slerp` 查询任意点时刻的姿态；
- 每帧使用帧起始姿态作为参考；
- 只对点坐标做旋转，不做平移。

## 命令

```bash
livox_offline_deskew \
  --points points.bin \
  --imu imu.bin \
  --output output_directory \
  --frame-ms 100
```

参数：

- `--max-frames N`：只处理前 N 帧，用于快速验证；
- `--no-deskew`：输出未补偿帧，用于 A/B 对照。

## 静态数据验证

使用 `static_room_async_20261117` 的前两帧：

| 帧 | 点数 | 最大旋转 |
| --- | ---: | ---: |
| 0 | 20,160 | 0.092° |
| 1 | 19,968 | 0.089° |

原始帧与去畸变帧相比：

| 帧 | 平均点位移 | P95 位移 | 最大位移 |
| --- | ---: | ---: | ---: |
| 0 | 1.53 mm | 4.44 mm | 12.37 mm |
| 1 | 1.85 mm | 5.33 mm | 15.20 mm |

静态场景中补偿量很小，符合预期。x86 与 K1 生成的 PCD、`frames.csv` 和
`deskew_summary.json` SHA-256 全部一致。

静态数据只能验证实现正确性和跨平台确定性，不能证明快速运动时的去畸变质量。
下一项有效验证是录制 `motion_hall`：手持雷达完成快速左右转、俯仰和前后移动。

## 输出

```text
frame_000000.pcd
frame_000001.pcd
...
frames.csv
deskew_summary.json
```

`frames.csv` 记录每帧起止时间、点云包数、点数、最大旋转角和文件名。
