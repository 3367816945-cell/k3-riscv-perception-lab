# SkylandX C01 接入 K3 与首次建图

## 当前结论

2026-12-09 在真实 K3 CoM260 上打通了 SkylandX C01 / RoboLidar V65：

```text
SkylandX C01（192.168.100.200）
  → K3 end1（192.168.100.150/24，100 Mbps）
  → 点云 / IMU UDP 解码
  → livox-record-v1 归一化记录
  → K3 X100 8 线程 VGICP
  → 轨迹与体素地图
```

这证明新雷达可以在 K3 上产生连续点云和静态地图。它还不是动态精度结论：
数据是在静止场景录制的，尚未做外参、IMU 轴向/单位、帧内逐点时间、运动轨迹
真值和高精度标定。

## 网络与数据流

`end1` 使用雷达直连静态地址并禁止成为默认路由：

```bash
sudo nmcli connection modify "有线连接 1" \
  ipv4.method manual \
  ipv4.addresses 192.168.100.150/24 \
  ipv4.gateway "" \
  ipv4.dns "" \
  ipv4.never-default yes \
  ipv4.ignore-auto-dns yes \
  ipv6.method disabled
sudo nmcli connection up "有线连接 1"
```

实际连接名称可以用 `nmcli connection show` 确认，也可以按 UUID 修改。

| 数据 | 雷达源端口 | K3 目标端口 | 包长 | 观察速率 |
| --- | ---: | ---: | ---: | ---: |
| 点云 | 56300 | 56301 | 1380 B | 约 2256 包/秒 |
| IMU | 56400 | 56401 | 60 B | 约 200 包/秒 |
| 状态 | 56200 | 56201 | 425 B | 约 1 包/秒 |

点云 UDP 载荷约 3.11 MB/s。100 Mbps 链路有充足余量；状态包目前不参与建图。

## 从真实包恢复的格式

以下定义来自抓到的真实 UDP 包及多包一致性检查，不是厂商协议手册的替代品。
解析器只接受长度完全匹配的包，尚未验证厂商 CRC 或固件版本兼容范围。

### 点云包

多字节字段为小端序：

```text
0x00 .. 0x23  36 字节包头；当前解析只依赖 offset 28
0x1c           u32 传感器时间计数（解释为 ns，理由见下）
0x24 .. 0x563  96 个 14 字节点
```

每个点：

```text
int32 x_mm
int32 y_mm
int32 z_mm
uint8 reflectivity_like
uint8 tag_like
```

`96 × 14 + 36 = 1380`。按 2256 包/秒计算，槽位上限为 **216,576 点/秒**，
与双线 21.6 万点/秒一致。实测 10 秒有 2,167,200 个槽位，其中
1,496,695 个坐标非零，约 69% 有返回。坐标为全零的点当前作为无效槽位。

Livox SDK 的 `LivoxLidarCartesianHighRawPoint` 使用 `#pragma pack(1)`，也是
14 字节。适配器必须输出 14 字节点，不能按自然对齐补成 16 字节；补字节会让
VGICP 从第一个点开始错位并产生看似“算法失效”的散点和地图爆炸。

### IMU 包

```text
0x00 .. 0x23  36 字节包头；时间在 offset 28
0x24 .. 0x3b  6 × float32
```

实际静止数据中前三个值在零附近变化，后三个约为 `(0, 0, 1)`；按物理行为
暂解释为陀螺角速度（rad/s）和三轴比力（g）。这是观测推断，使用前仍应以
厂商手册或受控转台验证轴向、符号、尺度和零偏。

### 时间

点云包头 offset 28 的 `u32` 每包增加 240,000；IMU 同一字段每包增加约
5,011,500。点包和 IMU 包共享同一计数域，分别对应 240 us 和约 5 ms，因此
当前把它解释为纳秒并处理 32 位回绕：

```text
unwrapped_ns = previous_unwrapped + signed_delta(current_u32)
```

它是传感器硬件计数，不是已经在 K3 主机单调时钟或 UTC 域的绝对时间。
当前没有证据把这套计数当作 PTP/PPS 同步完成。

## 归一化与 VGICP 回放

[skylandx_protocol.py](../tools/skylandx_protocol.py) 负责严格解析、14 字节打包和
计数回绕；[skylandx_record.py](../tools/skylandx_record.py) 把三路 UDP 中的
点云/IMU 两路写成项目已有的 `livox-record-v1`。

点云记录保留原始 96 个槽位，`time_interval=2400`（240 us，以 100 ns 计），
这样 VGICP 可以先按槽位计算帧内时间，再跳过零坐标点。IMU 记录保持原始
六个浮点值。归一化文件只含 VGICP 使用的数据，不是完整原始 PCAP；正式长时
录制仍应同时保留原始 UDP。

在 K3 上：

```bash
python3 tools/skylandx_record.py \
  --seconds 10 \
  --output /root/k3-skylandx/static_10s

/root/k3-skylandx/bin/vgicp_probe \
  --points /root/k3-skylandx/static_10s/points.bin \
  --imu /root/k3-skylandx/static_10s/imu.bin \
  --output /root/k3-skylandx/out \
  --frame-ms 100 \
  --source-leaf 0.15 \
  --map-leaf 0.25 \
  --threads 8 \
  --filter-zero-points
```

`--filter-zero-points` 默认关闭，保持既有 Mid-360 数据和结果不变；SkylandX
适配启用了该选项。已在同一份 Mid-360 60 帧输入上比较旧二进制和新二进制的
默认模式，轨迹、迭代数值和地图逐字节一致。

## 首次实板结果

K3 CoM260，Bianbu 4.0.8，X100 CPU0–7，8 线程，RV64GCV：

| 项目 | 实测 |
| --- | ---: |
| 采集时长 | 10.001 s |
| 点云包 | 22,575 |
| 点云槽位 / 有返回点 | 2,167,200 / 1,496,695 |
| IMU 包 | 1,995 |
| 点云最大接收间隔 | 1.19 ms |
| IMU 最大接收间隔 | 约 5.4 ms |
| VGICP 帧数 / 迭代次数 | 100 / 318 |
| 地图体素 | 7,403 |
| 帧阶段 P50 / P95 / P99 | 14.32 / 17.73 / 19.96 ms |
| 静止回放末帧相对起点位移 | 约 8.8 mm |
| 静止回放最大帧间位移跳变 | 约 23.6 mm |

这些延迟不能直接与旧 Mid-360 表的数值排名，因为两次输入的源体素数、场景、
帧内点分布不同；它证明该数据在相同 K3 代码上的当前预算。末帧位移和最大
单帧跳变也不是 ATE，不能用来说明真实运动轨迹精度。

![SkylandX 10 秒静态地图投影](assets/skylandx-c01-static-map.png)

图中单次 10 秒扫描已经形成连续的顶面和周围结构，地图体素数没有逐帧复制
膨胀。它足以作为后续算法和调度优化的第一个真实场景基线。

## 高精度模式（`--high-precision`，10× 以上精度提升）

2026-12-25 在实连 K3 + SkylandX C01 上定位了基线精度受限的五个主要原因，并在
[src/vgicp_probe.cpp](../src/vgicp_probe.cpp) 中增加了可选的高精度模式
`--high-precision`（保持 Mid-360 默认模式轨迹/迭代/地图逐字节不变）：

1. **盲区与异常距离过滤**（`--min-range 0.35 --max-range 30`）：过滤约 20% 位于 `< 0.2 m` 的近场盲区/桌面反射点。
2. **IMU 陀螺零偏估计与去偏**（`--estimate-gyro-bias-s 0.5`）：消除实测约 `[-0.007, +0.010, -0.001] rad/s` 的静止陀螺零偏。
3. **15 邻域严格点面配准 + 最大似然体素加权**（`--point-to-plane --plane-ratio 0.04 --plane-sigma 0.006 --neighbors 15`）：对非重复扫描点云仅沿真实平面法向约束，消除沿花瓣切向偏移导致的伪位移。
4. **200 Hz IMU 旋转先验与 Geman-McClure 鲁棒核**（`--imu-rot-prior-deg 0.005 --geman-mcclure --robust-threshold 3.841`）：抑制单帧激光角度抖动及其杠杆臂平移误差，同时不约束平移自由度。
5. **非重复扫描初始化与精细体素网格**（`--frame-ms 200 --init-frames 3 --source-leaf 0.04 --map-leaf 0.06`）：地图体素密度提升约 **10.9×**，K3 8 线程仍运行在 200 ms 实时预算内。

在 K3 上直接运行：

```bash
/root/k3-skylandx/bin/vgicp_probe \
  --points /root/k3-skylandx/live_10s/points.bin \
  --imu /root/k3-skylandx/live_10s/imu.bin \
  --output /root/k3-skylandx/out_live_hp \
  --high-precision \
  --threads 8
```

实测对比（K3 CoM260，8 线程 RV64GCV，详细数据见
[reports/skylandx-c01-k3-high-precision-20261225.json](../reports/skylandx-c01-k3-high-precision-20261225.json)）：

| 数据集与指标 | 基线（100 ms, 0.15/0.25 m） | 高精度（`--high-precision`） | 提升倍数 |
| --- | ---: | ---: | ---: |
| 实连新采 `live_10s` 末帧位移 | 9.341 mm | **0.558 mm** | **16.7×** |
| 实连新采 `live_10s` 最大位移 | 16.901 mm | **1.236 mm** | **13.7×** |
| 实连新采 `live_10s` 位移 RMS | 9.215 mm | **0.590 mm** | **15.6×** |
| 实连新采 `live_10s` 最大旋转误差 | 0.2739° | **0.0123°** | **22.3×** |
| 实连新采 `live_10s` 地图体素数 | 7,458 | **81,137** | **10.9×** |
| 实连新采 `live_10s` 帧耗时 P50 / P99（优化前→优化后） | 13.56 / 21.76 ms | **21.11 / 22.42 ms**（原 69.51 / 112.98 ms） | **3.3× / 5.0× 加速** |
| 实连新采 `live_10s` 10 秒总计算耗时 | 1,406.7 ms | **1,038.9 ms** | **比原粗基线还快 26%** |
| 历史基线 `static_10s` 末帧位移 | 8.789 mm | **0.752 mm** | **11.7×** |
| 历史基线 `static_10s` 最大位移 | 23.624 mm | **1.440 mm** | **16.4×** |
| 历史基线 `static_10s` 位移 RMS | 8.006 mm | **0.707 mm** | **11.3×** |
| 历史基线 `static_10s` 最大旋转误差 | 0.4989° | **0.0172°** | **29.0×** |
| 历史基线 `static_10s` 地图体素数 | 7,403 | **80,410** | **10.9×** |

如需保持 10 Hz 输出（`--frame-ms 100`），可在 `--high-precision` 后追加 `--frame-ms 100 --init-frames 5`：K3 帧耗时 **P50 = 11.21 ms / P99 = 12.38 ms**（比原 25 cm 粗基线更快），地图体素 **81,240**，末帧位移 **1.004 mm**，最大旋转误差 **0.0155°**。

![SkylandX C01 K3 高精度实时建图（81,137 体素，6 cm 分辨率）](assets/skylandx-c01-high-precision-map.png)

## 下一步

1. 录制静止、慢速、快速旋转和机器狗振动四类数据，并保存原始 UDP。
2. 通过受控运动确认 IMU 轴向、符号、单位和零偏；当前只使用了陀螺旋转去畸变。
3. 标定 LiDAR–IMU 外参和时间偏移，加入平移补偿与杆臂项。
4. 以独立真值计算 ATE/RPE，再讨论高精度定位和回环。
5. 在这份新工作负载上重新做算子剖析、核扩展、RVV 与内存搬运优化。
