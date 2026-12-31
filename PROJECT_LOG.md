# PROJECT_LOG — RISC-V K3 + SkylandX C01 实时 3D 数字孪生

> 本日志记录 SpacemiT K3（RISC-V RV64GCV，X100 8 核）+ SkylandX C01 / RoboLidar V65 固态激光雷达从零打通、10×+ 精度重构、3.3×–5.0× 性能加速，到“30 秒手持 K3 扫完整间实验室：纯 RISC-V 实时 3D 数字孪生”的完整工程迭代与**实板真机数据**（绝不伪造任何指标）。

---

## 硬件与传感器基线

- **计算平台**：SpacemiT K3 CoM260 IFX（Bianbu 4.0.8，X100 CPU0–7，RV64GCV，`vlenb = 32`）
- **激光雷达**：SkylandX C01 / RoboLidar V65（`DevType:AIO-C06`, `FmVer:1A60B09`）
  - 直连 K3 `end1`（`192.168.100.200` → `192.168.100.150/24`，100 Mbps）
  - 点云 UDP 端口 `56301`（1380 B/包，96 点 × 14 B，`~2257 包/秒`，21.6 万槽位/秒）
  - IMU UDP 端口 `56401`（60 B/包，`200 Hz`，6 × float32）

---

## Phase 1：SkylandX C01 实板接入与静态建图基线（2026-12-09）

- **完成内容**：逆向恢复 SkylandX C01 UDP 线格式（36 B 头 + 96 × 14 B 紧密打包坐标 + 32-bit 硬件纳秒计数回绕），写出 `tools/skylandx_protocol.py`、`tools/skylandx_record.py`，并接入 `src/vgicp_probe.cpp`（`--filter-zero-points`）。
- **实板基线指标**（`static_10s`，100 ms/帧，体素 `0.15 m / 0.25 m`，8 线程）：
  - 帧耗时：P50 `14.32 ms` / P95 `17.73 ms` / P99 `19.96 ms`
  - 静止末帧位移：`8.789 mm`，最大位移跳变：`23.624 mm`，位移 RMS：`8.006 mm`
  - 最大旋转误差：`0.4989°`
  - 地图体素数：`7,403`（25 cm 分辨率，轮廓较粗）
- **证据**：[reports/skylandx-c01-k3-static-20261209.json](reports/skylandx-c01-k3-static-20261209.json)

---

## Phase 2：定位瓶颈并实现 10× 以上精度跃升（2026-12-25）

### 诊断出的 5 个真实精度瓶颈
1. **近场盲区反射点**：实连数据中约 `20.5%` 非零点落在 `< 0.2 m` 盲区/桌面，直接拉偏配准。
2. **IMU 静止陀螺零偏未扣除**：实测静止陀螺零偏约 `[-0.0070, +0.0103, -0.0009] rad/s`，直接积分导致每帧系统性旋转切变。
3. **单点体素协方差失真 + 非重复花瓣切向偏移**：1 点体素协方差为 `0`，加 `1e-5 * I` 后信息权重反而比真实墙面高 100×；且非重复花瓣扫描相邻帧沿墙面切向偏移会产生伪平移。
4. **未融合 200 Hz IMU 旋转先验**：单帧激光 `~0.07°` 角度抖动在 4 m 墙面通过杠杆臂放大为 `~4.9 mm` 平移误差。
5. **体素过粗（25 cm）且 5 次迭代过早截断**。

### 算法升级（`--high-precision`）
- 近远距滤波（`0.35 m – 30 m`）+ 初始 0.5 s 静止陀螺零偏估计与去偏。
- 15 邻域严格点面配准（`--point-to-plane`，`plane_ratio = 0.04`，`plane_sigma = 0.006 m`）+ 最大似然体素支持度加权 + Geman-McClure 鲁棒核（彻底抑制离群点）。
- 200 Hz IMU 旋转预测与 MAP 旋转先验（平移完全自由，不约束运动）+ 精细体素网格（`source 4 cm / map 6 cm`）。

### 优化前实测（精度达标，但耗时偏高）
- `live_10s`（2026-12-25 现场新采 10 秒）：末帧位移 `9.341 → 0.548 mm`（**17.0×**），最大旋转 `0.2739° → 0.0123°`（**22.2×**），地图体素 `7,458 → 81,134`（**10.9×**）。
- 当时瓶颈：帧耗时 P50 `69.51 ms` / P99 `112.98 ms`，10 秒总计算 `3,422 ms`（O2 占 27.6%、O3 占 19.2%、O4 占 16.2%、O1 占 14.6%、O9 占 9.2%）。

---

## Phase 3：K3 底层性能爆发——10.9× 更密还比旧基线更快（2026-12-25）

### 6 项硬核底层优化
1. **紧凑开放寻址 `VoxelMap`**：索引槽位压缩至 `16 B/slot`（键 12 B + 索引 4 B）+ 稠密值数组，索引表从 `31.5 MB → 4.0 MB`，消除 O9 37 ms 重哈希尖峰。
2. **O1 复用扁平哈希表（`FlatAccumulatorMap`）**：彻底消除每帧 `~11,500` 次 `std::unordered_map` 堆分配。
3. **无三角函数快速 3×3 Jacobi**：用纯乘加 + 开方替换 `atan2/sin/cos`，6 轮收敛。
4. **跨迭代体素键平面缓存 + O2/O3/O4 融合**：高斯牛顿迭代 1..N 若体素键未变直接复用局部平面法向，跳过 98%+ 重复 27 邻域查询与特征分解。
5. **Rank-1 点面并行 O6 Hessian 归约**：利用点面信息矩阵秩 1 特性减少 15× FLOPs，按固定分块 8 线程确定性并行归约。
6. **O0 逐包相对四元数插值 + `frame.points` 缓冲复用**。

### K3 8 线程实板前后对比（`live_10s`）

| 模式 | 帧耗时 P50 | 帧耗时 P99 | 10 秒总计算 | 匹配阶段 M | 末帧 / 最大位移 | 最大旋转 | 地图体素 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 原 25 cm 粗基线（10 Hz） | 13.56 ms | 21.76 ms | 1,406.7 ms | 681 ms | 9.341 / 16.901 mm | 0.2739° | 7,458 |
| 高精度优化前（5 Hz, 6 cm） | 69.51 ms | 112.98 ms | 3,422.0 ms | 2,303 ms | 0.548 / 1.224 mm | 0.0123° | 81,134 |
| **高精度优化后（5 Hz, 6 cm）** | **21.11 ms** | **22.42 ms** | **1,038.9 ms** | **315 ms（7.3×）** | **0.558 / 1.236 mm** | **0.0123°** | **81,137** |
| **高精度优化后（10 Hz, 6 cm）** | **11.21 ms** | **12.38 ms** | **1,112.7 ms** | **373 ms** | **1.004 / 2.453 mm** | **0.0155°** | **81,240** |

- **关键结论**：匹配阶段提速 **7.3×**，P99 延迟提速 **5.0×**，在地图体素密度 **10.9×**、精度 **16.7×** 的前提下，10 秒总计算时间与 10 Hz 单帧延迟均**全面超越原 25 cm 粗基线**。
- **证据**：[reports/skylandx-c01-k3-high-precision-20261225.json](reports/skylandx-c01-k3-high-precision-20261225.json)、[docs/assets/skylandx-c01-high-precision-map.png](docs/assets/skylandx-c01-high-precision-map.png)

---

## Phase 4：30 秒手持 K3 扫完整间实验室——纯 RISC-V 实时 3D 数字孪生（进行中）

- **目标**：单手拎着 K3 + SkylandX C01 走一圈（30 秒），浏览器零依赖实时生长 6 cm 高精度 3D 实验室数字孪生 + 红色运动轨迹 + K3 实时耗时/负载仪表盘。
- **核心新增能力**：
  1. **动态手持运动适配（`--handheld`）**：6-DoF 恒速运动预测（`prev_pose * prev_delta`），避免行走时单帧跨越 6 cm 体素丢失初值；放宽 IMU 旋转先验避免未标定外参在急转弯时对抗激光点面配准。
  2. **实时增量流输出（`--stream-json`）**：每帧处理完立即以 NDJSON 流式输出当前位姿、耗时、新增/更新体素坐标，直接喂给实时 Web 可视化服务。
  3. **零依赖 60 FPS WebGL2 3D 数字孪生前端（`demo_web/index.html` + `demo_web/twin_server.py`）**：纯离线运行（零 CDN、零 ROS、零 npm），支持自由环绕 / 上帝俯视 / 第一视角跟随 / 自动 360° 巡航、实时增长点云与轨迹线、以及实板一键启动脚本。
- **待上板验证项**：
  - [x] 运行 `scripts/k3-calibrate-imu.ps1 -Seconds 25` 完成三轴慢转 + 画 8 字自动标定，生成 [config/skylandx_imu_calib.json](config/skylandx_imu_calib.json)（2026-12-30 实测完成！）。
  - [ ] 运行 `scripts/k3-digital-twin.ps1 -Mode live -Seconds 30` 手持走完实验室一圈，实测动态建图完整度与 B 站录屏成片。

---

## Phase 5：实板完成 25 秒自动轴向/外参标定 + 18 维紧耦合 LIO IEKF 动态验证（2026-12-30）

无需任何额外标定硬件（无转台、无标定板），在 K3 + SkylandX C01 真机上完成了真实 25 秒三轴激励标定与紧耦合 IEKF 对比验证：

1. **自动轴向与外参标定实测结果（[config/skylandx_imu_calib.json](config/skylandx_imu_calib.json)）**：
   - 采集 `56,415` 点云包（`3,579,118` 有效点）+ `4,988` IMU 包（`0` 丢包/乱序），有效激励帧 `130 / 249`；
   - **激光-IMU 角速度余弦相似度 = `0.9697`（97.0%）**；
   - **轴向实证**：`Lidar_X ← +IMU_X`, `Lidar_Y ← +IMU_Y`, `Lidar_Z ← +IMU_Z`（与激光坐标系一致），同时标出约 **`1.43°` 安装偏航角微偏**与 **`-4.0 ms` 时间偏移**；
   - 自动识别加计单位为 `g`（`9.80665` 换算后重力模长 `9.818 m/s²`），实测陀螺零偏 `[-0.00364, +0.00797, +0.00175] rad/s`。
2. **18 维紧耦合 LIO IEKF（`--lio-iekf --calib`）真机动态对比（同一份 25 秒三轴手持旋转数据，K3 8 线程）**：

| 模式 | 总迭代次数 | 帧收敛率 | 平均点面残差 Cost | 地图体素数（重影越少越紧致） | 帧耗时 P50 / P99 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 纯激光无标定（`--handheld --no-deskew`） | 1,700 | 167 / 247（67.6%） | 1.297 | 7,769（存在转弯拖影） | 3.00 / 4.32 ms |
| **标定后 18 维紧耦合 IEKF（`--calib --lio-iekf`）** | **1,103（-35%）** | **236 / 247（95.5%）** | **0.880（-32%）** | **6,099（-21.5% 消重影）** | **3.29 / 4.31 ms** |

3. **静态高精度验证（`live_10s`，K3 8 线程）**：
   - **IEKF-5Hz**：**P50 = `19.37 ms` / P99 = `22.07 ms`**，末帧位移 **`0.515 mm`**（**18.1×**）、最大位移 **`1.118 mm`**（**15.1×**）、RMS **`0.573 mm`**（**16.1×**）。
   - **IEKF-10Hz**：**P50 = `10.25 ms` / P99 = `11.96 ms`**，末帧位移 **`0.985 mm`**，体素 `81,281`。

---

## Phase 6：点面配准路径 RVV 1.0 向量化与 K3 真机闭环（2026-12-30 完成）

### 1. 诊断驱动定位（K3 真机 `perf record` + `perf stat`）
在 K3 上对 Phase 3.5 基线执行全核 `perf record -F 999` 采样，暴露出 4 个最核心的硬件/算法热点：
- `aggregate_candidates` + `std::__adjust_heap`（`26.9%` CPU cycles）：两遍随机指针遍历 `MapVoxel` + `partial_sort` 堆调整；
- `Probe::process::{lambda#1}`（`21.0%` CPU cycles）：点面坐标变换、残差、Geman-McClure 与秩 1 Hessian 外积累加纯标量执行；
- `query_candidates`（`17.6%` CPU cycles）：27 邻域查表前无条件计算全部 `voxel_center` 与 `distance_squared`；
- 单线程墙钟热点：`voxelize` 占 wall time 30%（其中对 120 B `SourceVoxel` 整结构体 `std::sort` 占了体素化近一半时间）；`O0` 在 25 s 动态数据中占 wall time 37%（每包 96 点逐点调用含 `acos/sin` 的 `slerp`）。

### 2. 四项底层与 RVV 1.0 优化落地（[src/vgicp_probe.cpp](src/vgicp_probe.cpp)）
1. **Kernel A — SoA + RVV 1.0 点面残差、Geman-McClure 与秩 1 Hessian 归约（`transform_chunk_soa` + `accumulate_p2p_chunk`）**：
   - 将点面路径的源体素打包为连续 SoA，在 256 点 L1 驻留分块内用 RVV 1.0 `e64m2` 批量完成坐标变换 `pw = R * sm + t`；
   - 有效对应点打包进 64 B 对齐 SoA 缓冲，用 RVV 1.0 `e64m1`（与 X100 `VLEN=256` 4×`double` 宽度 1:1 匹配）分两段（前 3 行 18 累加器 + 后 3 行 9 累加器）执行 `vfmacc.vv` 外积累加，末尾一次 `vfredusum` 归约。
   - K3 原生 `g++ 15.2.0 -O3 -march=rv64gcv -S` 汇编审计确认：**`vfmacc.vv = 35`、`vfredusum = 28`、`vsNr_spill = 0`、`vlNr_reload = 0`**（彻底零向量寄存器溢出）。
2. **Kernel B — 单遍基准平移协方差聚合与懒距离筛选（`query_and_aggregate_p2p`）**：
   - 27 邻域仅收集非空 `MapVoxel*` 指针，仅在 `count > neighbors` 时才计算距离并用 `std::nth_element` 替代 `partial_sort`；
   - 以首个邻域体素均值为参考原点 `p0` 做单遍二阶矩聚合，将随机 `MapVoxel` 指针访存减半同时保持双精度数值稳定。
3. **Kernel C — `O0` 批量解码、距离滤波与 RVV 1.0 `e64m2` 线性矩阵去畸变（`decode_and_deskew_packet_fast`）**：
   - 针对 0.44 ms 单包内极小旋转增量，用 `R(f) = R0 + f * (R1 - R0)` + RVV 1.0 `e64m2` 批量旋转替代每秒 21.6 万次逐点 `slerp()` 三角函数调用。
4. **Kernel D — `O1` 16 B 轻量索引排序与乘法体素键（`voxelize` + `integrate_map`）**：
   - 排序对象从 120 B `SourceVoxel` 压缩为 16 B `{x, y, z, idx}`（搬移量缩小 7.5×），`voxel_key` 全面改用 `* inv_leaf` 消除除法。

### 3. K3 真机实测 A/B 对比（X100 8 线程 `RV64GCV`）

| 数据集与模式 | 基线 P50 / P99 | **Phase 6 P50 / P99** | 总耗时（基线 → Phase 6） | 分阶段耗时（O0 / O1 / O4 / O9） | 精度 / 收敛验证 |
| --- | ---: | ---: | ---: | --- | --- |
| `live_10s` HP-10Hz (6 cm, `--no-rvv`) | 9.90 / 11.47 ms | 6.82 / 7.97 ms | 987.9 → 675.9 ms（1.46×） | `67.9 / 191.0 / 259.3 / 146.5 ms` | 81,211 vox, 486 iters, `1.301 mm`（0 误差） |
| **`live_10s` HP-10Hz (6 cm, RVV 1.0)** | **9.90 / 11.47 ms** | **6.50 / 7.20 ms** | **987.9 → 641.1 ms（1.54×）** | **`66.6 / 179.8 / 247.1 / 137.4 ms`** | **81,211 vox, 486 iters, `1.301 mm`（0 误差）** |
| **`live_10s` IEKF-10Hz (6 cm, RVV 1.0)** | **10.30 / 12.02 ms** | **6.57 / 7.45 ms** | **1027.7 → 656.2 ms（1.57×）** | **`66.6 / 182.4 / 259.8 / 134.5 ms`** | **81,215 vox, 651 iters, `1.338 mm`（0 误差）** |
| **`live_10s` HP-5Hz (6 cm, RVV 1.0)** | **18.79 / 20.43 ms** | **11.75 / 12.86 ms** | **927.7 → 580.1 ms（1.60×）** | **`66.1 / 197.1 / 178.3 / 133.9 ms`** | **81,137 vox, `0.558 mm`（0 误差）** |
| **`live_10s` IEKF-5Hz (6 cm, RVV 1.0)** | **19.37 / 22.07 ms** | **12.49 / 13.27 ms** | **~960 → 615.2 ms（1.56×）** | **`70.3 / 201.1 / 194.8 / 142.8 ms`** | **81,156 vox, 47/47, `0.566 mm`** |
| **`calib_25s` 动态 IEKF-10Hz (250 帧)** | **3.39 / 4.31 ms** | **1.95 / 2.62 ms** | **841.8 → 487.2 ms（1.73×）** | **`144.4 / 108.7 / 180.6 / 34.2 ms`** | **6,099 vox, 236/247 (95.5%)（0 误差）** |

- **`perf stat` 硬件计数器闭环**：
  - `live_10s` HP-10Hz：`cycles` `6.22B → 4.63B`（**-25.7%**），`instructions` `3.36B → 2.66B`（**-20.8%**），`L1-dcache-loads` `1.37B → 0.70B`（**-49.2%**），`IPC` `0.54 → 0.58`。
  - `calib_25s` 动态 IEKF-10Hz：`cycles` `3.29B → 2.25B`（**-31.5%**），`L1-dcache-loads` `775M → 487M`（**-37.2%**），`IPC` `0.68 → 0.81`（**+19.1%**）；25 秒动态三轴数据仅用 **`0.487 s`** 算完（**51.3× 实时**）。
- **兼容性回归**：默认 VGICP 路径（30 帧 `trajectory.csv` 与 `iterations.csv`）与旧基线 `diff` 零差异（`LEGACY_COMPAT_EXACT_MATCH`），已部署至 K3 `/root/k3-skylandx/bin/vgicp_probe`。

---

## Phase 7：8 核无锁空间分带并行体素化与 Cache 局部性实证（2026-12-30 完成）

### 1. `perf record` 二次定位与架构实验对照
在 Phase 6 之后，`O1`（单线程体素化 `180 ms`）成为第一大串行瓶颈。我们在 K3 真机上对比了两种 8 核无锁分桶并行体素化方案，并用 `perf stat` 抓出了一条极具教学与工程价值的 Cache 局部性结论：
- **反例（随机哈希分桶 `VoxelHash(key) & 7`）**：虽然 `O1` 从 `179.8 ms → 84.8 ms`（提速 `2.1×`），但随机分桶彻底打碎了 `SourceVoxel` 的 3D 空间局部性，导致后续 `O4` 27 邻域查表的 `L1-dcache-load-misses` 从 `40.9M` 暴涨至 `62.1M`（**+51.6%**），`O4` 反而倒退 `+87 ms`，把并行收益吃光。
- **正解（空间连续分带 `Spatial-Slab Partitioning, (key.x >> 3) & 7`）**：每 `32 cm` 连续空间带归属同一无锁桶、桶内按 `(x, y, z)` 排序，既保持 8 核键空间严格不相交（零锁零合并），又 100% 恢复 3D 空间局部性——`L1-dcache-load-misses` 立刻回落至 `43.9M`（省回 `18.2M` 次 L1 Miss），端到端全面刷新纪录。
- 同时验证了 `O9` 地图融合零中间数组的对称 6 元 `R·C·R^T` 展开（避免大中间数组额外读写带宽开销）。

### 2. K3 真机全量实测汇总（Phase 3.5 基线 → Phase 6 → Phase 7，X100 8 线程 `RV64GCV`）

| 数据集与模式 | Phase 3.5 基线 | Phase 6 (RVV 1.0) | **Phase 7 (RVV + 空间分带并行)** | 总计算耗时（10 s / 25 s） | 精度与收敛验证 |
| --- | ---: | ---: | ---: | ---: | --- |
| `live_10s` HP-10Hz（6 cm） | 9.90 / 11.47 ms | 6.50 / 7.20 ms | **5.74 / 7.60 ms** | **571.4 ms（17.5× 实时）** | 81,211 vox, `1.301 mm`（0 误差） |
| `live_10s` IEKF-10Hz（6 cm） | 10.30 / 12.02 ms | 6.57 / 7.45 ms | **5.75 / 6.86 ms** | **564.1 ms（17.7× 实时）** | 81,215 vox, `1.338 mm`（0 误差） |
| `live_10s` HP-5Hz（6 cm） | 18.79 / 20.43 ms | 11.75 / 12.86 ms | **9.37 / 10.37 ms** | **459.0 ms（21.8× 实时）** | 81,137 vox, `0.558 mm`（0 误差） |
| `live_10s` IEKF-5Hz（6 cm） | 19.37 / 22.07 ms | 12.49 / 13.27 ms | **9.93 / 11.44 ms** | **486.3 ms（20.6× 实时）** | 81,156 vox, 47/47, `0.566 mm` |
| `calib_25s` 动态 IEKF-10Hz（8 cm） | 3.39 / 4.31 ms | 1.95 / 2.62 ms | **1.80 / 2.51 ms** | **458.1 ms（54.6× 实时）** | 6,099 vox, 236/247 (95.5%)（0 误差） |

- 默认 VGICP 路径验证通过 `LEGACY_COMPAT_EXACT_MATCH`，已部署至 K3 `/root/k3-skylandx/bin/vgicp_probe`。

---

## Phase 8：K3 X100 真实硅片微架构全息探测与硬件感知优化（2026-12-30 完成）

### 1. K3 X100 实测硬件微架构画像（[tools/k3_uarch_probe.cpp](tools/k3_uarch_probe.cpp) & [docs/K3_X100_UARCH.md](docs/K3_X100_UARCH.md)）
直接在 K3 真机上实测出此前未测量的关键物理边界：
- **真实 ISA 扩展**：`rv64gcv` 之外还支持 `zba/zbb/zbc/zbs`、`zfa`（单指令 `fround.d`）、`zicond`（`czero`）、`zihintpause`、`zicbop`；此前仅用 `-march=rv64gcv` 封印了这些硬件加速单元。
- **真实 Cache / DDR 延迟阶梯（2.00 GHz）**：L1D（`64 KB`, 4-way）=`2.00 ns (4.0 cycles)`；L2（双 Cluster 各共享 `4 MB`, 16-way，有效甜区 ≤ 2–3 MB）=`11.0–13.0 ns (22–26 cycles)`；DDR（≥ 6 MB）=`156–173 ns (313–345 cycles)`。
- **真实带宽**：1T L1D `31.32 GB/s`、1T L2 `18.78 GB/s`、1T DDR `6.11 GB/s`、4T 单 Cluster DDR `10.06 GB/s`、8T 双 Cluster DDR `16.95 GB/s`（`1.68×`）。
- **核间通信与屏障**：同簇乒乓 `232.2 ns RTT` vs 跨簇 `414.9 ns RTT`（`1.79×`）；8 核屏障 `futex(cv)` = `33.18 µs` vs `Zihintpause` 用户态自旋 = **`0.83 µs`（快 `40.0×`）**。
- **RVV 1.0 真实吞吐**：`FP64 e64m1` `12.75 GFLOP/s`、`FP64 e64m2` `15.95 GFLOP/s`（+25%）、`FP32 e32m1` `31.94 GFLOP/s`（2.0×）、`vfrdiv.vf` `66.15 cyc/inst`、`vfredusum` `10.01 cyc/inst`。

### 2. 硬件感知优化落地与 K3 真机闭环
1. 启用 K3 完整 RVA23 扩展 `-march=rv64gcv_zba_zbb_zbc_zbs_zfa_zicond`（`objdump` 实证发射 `fround=18`、`sh123add=433`、`czero=14`、`floor_call=0`）。
2. 将 `WorkerPool` 升级为 **Hybrid `Zihintpause` Spin-then-Park Barrier**（`seq_cst` 序保证 RVWMO 弱内存序下零 lost-wakeup；帧内热态 `0.83 µs` 零内核陷入唤醒，帧间空闲自动休眠 0% 占空比）。

| 数据集与模式（K3 8 核 X100） | Phase 7 | **Phase 8（RVA23 + `Zihintpause`）** | 总耗时（实时倍率） | 精度与收敛验证 |
| --- | ---: | ---: | ---: | --- |
| **`live_10s` HP-10Hz（6 cm，81k vox）** | 5.74 ms | **`4.88 ms`（首次破 5 ms！）** | **`485.7 ms`（20.6× 实时）** | `1.301 mm`（0 误差） |
| **`live_10s` IEKF-10Hz（6 cm，81k vox）** | 5.75 ms | **`5.07 ms`** | **`505.9 ms`（19.8× 实时）** | `1.338 mm`（0 误差） |
| **`live_10s` HP-5Hz（6 cm，81k vox）** | 9.37 ms | **`8.67 ms`** | **`429.9 ms`（23.3× 实时）** | `0.558 mm`（0 误差） |
| **`live_10s` IEKF-5Hz（6 cm，81k vox）** | 9.93 ms | **`8.83 ms`** | **`433.3 ms`（23.1× 实时）** | `0.566 mm`，47/47 收敛 |
| **`calib_25s` 动态 IEKF-10Hz（250 帧）** | 1.80 ms | **`1.50 ms`** | **`386.9 ms`（64.6× 实时）** | `236/247 (95.5%)`（0 误差） |

- `calib_25s` 内核 `sys` 时间从 `0.385 s → 0.085 s`（**-78%**）；默认路径 `LEGACY_COMPAT_EXACT_MATCH` 通过，已部署至 K3 `/root/k3-skylandx/bin/vgicp_probe`。

---

## Phase 9：44 字节紧凑地图存储（`float32` 存储 + `double` 运算）实板验证（2026-12-30 完成）

- **改动**：新增 `CompactVoxelMap`（44 B/体素：3×`float` 均值 + 6×`float` 对称协方差上三角 + `weight/intensity`，较原 112 B `MapVoxel` 体积缩小 **2.55× / -61% RAM**），仅用于点面模式地图存储；所有协方差聚合、3×3 Jacobi、残差与 18 维 ES-IEKF 求解保持 100% `double` 双精度。
- **K3 真机 A/B 实测（8 核 X100，RVA23）**：
  - **`live_10s` HP-10Hz（6 cm，81,211 vox）**：P50 `4.88 → 4.64 ms`、P99 `7.86 → 7.36 ms`、总耗时 `485.7 → 460.6 ms`（**21.7× 实时**），`O4` `226.6 → 210.9 ms`、`O9` `121.1 → 99.9 ms`（-17.5%），L1 Miss `40.6M → 37.9M`；**精度零误差**（`1.301 mm`, `cost=0.353`, `97/97` 收敛）。
  - **`live_10s` IEKF-10Hz（6 cm，81,215 vox）**：**首次破 5 ms**，P50 `5.07 → 4.86 ms`、P99 `8.89 → 8.45 ms`、总耗时 `505.9 → 482.6 ms`（**20.7× 实时**）；**精度零误差**（`1.338 mm`, `cost=0.352`, `93/97` 收敛）。
  - **`live_10s` HP-5Hz / IEKF-5Hz**：P50 分别降至 **`8.35 ms`** / **`8.61 ms`**，精度与基线小数点后 3 位完全一致（`0.558 mm` / `0.566 mm`）。
  - **`calib_25s` 动态 IEKF-10Hz（6,099 vox）**：因 6k 体素原体积仅 683 KB 已常驻 4 MB L2，延迟基本持平（`1.50 → 1.51 ms`），收敛率与 Cost 完全一致（`236/247 = 95.5%`, `cost=0.880`）。
- **结论**：81k 体素地图内存从 `9.10 MB` 降至 `3.57 MB`（大场景省 61% 内存），高密 6 cm 10 Hz 全线跑进 `5 ms` 以内且零精度损失；剩余主瓶颈已清晰定性为 27 邻域 `slots_` 开放寻址表的随机哈希探查。默认 VGICP 路径验证 `LEGACY_COMPAT_EXACT_MATCH`。

---

## Phase 10：`4×4×4` 稠密体素块哈希（`VoxelBlockMap` + 64-bit 占用位图）实板闭环（2026-12-30 完成）

- **架构设计（高内聚、低耦合接口封装）**：保持上层点面配准、RVV 1.0 归约与 18 维 ES-IEKF 一行不改，仅在地图空间索引模块内部将单格哈希表替换为 **`4×4×4` 稠密体素块哈希（`VoxelBlockMap`）**——每块 64 个 44 B 体素 + `uint64_t occ_mask` 占用位图，将 27 邻域查询从 27 次随机哈希降至 1–8 次（平均 `~2.4` 次），结合 RVA23 `zbb` 硬件 `ctz` 单指令解码非空体素，并将哈希索引表缩减 ~16× 常驻 K3 X100 的 4 MB L2 Cache。
- **K3 真机 `perf stat` 与 5 组 A/B 实测（8 核 X100，RVA23 + RVV 1.0）**：
  - `live_10s` HP-10Hz：`branch-misses` **`30.28M → 17.91M`（-40.8%）**，`L1-dcache-load-misses` **`37.94M → 25.40M`（-33.1%）**，`cycles` `-12.1%`，`IPC` `0.47 → 0.50`。
  - **`live_10s` HP-10Hz（6 cm，81,211 vox）**：P50 **`4.25 ms` / P99 `6.97 ms`**，总耗时 **`429.3 ms`（23.3× 实时）**，`O4` `210.9 → 160.1 ms`（-24.1%），精度 **`1.301 mm`（0 误差）**。
  - **`live_10s` IEKF-10Hz（6 cm，81,215 vox）**：P50 **`4.39 ms` / P99 `7.94 ms`**，总耗时 **`452.8 ms`（22.1× 实时）**，`O4` `232.2 → 181.8 ms`（-21.7%），精度 **`1.338 mm`（0 误差）**。
  - **`live_10s` HP-5Hz / IEKF-5Hz**：P50 分别降至 **`7.67 ms`** / **`7.94 ms`**（**25.3× / 24.7× 实时**），精度 **`0.558 mm` / `0.566 mm`（0 误差）**。
  - **`calib_25s` 动态 IEKF-10Hz（250 帧三轴）**：P50 **`1.44 ms` / P99 `2.47 ms`**（P99 直降 43%！），总耗时 **`364.4 ms`（68.6× 实时）**，收敛率 **`236/247 (95.5%)`（0 误差）**。
- **兼容性**：默认 VGICP 路径验证 `LEGACY_COMPAT_EXACT_MATCH`，正式二进制已部署至 K3 `/root/k3-skylandx/bin/vgicp_probe`。

---

## Phase 11：开源工程模块化重构（`include/k3_lio/` + `CMakeLists.txt` + 独立 RVV 算子单测，2026-12-30 完成）

- **高内聚、低耦合 Header-Only 拆分**：将 `src/vgicp_probe.cpp`（从 5,021 行瘦身至 3,267 行，减少 1,754 行）的核心组件抽离为 5 个零外部依赖的 C++17 模块（`namespace k3_lio`），可被任意 RISC-V / x86 项目直接 `#include` 复用：
  - `include/k3_lio/math_types.hpp`（几何原语、Lie 群旋转、无三角函数 3×3 Jacobi）
  - `include/k3_lio/zihintpause_pool.hpp`（RISC-V `Zihintpause` `0.83 µs` 混合自旋屏障线程池）
  - `include/k3_lio/voxel_block_map.hpp`（`4×4×4` 稠密体素块哈希 + 64-bit 占用位图 + 44 B 对称存储）
  - `include/k3_lio/rvv_p2p_kernels.hpp`（SoA + RVV 1.0 零寄存器溢出点面残差 / Geman-McClure / 秩 1 Hessian 归约与批量变换）
  - `include/k3_lio/es_iekf.hpp`（零 Eigen 依赖 18 维 Error-State IEKF）
- **新增标准 `CMakeLists.txt` 与独立算子等价测试/微基准（`tools/rvv_kernel_bench.cpp`）**，K3 真机实测结果：
  - `accumulate_p2p_chunk`（4,096 对已匹配点，单核 X100）：标量 **`699.72 µs`** → RVV 1.0 **`152.37 µs`**（**纯算子加速 `4.59×`**，相对误差 **`1.41e-15`**）
  - `transform_chunk_soa`（4,096 点）：`max_err = 5.33e-15`（GCC 15 `-O3 -march=rv64gcv` 对 `__restrict__` SoA 标量循环已自动向量化至 `15.18 µs` vs 手写 `e64m2` `17.46 µs`）
  - `VoxelBlockMap` 27 邻域精确性单测（3,885 体素 / 1,174 块，500 次随机查询）：与 `std::unordered_map` 真值 **100% 一致**。
- **模块化回归验收**：`MOD_HP10` P50 = `4.25 ms`（`1.301 mm`）、`MOD_CALIB` P50 = `1.42 ms`（`290.429 mm`）、默认 VGICP 路径 `LEGACY_COMPAT_EXACT_MATCH`，性能与精度零回退。

---

## Phase 12：开机静止重力对齐（Gravity Alignment）、零速更新（ZUPT）与可复现数据打包校验（2026-12-31 完成）

吸收四足机器人实战与开源社区可复现工程规范，独立实现三项增强能力：
1. **开机静止重力对齐（`--align-gravity`，[include/k3_lio/es_iekf.hpp](include/k3_lio/es_iekf.hpp)）**：
   - 在静止初始化窗口内通过最小弧旋转将机体测量比力向量 `u_body` 对齐至世界坐标系 `+Z`（仅修正 Roll/Pitch，保持 Yaw = 0），使斜坡开机时建图墙面严格竖直、地面严格水平。
2. **零速检测与卡尔曼约束（`--zupt`，[include/k3_lio/es_iekf.hpp](include/k3_lio/es_iekf.hpp)）**：
   - 在 200 Hz IMU 传播窗口内联合检测去偏角速度与加速度模长偏差，静止时施加 3×3 解析求逆速度观测更新（$z = v = 0$），有效抑制待机积分漂移，动态运动零误触发。
3. **可复现公开数据包与 `SHA256SUMS.txt` 校验脚本（[scripts/k3-repro-bundle.ps1](scripts/k3-repro-bundle.ps1)）**：
   - 支持 `-Action pack` 一键从 K3 拉取实采数据集打包并生成 `SHA256SUMS.txt` 供 GitHub Release 发布，支持 `-Action verify` 一键哈希校验。
4. **K3 真机全量实测验收（8 核 X100，RVA23 + RVV 1.0）**：
   - **5/5 独立单测全 PASS**（`rvv_kernel_bench`）：`accumulate_p2p_chunk`（4,096 对）纯算子加速 **`4.85×`**（`706.30 → 145.57 µs`），25° 倾斜重力对齐 `up_err = 8.78e-16`，ZUPT 静止 5/5 触发、动态 0 误触；
   - **`calib_25s` 25 秒手持动态三轴（`--lio-iekf --align-gravity --zupt`）**：帧收敛率从 `236/247 (95.5%)` 跃升至 **`243/247 (98.4%)`**，总迭代从 `1,103 → 1,022`（-7.3%），地图体素从 `6,099 → 5,990`（更紧致），P50 = **`1.50 ms`**；
   - **`live_10s` 10 秒静态 6 cm（`--lio-iekf --align-gravity --zupt`）**：自动校正出 `3.70°` 摆放倾角，末帧位移 `1.338 → 1.300 mm`，收敛率 `93/97 → 94/97`，P50 = **`4.49 ms`**；
   - **公开可复现包**：已在本地 `artifacts/repro_bundle/` 打包并校验通过 `skylandx_c01_static_10s.zip`、`skylandx_c01_handheld_25s.zip` 及 `SHA256SUMS.txt`；正式二进制已部署至 K3 `/root/k3-skylandx/bin/vgicp_probe`。




---

## Phase 3.5：基于 `riscv64-g++ + llvm-mca (spacemit-x100)` 的微架构级别名与访存治理（2026-12-30）

结合 `llvm-mca` 对 `spacemit-x100`（访存发射队列 `SMTX100_LSQ` 仅 4 项）与 `xiangshan-nanhu`（16 项 LD/ST 队列）的汇编级对照诊断，直接在 [src/vgicp_probe.cpp](src/vgicp_probe.cpp) 落地三项微架构定向优化：

1. **O3 `aggregate_candidates` 去别名 + 跳过冗余拷贝/排序**：
   - 当 `candidates.count <= neighbors`（高精度 15 邻域模式下的绝大多数墙面体素）时，**零拷贝（省 440 B）、零 `std::partial_sort`**，直接遍历原始数组，消除大量不可预测分支。
   - 将 `mean` 与 6 个协方差分量全部提到局部标量寄存器 + `__restrict__`，消除 GCC 因指针别名每轮生成的 16 条冗余 `fld/fsd`（`llvm-mca` 预测 `X100` 核内加速 **2.96×**，LSQ 卡停 `78.5% → 12.4%`）。
2. **O6 `accumulate_hessian` 标量版去别名**：
   - 累加器提到局部 `local_h / local_g` + `__restrict__` + 提取 `cjl = coefficient * j_row[left]`，消除 6× 重复 `fld + fmul.d`（`llvm-mca` 预测 `X100` 加速 **1.96×**、`A100` 加速 **5.04×**）。
3. **O9 `integrate_map` 消除每体素重复算旋转矩阵 + 对称协方差寄存器化**：
   - `rotation_matrix(pose.rotation)` 提到循环外每帧只算 1 次（原每帧重算 ~11,500 次）；协方差更新只算上三角 6 元并用乘法 `* inv_w` 替代 9 次除法，彻底解除 `target->covariance` 指针别名。

- **K3 真机实测闭环（2026-12-30，`live_10s`，X100 8 线程 RV64GCV）**：

| 模式 | 帧耗时 P50 | 帧耗时 P99 | 10 秒总计算 | 匹配阶段 M | O9 建图 | 末帧位移 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| HP-5Hz Phase 3 | 21.11 ms | 22.42 ms | 1,038.9 ms | 320 ms | 228 ms | 0.558 mm |
| **HP-5Hz Phase 3.5** | **18.79 ms** | **20.43 ms** | **927.7 ms** | **286 ms** | **140 ms（1.63×）** | **0.558 mm** |
| HP-10Hz Phase 3 | 11.21 ms | 12.38 ms | 1,112.7 ms | 383 ms | 240 ms | 1.004 mm |
| **HP-10Hz Phase 3.5** | **9.75 ms** | **10.95 ms** | **966.5 ms** | **348 ms** | **139 ms（1.73×）** | **1.004 mm** |
| Legacy 8T 原基线（25 cm） | 13.56 ms | 21.76 ms | 1,406.7 ms | 689 ms | 102 ms | 9.341 mm |
| **Legacy 8T Phase 3.5** | **10.59 ms** | **17.48 ms** | **1,107.3 ms** | **534 ms** | **62 ms（1.65×）** | **9.341 mm** |

- **里程碑突破**：10 Hz 6 cm 高精度建图（81,240 体素）在 K3 上**首次跑进 10 ms 以内（P50 = 9.75 ms / P99 = 10.95 ms）**，10 秒数据仅用 `966.5 ms` 完成计算（**>10× 实时**），精度零回退。
- **原生 `--live-udp --handheld` 实板联调**：直收 SkylandX C01 实时 UDP 跑通，单帧耗时 **P50 = 6.58 ms / P99 = 7.54 ms**；并现场捕获修复了结束瞬间残缺尾帧（仅 4 ms）导致位姿跳变的边界 Bug（补齐 `min_frame_fill` 守卫）。



## Phase 13 — Sensor-Agnostic LiDAR Adapter Interface (`mid360` / `skylandx_c01` / `generic`) & Bilingual README

- **Motivation**: Decouple live UDP ingestion in `src/vgicp_probe.cpp` from SkylandX C01 specifics so the K3 engine directly supports **Livox Mid-360** (64-bit timestamps, Cartesian High/Low packets), **SkylandX C01 / RoboLidar V65** (32-bit unwrapped timestamps), and arbitrary 3D LiDARs via a zero-dependency `K3LI` binary UDP protocol.
- **Changes**:
  - Added header-only `include/k3_lio/lidar_source.hpp` defining `GenericPoint`, `GenericImu`, `ILidarPacketDecoder`, `LivoxCompatibleUdpDecoder`, and `GenericBinaryUdpDecoder` (zero external SDK headers required for UDP decode).
  - Wired `--lidar <skylandx_c01|mid360|generic>`, `--point-port`, and `--imu-port` into `src/vgicp_probe.cpp` (`run_live_udp`) with stack-allocated decode buffers (zero heap allocations on hot path).
  - Added `test_lidar_source_adapters()` to `tools/rvv_kernel_bench.cpp` (CTest suite now covers 6/6 unit tests).
  - Added bilingual GitHub documentation: `README.md` (English) and `README.zh-CN.md` (简体中文) with top-of-page language switcher.
- **K3 Real-Board Verification**:
  - `rvv_kernel_bench`: **6/6 PASS** (`Generic LiDAR Adapters: skylandx_c01=ok mid360=ok generic=ok`; `accumulate_p2p_chunk` `4.84×`, `rel_err=1.41e-15`).
  - Live SkylandX C01 UDP (`--live-udp 192.168.100.150 --lidar skylandx_c01 --seconds 3 --high-precision --threads 8`): 15 frames, 5,614 voxels, 0 skipped frames, compute P50 = **`1.82 ms`**.

## Phase 14 & 15 — Backward-to-End SE(3) Deskew, Near/Far Voxelization, and SE(3) Lie-Manifold Loop Closure Back-End

- **Phase 14 (Front-End Precision)**:
  - Added header-only `include/k3_lio/deskew_se3.hpp` implementing exact FAST-LIO2 rigid-body SE(3) backward-propagation point-cloud undistortion (with lever-arm extrinsic helper `extrinsic_from_imu_in_lidar()`).
  - Added packet-level per-point timestamp interpolation in `include/k3_lio/lidar_source.hpp`, `--deskew-se3`, `--near-range`, `--near-leaf` in `src/vgicp_probe.cpp`, and sensor profile configs `config/skylandx_c01.json` and `config/mid360.json`.
  - **Key Real-Board Finding**: Forward deskew to `frame.start_ns` induced a classic phase-lag velocity oscillation (`conv` dropped to `75.6%`). Switching to textbook FAST-LIO2 backward deskew to `frame.end_ns` eliminated the oscillation and pushed `calib_25s` dynamic convergence to **`98.8%` (247/250)** (`iters 1022 → 974`, `vox 5990 → 5929`, P50 `1.53 ms`), while dropping 10 s 6 cm static drift to **`0.86 mm`** (`1.34 → 0.86 mm`).
- **Phase 15 (SE(3) Pose-Graph & Loop-Closure Back-End)**:
  - Added header-only `include/k3_lio/pose_graph_se3.hpp`: exact 3D `SE(3)` Levenberg-Marquardt nonlinear pose-graph optimizer with analytical 6×6 Lie-algebra Jacobians (`so3_log`, `so3_right_jacobian_inv`), Huber robust kernel on loop edges, and exact Cholesky solver (zero ROS / GTSAM / Eigen).
  - Added header-only `include/k3_lio/loop_closure.hpp`: keyframe manager, spatial/temporal candidate search, `VoxelBlockMap` local submap assembly, Point-to-Plane Gauss-Newton ICP geometric verification (strict inlier-ratio and RMS gates), wired into `src/vgicp_probe.cpp` via `--loop-closure`.
- **K3 Real-Board Verification (`rvv_kernel_bench` — 9/9 ALL PASSED)**:
  - `accumulate_p2p_chunk` (4,096 pairs): **`4.77×`** (`702.74 → 147.41 µs`, `rel_err=1.41e-15`).
  - `SE(3) Deskew + 6.2cm Lever Arm`: `exact_err=5.48e-15 m` (wrong sign `16.6 mm`, rotation-only `331.3 mm`).
  - `SE(3) Pose Graph (60m 3D multi-floor loop)`: `jac_err=3.19e-10`, **`822.8 mm → 0.000 mm`** in 7 LM iterations (**`142.21 ms`** on single K3 X100 core).
  - `End-to-End Loop Closure (Scan-to-Submap ICP + SE(3) PGO)`: **`91.4 mm → 3.86 mm`** (`inliers=69%`, `rms=3.37 mm`).

## Phase 16 — Production Hardening: Async Loop-Closure Thread, Global Map Rebuild, Centripetal Lever-Arm Compensation & Live UDP ES-IEKF

- **Closed All 4 Architectural Gaps**:
  1. **Live UDP Full-Stack Parity**: Wired `ImuCalibration`, live `imu_samples` ingestion, lazy `LioIekf` initialization, and per-point `offset_ns` into `run_live_udp()` so live UDP runs the exact same 18-DoF ES-IEKF + backward SE(3) deskew pipeline as offline replay.
  2. **Centripetal Lever-Arm Compensation**: Subtracted $\omega \times (\omega \times t_{LI})$ in `LioIekf::propagate()` and `propagate_imu_trajectory_se3()` to remove IMU centripetal acceleration bias at the LiDAR optical center without shifting the ICP frame.
  3. **Global Trajectory Refresh & Map Rebuild**: Added `LoopClosureManager::correct_frame_pose()` (SE(3) SLERP/linear interpolation between bracketing keyframes) and `rebuild_block_map()`, invoked automatically on completion (`finalize_loop_closure()`).
  4. **Asynchronous Background Loop-Closure Thread**: Added `AsyncLoopClosureWorker` (`include/k3_lio/loop_closure.hpp`) so front-end 10 Hz LIO enqueues keyframes in `~1 µs` with zero blocking during SE(3) pose-graph optimization.
- **K3 Real-Board Verification (`10/10 ALL PASSED`)**:
  - `Centripetal Lever Arm & Async Loop Rebuild`: `cent_err=6.53e-13 mm` (uncompensated `14.8 mm`), `async_enq=5.2 us` (5 keyframes), `rebuilt_vox=10`.
  - `calib_25s` (`skylandx_c01.json` 6.2 cm lever arm + `--deskew-se3 --loop-closure`): **`98.8%` (247/250)**, `iters=981`, `vox=5929`, compute P50 = **`0.87 ms`** (total `1.63 ms`).
  - Live powered-on SkylandX C01 UDP (`--live-udp 192.168.100.150 --lidar skylandx_c01 --calib skylandx_c01.json --high-precision --frame-ms 100 --lio-iekf --align-gravity --zupt --deskew-se3 --loop-closure --seconds 5`): 50 frames, 6,541 voxels, compute P50 = **`1.50 ms`** (total `6.66 ms`), 5 s drift **`1.57 mm`**.

## Phase 17 — Native RISC-V ROS 2 Jazzy Wrapper (`ros2/k3_lio_ros2/`) Verified on K3

- **Architecture**: Added an optional thin ROS 2 (`ament_cmake`, Humble/Jazzy) node wrapper under `ros2/k3_lio_ros2/` (`package.xml`, `CMakeLists.txt`, `src/k3_lio_node.cpp`, `scripts/replay_bin_to_ros2.py`) directly wrapping the zero-dependency C++17 `include/k3_lio/` core (zero Eigen, zero PCL).
  - Subscribes: `/skylandx/lidar` (`sensor_msgs/msg/PointCloud2`), `/skylandx/imu` (`sensor_msgs/msg/Imu`).
  - Publishes: `/k3_lio/odom` (`nav_msgs/msg/Odometry`), `/k3_lio/cloud_registered` (`sensor_msgs/msg/PointCloud2`), `/tf` (`odom -> base_link`).
- **K3 Real-Board ROS 2 Jazzy Verification** (SpacemiT K3 Bianbu 4.0.8, native `ros-jazzy-rclcpp 28.1.18`, FastRTPS DDS, `live_10s` 50 frames @ 10 Hz, 6 cm map leaf, 8× X100 cores):
  - **Core LIO compute**: **`5.10–5.57 ms`** (steady state, 3 iters/frame, 62,131 map voxels).
  - **ROS 2 DDS I/O & serialization overhead**: **`3.35–3.47 ms`** per frame.
  - **End-to-end total latency**: **`8.51–8.95 ms`** (**11.2× real-time** at 10 Hz).
  - **Accuracy**: `ros2 topic echo /k3_lio/odom` at `t=4.06 s` measured `(0.57, 0.44, -0.18) mm` (**`0.74 mm`** 3D drift).
  - **Memory**: **`67.0 MB`** RSS (`68,620 KB`, `0.42%` of 16 GB RAM; +34 MB from FastRTPS/DDS runtime vs 33.2 MB standalone).
- **Phase 17b (Bare-Metal Hardening of `k3_lio_ros2`)**:
  - Replaced single-threaded voxelization and per-frame heap allocations in `ros2/k3_lio_ros2/src/k3_lio_node.cpp` with our bare-metal **8-core lock-free spatial-slab parallel voxelizer**, zero-malloc pre-allocated scratch buffers, lazy `PointCloud2` publishing, and optional `input_mode:=udp` direct-UDP ingest.
  - **K3 Real-Board Result (`live_10s`, 6 cm, 62k voxels, ROS 2 Jazzy FastRTPS)**:
    - True ROS 2 middleware overhead dropped to **`0.23 ms`** (`0.12 ms` decode + `0.11 ms` Odometry/TF publish; `0.38 ms` with full 6,000-point `PointCloud2` publish).
    - End-to-end latency dropped **`8.79 ms → 6.00 ms`** (`6.04 ms` with always-publish cloud; **16.7× real-time**).
    - RSS memory dropped **`67.0 MB → 57.2 MB`** (`58,604 KB`, `0.36%` of K3's 16 GB RAM).


---

## Phase 18: SpacemiT K1 (MUSE Pi Pro / X60) Porting, Micro-Characterization & Optimization
- **Hardware**: SpacemiT K1 MUSE Pi Pro (`8× X60` in-order dual-issue @ `1.60 GHz`, `32 KB` L1D, `512 KB` L2 per 4-core cluster, `8 GB` RAM, Bianbu 2.3.5, Linux `6.6.63`, `g++ 13.2.0`, `CMake 3.28.3`).
- **Dual-Target Build System (`CMakeLists.txt` & `ros2/k3_lio_ros2/CMakeLists.txt`)**:
  - Added `-DK3_TARGET=auto|k3|k1|generic` auto-detecting `/proc/cpuinfo` (`zfa` → K3 `-march=rv64gcv_zba_zbb_zbc_zbs_zfa_zicond`, `zba` → K1 `-march=rv64gcv_zba_zbb_zbc_zbs_zicond`). K3 golden baseline tagged `v1.0-k3-verified` (`6f4a7b8`).
- **K1 X60 Real-Silicon Micro-Characterization (`docs/K1_VS_K3_UARCH.md`)**:
  - L1D (`4–32 KB`): `2.51 ns` (`4.0 cyc`); L2 (`48–256 KB`): `14.0–25.1 ns`; **L2 cliff at `512 KB` (`147.6 ns`)**; DDR (`1–32 MB`): **`210–255 ns`**.
  - Dual-cluster DDR read bandwidth: `8.42 GB/s` (vs K3 `16.95 GB/s`).
  - `8T` barrier: `futex` `46.72 µs` → `Zihintpause` spin **`0.89 µs`** (**`52.5×` faster**).
  - RVV 1.0 (`VLEN=256`): `e64m2 vfmacc.vv` = `12.76 GFLOP/s`, `e32m1 vfmacc.vv` = `20.43 GFLOP/s`.
- **10/10 Unit Tests (`rvv_kernel_bench`) on K1**:
  - All 10 tests PASS (`transform_chunk_soa` `2.03×`, `accumulate_p2p_chunk` `2.28×`, `rel_err=1.41e-15`, 60 m SE(3) loop `822.8 mm → 0.000 mm` in `387.8 ms`).
- **K1 Hardware-Driven Optimizations (Zero Regression on K3)**:
  1. `fast_floor_i32()` in `include/k3_lio/math_types.hpp` eliminates hot-loop `floor@plt` `libm` calls on K1 (preserving `Zfa` `std::floor` on K3).
  2. `integrate_map_block_parallel()` in `src/vgicp_probe.cpp` + `VoxelBlockMap::find_block_index()` parallelizes `O9` map updates lock-free across 8 `(bkey.x & 7)` spatial slabs with bit-exact merge order.
- **K1 Real-Board A/B Results (`SkylandX C01` datasets, 8T X60)**:
  - `live_10s` 10 Hz 6 cm (`80,971` voxels): Compute P50 **`11.99 ms → 8.48 ms`** (P95 `9.39 ms`, **`11.8×` RT**), `O9` **`3.91 ms → 0.97 ms`** (**`4.03×`**), `O4` `5.51 ms → 4.82 ms`, 10 s drift **`0.87 mm`** (identical to K3 `0.86 mm`), Max RSS **`33.0 MB`**.
  - `live_10s` 5 Hz 6 cm (`80,983` voxels): Compute P50 **`20.77 ms → 14.66 ms`** (**`13.6×` RT**), `O9` **`6.92 ms → 1.75 ms`** (**`3.95×`**), drift **`0.62 mm`**, Max RSS **`38.6 MB`**.
  - `calib_25s` 10 Hz 8 cm (250 handheld frames): Compute P50 **`2.86 ms → 2.43 ms`** (**`41.2×` RT**), Max RSS **`10.3 MB`**.
  - **Live Real-Sensor UDP (`SkylandX C01`, `192.168.100.200 → 192.168.100.150:56301/56401`, 10 s, 100 frames, 6 cm 10 Hz ES-IEKF + SE(3) deskew + ZUPT)**: Compute P50 **`4.47 ms`** (P95 `5.06 ms`, `O1=1.29 ms`, `O4=2.45 ms`, `O9=0.39 ms`, **`22.4×` RT**), `0` dropped frames (`10.04 s` wall), 10 s drift **`3.63 mm`**, Max RSS **`9.7 MB`** (`9,928 KB`). Note: on K1 `k1x_emac`, `ip link set end0 allmulticast on` ensures initial multicast discovery/stream reception before ARP completes.

## Phase 18 — Sub-Millimeter Standstill Stability, Strict Plane Filtering & Two-Stage Coarse-to-Fine Loop Closure

- **Changes**:
  - **Strict Plane Thickness Filter** (`include/k3_lio/math_types.hpp`): added `max_plane_rms = 0.055 m` in `extract_plane_normal()` to reject thick corner/edge pseudo-planes.
  - **Standstill ZUPT Zero-Displacement Lock & Map-Freeze** (`include/k3_lio/es_iekf.hpp`, `src/vgicp_probe.cpp`): when IMU confirms physical standstill (`is_stationary()`), hold pose anchor with a standstill zero-motion prior inside `add_prior_to_system()` (keeping `P_` algebraically consistent in `finish_update()`) and freeze redundant static map integration after 30 frames.
  - **Two-Stage Coarse-to-Fine Loop-Closure ICP** (`include/k3_lio/loop_closure.hpp`): upgraded `verify_loop_icp()` to run `0.20 m` coarse alignment followed by `0.08 m` fine refinement.
- **K3 Real-Board Verification (`10/10 ALL PASSED`)**:
  - `live_10s` (6 cm, 10 Hz ES-IEKF + SE(3) + ZUPT + loop closure): horizontal scatter **`rms_xy = 0.864 mm`**, P50 dropped **`4.63 → 3.55 ms`** (**28.2× real-time**), crisp `60,875` map voxels.
  - `calib_25s` (25 s handheld 3-axis): **`98.0%` (245/250)**, total iterations dropped `981 → 924`, P50 **`1.52 ms`**.
