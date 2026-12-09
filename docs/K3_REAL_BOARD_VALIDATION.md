# K3 实板验证准备与准入表

日期：2026-12-09

## 目标

本阶段不是继续在 x86/QEMU 上猜测性能，而是用真实 K3 回答四个问题：

1. 板卡、时钟、温度、存储和内核状态是否可信；
2. X100、A100、RVV、PowerVR OpenCL 和 ONNX/IME 的实际可用边界；
3. 同一份数据能否在 K3 上重复生成逐字节一致的结果；
4. 当前实现是否满足 10 Hz 预算和长时间运行的稳定性要求。

## 上板前检查

- K3 电源规格和散热器固定正常，不通过 USB 口反向供电；
- OTG、串口和网线接口明确，网口不被 Mid-360 与运维链路抢占；
- 记录板卡序列号、系统镜像版本和系统镜像备份位置；
- 准备 `static_room` 和后续 `motion_hall` 数据集；
- 准备 Mid-360 的 IP、固件、SN 和时间同步配置；
- 若接相机，先记录相机型号、固件、分辨率、像素格式和 IMU 时钟来源；
- 板上至少保留 10 GiB 可用空间，避免数据写盘干扰实时性。

## 一键准备

Windows 主机连接 K3 的 OTG ADB 后：

```powershell
.\scripts\k3-validate.ps1 -Mode quick
```

完整 600 帧回归：

```powershell
.\scripts\k3-validate.ps1 -Mode full
```

只做工具链和硬件探针，不推送大数据集：

```powershell
.\scripts\k3-validate.ps1 -Mode quick -SkipDataset
```

30 分钟压力测试：

```powershell
.\scripts\k3-validate.ps1 -Mode stress
```

结果会同时保存在 `F:\codex-tmp\k3-real-validation\<时间戳>`，包括控制台日志、
板端平台信息、HMP 拓扑、RVV/OpenCL 结果、时钟/温度快照、VGICP summary 和哈希。

## Gate A：平台身份与健康

必须确认：

- `uname -m` 为 `riscv64`；
- 16 个 CPU 均在线；
- CPU0–7 为 X100，CPU8–15 为 A100；
- 普通线程 `Cpus_allowed_list=0-7`；
- `/proc/set_ai_thread` 可用；
- 根分区可用空间足够；
- RTC/NTP 状态已记录，时间错误不能被忽略；
- 网卡硬件时间戳能力、PTP 设备、PPS 设备、`ptp4l`/`phc2sys`/`chronyc`
  状态已采集；
- 当前 CoM260 的 `end1` 已有 `ptp4l`/`phc2sys`/`pmc`，但 PHC
  `pps_available=0`，没有 `/dev/pps*`；
- `sensor-clock-contract-v1` 中的同步源、时钟域和校准版本不是 `UNSET`；
- 温度、风扇、cpufreq 快照保存在结果目录。

失败条件：CPU 缺失、AI 注册失败、温度持续异常、内核日志出现 MMC/NVMe/网络
错误，或系统在空载下已经降频。

## Gate B：执行域和向量能力

必须确认：

- `taskset -c 8` 在未注册时必须失败，避免跨 X100/A100 误调度；
- 线程写 `0` 到 `/proc/set_ai_thread` 后进入 CPU8–15；
- X100 `vlenb=32`，A100 `vlenb=128`；
- 子线程继承与混合同步模式两种 HMP 拓扑均记录；
- RVV 冒烟测试在 X100 和 A100 均执行，或明确记录不支持项；
- X100/A100 的 FP32、FP64 和 memcpy 数据写入结果目录。

失败条件：线程静默运行在错误执行域、输出数值错误、RVV 发生 SIGILL 且未记录
回退路径。

## Gate C：GPU、ONNX、IME

按条件推进：

1. PowerVR OpenCL 设备枚举和计算探针；
2. 查找 `libonnxruntime.so*`、SpacemiT EP、头文件和 `/dev/ai_dma`；
3. 只有在 C API 和头文件匹配时，才运行最小 ONNX 模型；
4. 只有在最小 IME 点积/矩阵探针验证后，才启用 IME 相关实验；
5. 任何 NPU/IME 路径必须保留 CPU 标量回退。

当前已知限制：

- A100 是受 HMP 管理的执行域，不等于普通 Linux 核；
- `/dev/ai_dma` 存在不等于 ONNX Runtime Provider 可用；
- 60 TOPS 是硬件上限，不是当前软件栈的可兑现吞吐。

## Gate D：VGICP 正确性和性能

使用同一份 `livox-record-v1` 数据：

```text
points.bin
imu.bin
```

快速模式验收：

- 60 帧在 `threads=1/4/8` 下全部运行；
- `trajectory.csv`、`iterations.csv`、`map.pcd` 在三组运行中逐字节一致；
- summary 记录 CPU class、亲和 mask、VLEN、线程数和 P50/P95/P99；
- 8 线程结果不低于当前 K3 参考基线；

完整模式验收：

- 600 帧使用 4/8 线程运行；
- 轨迹、迭代和地图哈希一致；
- 帧 P95 ≤ 90 ms，P99 ≤ 100 ms；
- 记录 wall time、平均帧时、温度、频率和 RSS。

当前参考值：

| 项目 | 结果 |
| --- | ---: |
| 600 帧 wall time | 11.106 s |
| 平均帧时 | 18.51 ms |
| 帧 P95 | 20.41 ms |
| 帧 P99 | 22.98 ms |

参考值来自 `static_room`。运动场景必须重新建立基线，不能把静止场景性能当成
轨迹精度证明。

## Gate E：传感器实流

Livox Mid-360：

- 点包率、IMU 频率、最大接收间隔和丢包率；
- 硬件时间戳是否启用；
- 20 秒实流，再扩展到 60 秒；
- 边采集边处理和异步落盘；
- 不允许回调被 SD 卡写入阻塞。

相机：

- 左右目时间差小于 1 ms；
- 曝光时间戳、IMU 时间戳和主机时钟的映射明确；
- DMA-BUF 生命周期无泄漏；
- CameraInfo 与 Kalibr 标定一致。

## Gate F：长稳和并发

至少 30 分钟：

- 8 个 X100 worker 持续运行 VGICP；
- 同时进行相机采集/推理或 LAS2；
- 记录 P50/P95/P99/max、RSS、缺页、温度和频率；
- 观察是否降频、丢帧、队列积压或进程重启；
- 结束前后重新检查设备节点和哈希。

失败条件：热降频导致 P99 超预算、内存持续增长、任务队列无界增长、地图哈希
漂移、传感器断流不恢复，或 K3 故障时运控失去独立安全能力。

当前 `-Mode stress` 负责板端基础 CPU 负载和温度/频率采样；相机/LAS2 属于硬件
相关负载，待相机型号和 Runtime 确认后作为独立并发进程加入，不能用单纯 CPU
占满替代真实的 MPP、DMA-BUF 和加速器争用测试。

## Gate G：传感时间链冻结

在采集运动数据前必须冻结一个 `sensor-clock-contract-v1`：

- 明确 LiDAR、IMU 和相机各自的源时间字段；
- 明确 `body_from_sensor` 而不是混用正反变换；
- 记录时延符号和单位；
- 记录同步源、最大允许误差和失效策略；
- 保存所有标定文件的 SHA-256；
- 将契约文件与原始数据一起归档。

模板位于 `config/sensor_clock_contract.example.json`。任何字段仍为 `UNSET` 时，
只能做链路检查，不能把运动数据标记为“已同步”或用于精度结论。

## 结果归档

每次验证都要保留：

```text
console.log
platform.txt
before.txt / after.txt
step-status.tsv
summary.txt
vgicp-hashes.txt
vgicp/*/summary.json
vgicp/*/trajectory.csv
vgicp/*/iterations.csv
vgicp/*/map.pcd
```

报告先写入 `reports/`，不把原始数据集、PCAP、模型和编译产物提交到仓库。
