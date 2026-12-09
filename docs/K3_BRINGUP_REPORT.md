# SpacemiT K3 CoM260 IFX 开箱与平台准入报告

检测日期：2026-12-02，实板复测：2026-12-09

## 连接方式

K3 通过 OTG 暴露 Linux ADB 接口：

```text
Windows PID: 361C:0008
ADB serial: <K3_ADB_SERIAL>
```

ADB shell 权限为 `uid=0(root)`。`adb shell` 进入的是 Linux shell，不是 Android。

## 平台

| 项目 | 实测 |
| --- | --- |
| 板卡 | SpacemiT K3 CoM260 IFX |
| 系统 | Bianbu 4.0.8 `resolute` |
| 内核 | Linux 6.18.3-generic |
| 架构 | riscv64 |
| CPU 枚举 | 16 CPUs；系统报告 A100 和 X100 两类核心 |
| 内存 | 15.6 GiB |
| 系统盘 | `/dev/sda3`，117 GiB |
| 根分区 | 117 GiB，约 105 GiB 可用 |
| 当前温度 | 37–41°C |
| 风扇 | 82 RPM 起步，约 2,290 RPM 工作 |
| 电源输入 | 板端标注 9–19V，最大 5A |

内核 ISA 包含：

```text
rv64imafdcvh
zba/zbb/zbc/zbs
zve32x/zve32f/zve64x/zve64f/zve64d
zvfh/zvfhmin/zvbb/zvbc
zvfbfmin/zvfbfwma
zvkb/zvkg/zvkned/zvknhb/zvksed/zvksh
```

这说明 K3 不仅支持基础 RVV，还包含向量 BF16/FP16、位操作和部分向量密码能力。

## 原生执行验证

使用 K3 自带 GCC 15.2 原生编译 `platform_probe.cpp`：

```text
RVV execution: PASS
```

平台微基准：

| 指标 | K3 | K1 | K3 / K1 |
| --- | ---: | ---: | ---: |
| 顺序内存带宽 | 5.227 GiB/s | 4.496 GiB/s | 1.16× |
| 依赖随机访问 | 266.17 Mops/s | 159.54 Mops/s | 1.67× |
| 点云代理 | 1,050.8 FPS | 155.0 FPS | 6.78× |

与桌面 x86 参考值相比，K3 的点云代理约 24.7%，随机访问约 42.0%，
顺序内存带宽约 13.5%。该微基准仍不代表 VGICP 实际性能。

## 网络

| 接口 | 硬件 | 状态 |
| --- | --- | --- |
| `end1` | CoM260 板载以太网 | UP，MAC IEEE 1588 硬件时间戳可用 |
| `wlP4p1s0` | Realtek RTL8852BE Wi-Fi 6 | UP，DHCP 已连接 |

SSH socket 已启用并监听 `22`：

```text
ssh.socket: enabled / active
```

当前通过 OTG ADB 运维。`end1` 已建立以太网链路，并检测到 `/dev/ptp0`；
`ptp4l`、`phc2sys`、`pmc` 和 `pps-tools` 已安装。当前没有 PPS 设备，
`chrony` 因与 `systemd-timesyncd` 冲突未安装。

RTL8852BE 的 Wi-Fi 6 驱动、固件和天线链路已验证，设备已通过 DHCP 接入局域网，
Windows 到 K3 的 TCP 22 端口可达。系统时间、RTC 和 NTP 也已同步到当前日期。

## GPU / NPU

### PowerVR GPU

```text
/dev/dri/card0       SpacemiT imggpu
/dev/dri/renderD128  SpacemiT imggpu
EGL renderer         PowerVR B-Series BXM-4-64
OpenGL ES            3.2
OpenCL ICD           IMG.icd -> libPVROCL.so
```

GPU 驱动、EGL 和 OpenGL ES 已初始化。OpenCL 设备实测为
`PowerVR B-Series BXM-4-64`、OpenCL 3.0、1 个 compute unit、最大 work-group
512；1 MiB float 向量加法（kernel + `clFinish`）约 15.97 ms。该结果证明
OpenCL 计算可用，不代表不规则 VGICP 适合 GPU。

### A100 AI CPU 执行域

CPU8–15 是 A100 执行域，普通 Linux 线程默认只能运行在 X100 CPU0–7。
`taskset -c 8` 在注册前返回 `EINVAL`；线程必须在数值工作开始前写
`/proc/set_ai_thread` 注册，成功后亲和域变为 CPU8–15、`vlenb=128`。
注册不可逆。主线程保持 X100、指定 worker 自行注册到 A100 的混合模式已经实测
可用。

这一层是 A100 CPU/RVV/IME 的 HMP 围栏，不是证明 ONNX NPU provider 已经可用。
完整机制、A/B 和软件边界见
[K3_HMP_AND_VGICP_OPTIMIZATION.md](K3_HMP_AND_VGICP_OPTIMIZATION.md)。

NPU/AI DMA 相关节点：

系统存在以下硬件和驱动节点：

```text
/dev/ai_dma
/dev/aidma_list
/dev/udma
/dev/dma_msi
/sys/bus/platform/devices/soc:aidma-dev@0
driver: ai_dma_dev
compatible: ai-dma-dev
IRQ: pMSI-soc:aidma-dev@0
```

这说明 AI DMA 硬件路径已在设备树和内核中枚举。

当前尚未证明 NPU 推理可用：

- Python 3.14 没有 `onnxruntime` 模块；
- 系统只有 ONNX Runtime C/C++ runtime，没有独立测试程序；
- 未发现 SpacemiT A100 execution provider 或可直接调用的推理示例；
- 尚未加载模型并验证输出。

因此当前结论是“NPU 硬件节点存在，用户态推理待验证”，不能算已经可用。

## 工具链和软件

已安装：

- GCC / G++ 15.2
- Git
- Make
- Python 3.14

未安装：

- CMake
- Ninja
- ROS 2
- colcon

## 已发现的外设接口

- `/dev/ttyS0`, `/dev/ttyS1`
- CAN0–CAN4
- USB host/OTG
- PowerVR DRM/EGL
- VPU 和媒体框架
- 两路 Ethernet

当前没有接 USB 相机或雷达设备。

## 当前风险

1. 系统时钟为 2026-10-13，实际日期为 2026-12-02，RTC 显示 `n/a`，NTP 未同步。
2. 两个 Ethernet 和 Wi-Fi 均无载波，暂时只能通过 ADB 控制。
3. CMake/Ninja/ROS 2 未安装，原生工程构建环境还没建立。
4. NPU 硬件存在，但没有经过端到端推理验证。
5. 尚未做长时间负载、功耗、温度和降频测试。
6. 尚未备份厂商原始系统镜像。

## 下一阶段

1. 将 K3 的 `end1` 接电脑，配置固定 IP 并验证 SSH。
2. 修正系统时间并记录 RTC/NTP 状态。
3. 安装 CMake、Ninja 和基础开发依赖。
4. 在断开 OTG 后验证能否通过 Ethernet 独立运维。
5. 运行 30 分钟空闲和 CPU 负载测试，记录频率、温度和功耗。
6. 编译本项目的平台探针、Livox SDK2 和 VGICP probe。
7. 找到并验证 A100 NPU 用户态 Runtime，再运行最小 ONNX 模型。

## 已通过无网络开发验证

即使当前没有 Ethernet/Wi-Fi，OTG ADB 仍可完成文件推送、原生编译、执行和结果取回。

已把真实 `livox-record-v1` 数据集推送到 K3，并用 GCC 15.2 原生编译运行
`vgicp_probe-v1`：

- 600 个有效帧；
- wall time 30.806 s；
- 平均 51.34 ms/帧；
- 帧阶段 P95 63.71 ms、P99 74.73 ms（首版单线程）；
- 当前 8 线程、分块调度和平表 active map：wall time 11.106 s，
  帧 P95 20.41 ms、P99 22.98 ms；
- 轨迹、迭代数值和最终地图与 x86/K1 逐字节一致；
- RVV 指令冒烟测试通过；
- 首版 10 Hz 单线程预算通过。

三平台详细结果见 `reports/vgicp-probe-three-platform-static-60s.json`。
