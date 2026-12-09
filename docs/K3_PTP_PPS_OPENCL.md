# K3 PTP、PPS 与 OpenCL 环境

验证日期：2026-12-09

## 已安装

使用 Bianbu 4.0.8 `resolute` 官方包安装：

```text
linuxptp 4.4
pps-tools 1.0.2
opencl-c-headers 3.0
opencl-clhpp-headers 3.0
opencl-headers 3.0
ocl-icd-opencl-dev 2.3.4
clinfo 3.0.25
```

复现脚本：

```powershell
.\scripts\k3-install-ptp-opencl.ps1 -Serial <ADB_SERIAL>
```

脚本会从 `config/k3-tools-packages.json` 下载包、校验 SHA-256、通过 ADB 推送并在
K3 上安装。

`chrony` 未安装，因为它与当前 `systemd-timesyncd` 的 `time-daemon`
虚拟包冲突。当前阶段没有 PTP master，安装 chrony 不会产生有效时间同步。

## PTP 状态

以太网接口：`end1`

```text
/dev/ptp0
clock_name=stmmac ptp
hardware-transmit
hardware-receive
Hardware timestamp provider qualifier: Precise (IEEE 1588 quality)
```

`ptp4l -i end1 -m` 实测可以：

- 选择 `/dev/ptp0`；
- 将 `end1` 从 INITIALIZING 转入 LISTENING；
- 等待 PTP master。

当前没有 PTP master，因此尚未形成有效的偏移、漂移和 P99 同步数据。

## PPS 状态

`/dev/ptp0` 报告：

```text
pps_available=0
n_external_timestamps=0
n_programmable_pins=0
```

内核配置：

```text
CONFIG_PPS=y
# CONFIG_PPS_CLIENT_GPIO is not set
# CONFIG_PPS_GENERATOR is not set
```

因此当前没有 `/dev/pps0`。PPS 工具已经安装，但不能凭空生成 PPS 设备。
后续只有两条路径：

1. 使用板上确实可用于 PPS 的硬件输入，并在内核启用对应 PPS source；
2. 增加外部 PPS/同步硬件，并通过可用 GPIO/驱动链路接入。

在 `/dev/pps*` 出现前，不能宣称 PPS 同步完成。

## OpenCL 状态

```text
Platform: PowerVR
Device: PowerVR B-Series BXM-4-64
OpenCL: 3.0
compute units: 1
global memory: 15969.6 MiB
max work-group: 512
local memory: 4 KiB
```

`tools/opencl_probe.cpp` 的 1 MiB float 向量加法通过，kernel + `clFinish`
约 15.9 ms。

## 当前时钟状态

- 系统时间、RTC 和 NTP 已同步到当前日期；
- RTL8852BE Wi-Fi 已连接并成为默认外网路由；
- `end1` 保留内网静态地址，但不再抢占默认路由；
- `end1` 已具备硬件 PTP 能力，但没有 master 和 PPS source。

因此当前只能完成 PTP/OpenCL 工具链准入，不能完成 LiDAR-IMU-相机统一时基验收。
