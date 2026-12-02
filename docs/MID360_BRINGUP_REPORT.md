# Livox Mid-360 + RV64 实流验证报告

验证日期：2026-11-12

## 硬件与网络

| 项目 | 结果 |
| --- | --- |
| 雷达 | Livox Mid-360 |
| SN | `<MID360_SN>` |
| 雷达 IP | `<MID360_IP>` |
| 雷达 MAC | `8C:58:23:83:36:E1` |
| Windows 专用网口 | Realtek 2.5GbE，当前链路 100 Mbps |
| 主机 IP | Windows/WSL 镜像网口 `<HOST_IP>/24` |
| WSL 网络 | `networkingMode=mirrored`，见 `eth1` |

雷达没有响应 ICMP，但 ARP 可解析、控制端口可通信，点云和 IMU 数据正常。
因此不能用 ping 超时判断 Mid-360 故障。

## 执行方式

- 使用 `riscv64-linux-gnu-g++` 编译官方 Livox-SDK2；
- 生成 RV64 共享库和静态库；
- 使用 `qemu-riscv64` 用户态直接执行 RV64 驱动；
- QEMU 用户态与 WSL 共享网络命名空间，直接接收物理 Mid-360 UDP 数据；
- 雷达工作在 double echo、100k 点模式。

## 20 秒实流结果

| 指标 | 实测 |
| --- | ---: |
| 点云包 | 39,565 |
| 原始点样本 | 3,798,240 |
| 平均点样本率 | 189,912 点/秒 |
| 点云载荷 | 54,599,700 字节 |
| 平均点云载荷率 | 2.73 MB/s |
| IMU 包 | 3,796 |
| IMU 样本 | 3,796 |
| 平均 IMU 率 | 189.8 Hz |
| PCAP 文件 | 56 MB |
| PCAP UDP 包 | 43,677 |

设备配置为 double echo，因此“原始点样本”约为单回波点数语义的两倍。

## 已证明

- Windows 物理网口能够连接 Mid-360；
- 主机 IP、雷达 IP、UDP 控制端口和数据端口配置有效；
- RV64 机器码能够执行 Livox SDK2 的 socket、线程、命令协议和 CRC 路径；
- RV64 驱动能够识别 SN、接收命令 ACK、进入工作模式；
- RV64 驱动能够持续接收真实点云和 IMU；
- 点云和 IMU 数据率与设备工作模式相符；
- 可以把真实 UDP 数据录制下来作为 K3 对照数据。

## 尚未证明

- K3 X100 上的真实 CPU 占用和处理时延；
- Bianbu 的 ROS 2 Humble/PCL riscv64 包兼容性；
- `livox_ros_driver2` 在 K3 上原生编译；
- K3 板载网口在长时间和高负载下的稳定性；
- 30 分钟以上的温度、功耗、丢包和内存稳定性。

## 生成文件

| 文件 | 用途 |
| --- | --- |
| `reports/livox-sdk2-rv64-build.txt` | SDK2 RV64 编译证明 |
| `reports/mid360-rv64-live-20s.log` | RV64 实流点数与 IMU 统计 |
| `reports/mid360-live-20s.pcap` | 原始 UDP 数据，供离线复现 |

再次运行：

```powershell
.\lab.ps1 rv64-livox-live
```

