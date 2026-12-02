# Livox Mid-360 在 K3 上的兼容性结论

## 先纠正一个边界

在 F 盘 x86 `K3-Lab` 中安装 Livox SDK2 和 ROS 2 驱动，只能作为：

- 电脑端传感器 bring-up；
- ROS 2 消息链路演练；
- x86 参考性能；
- 为 K3 准备相同的源码、配置和测试流程。

它不能证明 K3/Bianbu 已经兼容，也不能把 x86 二进制复制到 K3。

不过，接入真实 Mid-360 后仍可进一步做 RISC-V 实流验证：使用
`qemu-riscv64` 执行交叉编译后的 RV64 SDK2。QEMU 用户态程序与宿主 Linux
共享网络命名空间，因此可以直接接收电脑物理网口上的真实雷达 UDP 数据。

这能够验证：

- RISC-V 机器码中的 socket、epoll、线程、CRC 和包解析路径；
- Mid-360 配置、设备发现和真实数据回调；
- 真实点云/IMU 频率、数量和时间戳；
- RV64 驱动功能是否与 x86 版本一致。

它仍然不能验证 K3 CPU 性能、Bianbu 内核、K3 网卡稳定性或 K3 上的
`livox_ros_driver2` 链接结果。

## 官方现状

Livox 官方提供：

- `Livox-SDK2`：C/C++ 网络通信 SDK，支持 Mid-360；
- `livox_ros_driver2`：ROS 1/ROS 2 驱动，官方推荐 ROS 2 Humble。

截至 2026-11-12，官方 SDK2 README 明确列出的架构只有：

- x86；
- ARM。

没有列出 riscv64，也没有公开的 “K3 已验证” 声明或 RISC-V 预编译包。

但 SDK2 的核心是 Linux socket、epoll、线程、CRC 和 C++ 数据处理，没有依赖
CUDA、NPU 或 K3 专用硬件接口，因此源码层面没有明显的架构阻塞。

## 已完成的本地证据

1. 官方 `Livox-SDK2` 源码已使用 `riscv64-linux-gnu-g++` 交叉编译通过。
2. 生成：
   - RV64 静态库；
   - RV64 共享库；
   - RV64 `livox_lidar_quick_start` 等官方样例。
3. 在完整 Debian 13 RV64 Linux 虚拟机中加载共享库并运行 quick-start。
4. 程序成功解析 `mid360_config.json`、初始化数据处理器和网络通道。
5. 因为虚拟机没有配置 `192.168.1.5` 雷达网段，程序在 socket bind 处退出。
   这是预期网络配置问题，不是非法指令或 ABI 错误。

有真实雷达并让网络进入 WSL 后，可运行：

```powershell
.\lab.ps1 rv64-livox-live
```

该命令直接执行 RV64 SDK2 quick-start，使用电脑真实网络接收 Mid-360 数据。

本机已通过该方式连接真实 Mid-360，并在 20 秒内收到：

- 39,565 个点云包；
- 3,798,240 个 double-echo 原始点样本；
- 3,796 个 IMU 包和样本；
- 平均约 189,912 点/秒、189.8 Hz IMU。

完整记录见 `docs/MID360_BRINGUP_REPORT.md`。

报告：

```text
reports/livox-sdk2-rv64-build.txt
reports/livox-sdk2-riscv64-vm-smoke.log
```

## K3 上真正需要验证的部分

### 1. 厂商 ROS 2 环境

K3 应使用 Bianbu 4.0.1 或更高版本。进迭时空官方文档说明 Bianbu 默认提供
ROS 2 Humble/Jazzy 软件源，建议使用 Humble，并且不要照搬通用 ROS 2 官方源。

安装：

```bash
sudo apt update
sudo apt install ros-dev-tools ros-humble-ros-base
sudo apt install ros-humble-pcl-ros
```

### 2. 板端编译 SDK2

不要在 x86 上生成二进制后直接复制。应在 K3 上使用 Bianbu 的 GCC/sysroot 编译：

```bash
cmake -S Livox-SDK2 -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
sudo cmake --install build
sudo ldconfig
```

### 3. 板端编译 ROS 2 驱动

```bash
mkdir -p ~/ws_livox/src
cd ~/ws_livox/src
# 放入 livox_ros_driver2 源码
cd ..
source /opt/ros/humble/setup.bash
colcon build --parallel-workers 2
source install/setup.bash
```

如果官方 `build.sh` 对当前环境限制过多，直接使用 `colcon` 构建源码包。

### 4. 网络

- 配置 K3 对应网口为 `192.168.1.x`；
- 确认雷达 IP 和 `MID360_config.json` 一致；
- 确认 UDP 端口 56100-56501 可达；
- 检查系统防火墙、组播和网卡 offload；
- 先用 SDK2 quick-start，成功后再启动 ROS 2 驱动。

### 5. 验收

- 连续 30 分钟点云和 IMU 无断流；
- 点云 10 Hz、IMU 频率稳定；
- 时间戳单调、跨秒正确；
- ROS 2 队列不持续积压；
- 记录 CPU、内存和端到端延迟；
- 保留原始 UDP/LVX 数据和 ROS 2 bag。

## 当前判断

| 项目 | 判断 |
| --- | --- |
| 有没有官方 Mid-360 Linux 驱动 | 有，Livox SDK2 + ROS Driver 2 |
| 有没有官方 K3/RISC-V 包 | 未发现 |
| SDK2 源码能否生成 RISC-V 二进制 | 已本地验证，可以 |
| 能否在 RV64 Linux 启动 | 已验证 |
| K3 实机能否直接运行 ROS 2 驱动 | 很可能可以，但尚未实机证明 |
| 最大剩余风险 | Bianbu ROS 2/PCL 版本、网络权限、真实点云时间和稳定性 |

因此不能说“K3 一定已经支持”，也不能说“没有可用驱动”。准确结论是：
**官方驱动源码具备 K3 源码移植基础，但 K3 实机编译和完整 ROS 2 链路仍需到货后验收。**

