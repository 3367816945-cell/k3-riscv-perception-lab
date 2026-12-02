# Sprint 0 本地验证报告

验证日期：2026-11-12

## 环境

| 项目 | 结果 |
| --- | --- |
| Windows | Windows 11，AMD Ryzen 9 8945HX，32 GB RAM |
| 磁盘策略 | 新建 `K3-Lab` WSL2，虚拟磁盘位于 F 盘 |
| C 盘 | 仅约 10.8 GB 可用，因此没有向现有 WSL 安装新依赖 |
| F 盘 | 约 280.9 GB 可用；`K3-Lab` 虚拟磁盘约 3.67 GB |
| Linux | Ubuntu 22.04.5 LTS |
| ROS | ROS 2 Humble |
| DDS | CycloneDDS 已安装，可通过 `RMW_IMPLEMENTATION` 切换 |
| 编译器 | GCC/G++ 11.4，RV64 交叉编译器 |
| QEMU | 6.2 |
| RV64 完整系统 | Debian 13 cloud image + OpenSBI + U-Boot（独立验证） |

## 已通过

| 检查 | 结果 |
| --- | --- |
| x86-64 C++ 探针编译与执行 | PASS |
| RV64GC 静态 ELF | PASS，`UCB RISC-V` |
| QEMU 用户态 RV64 执行 | PASS |
| RV64GCV 静态 ELF | PASS |
| RVV 指令生成 | PASS，反汇编中检测到 3 条向量指令 |
| Debian 13 RV64 完整系统 | PASS |
| RV64 虚拟机内探测 | PASS，内核 6.12.116，`riscv64`，4 vCPU，3.806 GiB RAM |
| PCL 点云基线 | PASS，20k 输入点、体素滤波、kNN、法向、局部地图 |
| Livox SDK2 RV64 交叉编译 | PASS，静态库、共享库和官方样例均生成 RISC-V ELF |
| Livox SDK2 RV64 启动 | PASS，完整 RV64 Linux 中成功加载、解析配置和初始化数据通道 |
| ROS 2 `PointCloud2` 64k 点压测 | PASS |
| PointCloud2 实测 | 多轮发送与接收均为 66-67 帧，收发率 100%，均值延迟约 1.85-6.88 ms |
| 合成 LiDAR | 9.999987 Hz |
| 合成 IMU | 200.000862 Hz |
| 合成 Camera | 30.015511 Hz |
| LiDAR-IMU 模拟时钟偏移 | 2.500 ms，符合小于 5 ms 的门槛 |

## 点云基线数据

| 环境 | 实现 | 每帧均值 | P95 | 说明 |
| --- | --- | ---: | ---: | --- |
| x86-64 | PCL 1.12 | 40.847 ms | 38.207 ms | 5000 次 kNN、全量法向、30 帧 |
| x86-64 | 便携 KD-tree | 12.555 ms | 12.859 ms | 2000 次 kNN、30 帧 |
| QEMU 用户态 RV64 | 便携 KD-tree | 64.369 ms | 66.104 ms | 200 次 kNN、2 帧，仅功能验证 |
| Debian RV64 虚拟机 | 便携 KD-tree | 105.120 ms | 116.030 ms | 1000 次 kNN、5 帧，仅功能验证 |

两种实现的工作量不同，不能直接横向比较。K3 到货后必须使用相同实现、输入、
参数、编译器与优化级别重新测量。

## 已知限制

- Ubuntu 22.04 的 GCC 11 RISC-V 工具链虽能生成 `rv64gcv` 目标文件，但不提供完整的 RVV intrinsics 和自动向量化。
- QEMU 6.2 对生成的 RVV 指令报非法指令，因此 RVV 当前只完成了编译与反汇编验证，执行必须等 K3 实机或更新的 RISC-V 模拟器。
- 完整 RV64 虚拟机的模拟 CPU 为 `rv64imafdc`，不包含 V 扩展，因此不能替代 K3 的 RVV 执行验证。
- 本地 ROS 2 收发只能证明 x86 开发链、DDS 和消息管线可用，不能外推为 K3 性能。
- 当前未连接 Livox、OAK-D、IMU 和 Unitree 机器狗，因此真实驱动、时间戳、振动和功耗均未验证。
- Livox 官方文档没有列出 riscv64/K3 支持；当前通过交叉编译和 RV64 启动验证只能说明源码
  可移植，K3 Bianbu 上的 `livox_ros_driver2` 仍须实机编译和 30 分钟稳定性验收。

## 下一步

1. 向厂商发送 `docs/VENDOR_QUESTIONS.md` 中的 P0 问题，争取远程 K3 环境。
2. K3 到货前准备固定回放数据和至少一个 x86 参考平台。
3. K3 到货后按 `docs/K3_ARRIVAL_RUNBOOK.md` 顺序执行，不先改系统镜像。
4. 首先在 K3 上运行 `scripts/run-k3-preflight.sh`，确认 ISA、工具链、内核和性能计数能力。
5. 再按 IMU、Livox、ROS 2、OAK-D 的顺序逐项接入，每次只改变一个变量。

