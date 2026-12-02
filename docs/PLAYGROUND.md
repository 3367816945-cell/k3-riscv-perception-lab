# 上手玩法

所有命令都从 Windows PowerShell 开始：

```powershell
cd F:\riscv_k3开发
```

## 0. 先确认环境

```powershell
.\lab.ps1 status
```

应看到 `K3-Lab` 的版本为 `2`，F 盘还有充足空间。

## 1. 跑一遍完整本地验证

```powershell
.\lab.ps1 validate
```

它会完成：

- x86 基准测试；
- RV64GC 交叉编译和 QEMU 执行；
- RV64GCV 编译及 RVV 指令检查；
- 合成 Livox/IMU/相机数据；
- ROS 2 C++ 工程构建。

结果在：

```text
F:\riscv_k3开发\reports\local-validation.log
```

## 2. 体验 ROS 2

先进入开发环境：

```powershell
.\lab.ps1 shell
```

此时应当已经加载 ROS 2 Humble 和 CycloneDDS。检查：

```bash
echo $ROS_DISTRO
echo $RMW_IMPLEMENTATION
```

再开第二个 PowerShell，同样执行 `.\lab.ps1 shell`。

终端 A：

```bash
ros2 run demo_nodes_cpp talker
```

终端 B：

```bash
ros2 run demo_nodes_cpp listener
```

终端 B 持续收到消息说明 ROS 2 与 DDS 正常。

退出环境：

```bash
exit
```

## 3. 跑 64k 点云压测

在 Windows PowerShell 中：

```powershell
.\lab.ps1 ros2-test
```

这会启动 C++ PointCloud2 发布者和订阅者，默认每帧 64000 点、10 Hz。
日志位于：

```text
F:\riscv_k3开发\reports\ros2-publisher.log
F:\riscv_k3开发\reports\ros2-subscriber.log
```

## 4. 启动完整 Debian RV64 Linux

自动验证：

```powershell
.\lab.ps1 rv64-vm-verify
```

它会启动虚拟机、等待 SSH、把 RV64 探针复制进去并执行，最后自动关闭虚拟机。

交互使用：

```powershell
.\lab.ps1 rv64-vm
```

启动约需一分钟。看到：

```text
rv64-lab login:
```

输入：

```text
用户名：k3
密码：k3lab
```

登录后可玩：

```bash
uname -m
cat /etc/debian_version
free -h
lscpu
df -h
```

退出 QEMU：依次按 `Ctrl+A`，松开后再按 `X`。

## 5. 改代码做实验

主探针源码：

```text
F:\riscv_k3开发\src\platform_probe.cpp
```

可以修改基准规模、增加测试函数或输出字段，然后执行：

```powershell
.\lab.ps1 validate
```

重新查看：

```text
F:\riscv_k3开发\reports\platform-probe-x86_64.json
F:\riscv_k3开发\reports\platform-probe-riscv64-qemu.json
```

## 6. 生成一套模拟传感器数据

进入 `K3-Lab`：

```powershell
.\lab.ps1 shell
```

然后：

```bash
python3 src/generate_capture.py \
  --output artifacts/my_capture \
  --frames 100 \
  --points 50000

python3 tests/validate_capture.py artifacts/my_capture
```

生成内容包括：

- 10 Hz 雷达索引和 PCD 点云；
- 200 Hz IMU；
- 30 Hz 相机时间戳；
- 雷达与 IMU 的模拟时钟偏移；
- 自动频率和同步检查结果。

## 7. 查看后续 K3 实机计划

- `docs/ACCEPTANCE.md`：阶段验收门槛；
- `docs/K3_ARRIVAL_RUNBOOK.md`：板子到货后 48 小时做什么；
- `docs/SENSOR_BRINGUP.md`：IMU、Livox、OAK-D、Unitree 的接入顺序；
- `docs/VENDOR_QUESTIONS.md`：给进迭时空技术支持的问题；
- `docs/SPRINT0_REPORT.md`：当前已经通过的验证结果。

## 8. 玩点云感知基线

在 Windows PowerShell 中运行 PCL 基线：

```powershell
.\lab.ps1 validate
```

单独运行可执行：

```powershell
.\lab.ps1 shell
```

进入 Linux 后：

```bash
bash scripts/run-pcl-baseline.sh
bash scripts/run-portable-pointcloud.sh
```

前者使用 PCL 的体素滤波、kNN 和法向估计；后者是不依赖 PCL 的便携
KD-tree 实现，可交叉编译为 RV64 静态程序。

在完整 RV64 虚拟机中运行便携点云链路：

```powershell
.\lab.ps1 rv64-pointcloud
```

结果分别位于：

```text
reports/pcl-pipeline-x86_64.json
reports/pointcloud-core-x86_64.json
reports/pointcloud-core-riscv64-qemu.json
reports/pointcloud-core-riscv64-vm.json
```

模拟器中的耗时只能证明功能，不能作为 K3 性能结论。

## 9. 验证 Livox SDK2 的 RISC-V 兼容性

```powershell
.\lab.ps1 rv64-livox
```

该命令会：

- 交叉编译官方 Livox-SDK2；
- 生成 RV64 静态库和共享库；
- 启动 Debian RV64 虚拟机；
- 在虚拟机中加载并运行 Mid-360 quick-start。

没有真实雷达时，程序会在配置网段的 socket bind 处停止，这是预期结果。
查看：

```text
reports/livox-sdk2-rv64-build.txt
reports/livox-sdk2-riscv64-vm-smoke.log
```

详细结论见 `docs/K3_LIVOX.md`。

如果 Mid-360 已经连接并且网络能被 WSL 访问，运行：

```powershell
.\lab.ps1 rv64-livox-live
```

这条命令会用 `qemu-riscv64` 执行真实的 RV64 Livox SDK2，并共享宿主网络
命名空间接收真实雷达数据。它能验证 RISC-V 驱动功能，但不能替代 K3 实机性能。

