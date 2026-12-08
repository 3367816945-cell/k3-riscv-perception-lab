# Livox Record v1

## 目标

`livox-record-v1` 用于保留 Mid-360 的原始点云和 IMU 载荷，以及恢复运动畸变
所需的时间信息。它不是 ROS bag，也不依赖 ROS 2。

每个文件由 40 字节流头和连续变长记录组成。多字节字段为小端序，所有结构均
按 1 字节对齐。

## 流头

```text
magic[8]            "LIVOXRC1"
version             u32，当前为 1
header_size         u32，当前为 40
start_unix_ns       u64，主机 UTC 时钟
start_steady_ns     u64，主机单调时钟
record_count        u32，文件结束前回填
reserved            u32
```

## 包记录

每条记录包含 64 字节定长头和原始载荷：

```text
magic[4]             "LXP1"
version              u16
header_size          u16
record_bytes         u32，64 + payload_size
handle               u32
dev_type             u8
packet_version       u8
data_type            u8
time_type            u8
frame_count          u8
flags                u8
dot_num              u16
udp_count            u16
time_interval        u16
packet_length        u16
reserved             u16
crc32                u32，雷达包内 CRC
payload_size         u32
sensor_timestamp_ns  u64
receive_steady_ns    u64
receive_unix_ns      u64
payload              u8[payload_size]
```

`time_type != 0` 时，`sensor_timestamp_ns` 来自雷达包时间戳，并设置
`kFlagHardwareTimestamp`。未同步时使用接收瞬间的主机单调时钟，同时仍保留
`receive_unix_ns` 和 `receive_steady_ns`，便于后续估计时钟映射。

`kFlagPayloadLengthMismatch` 表示报文声明长度与按 `data_type/dot_num`
计算的长度不一致。检查器会统计此类记录。

## 文件

一次录制生成：

```text
points.bin      点云包
imu.bin         IMU 包
raw.pcap        同时抓取的原始 UDP
config.json     本次使用的 Livox 配置快照
sensor_clock_contract.json  可选时钟域、同步源、时延和校准版本契约
summary.json    设备、包数、样本数、首尾时间和最大接收间隔
record.log      记录器控制台输出
tcpdump.log     PCAP 抓包输出
inspect.json    二进制流校验结果
validation.txt  链路、温度、退出码和 PCAP 计数
SHA256SUMS      产物校验和
```

## 命令

检查器：

```bash
/opt/livox-sdk2/bin/livox_inspect \
  dataset/points.bin dataset/imu.bin
```

完整录制：

```bash
/opt/livox-sdk2/bin/k1-record-dataset \
  /opt/livox-sdk2/config/k1_mid360_config.json \
  /root/k3-datasets/static_room \
  60
```

录制前可通过环境变量附带时钟契约：

```bash
export SENSOR_CLOCK_CONTRACT=/path/to/sensor_clock_contract.json
/opt/livox-sdk2/bin/k1-record-dataset config.json /path/to/output 60 end0
```

契约文件会复制为输出目录中的 `sensor_clock_contract.json`，并在 `SHA256SUMS`
中记录哈希。字段仍为 `UNSET` 时只表示链路已记录，不表示同步已通过。

第三项是秒数，第四项可选网络接口，默认 `end0`。

## 验收条件

- 所有记录的 magic、版本、头长度和记录长度有效；
- `points.bin`、`imu.bin` 的声明记录数与实际扫描数一致；
- 点云和 IMU 硬件时间戳存在且趋势合理；
- 无异常 payload 长度不匹配；
- PCAP 包数与原始 UDP 计数相符；
- 相同文件在 x86、K1 和未来 K3 上得到相同包数、样本数和校验结果。

## 首次真实记录

K1 已使用该格式完成 60 秒 Mid-360 非空记录：

- 点云：123,911 包、11,895,456 样本、约 198,251 样本/秒；
- IMU：12,002 包、约 200 样本/秒；
- 二进制格式有效，异常载荷长度 0，时间戳回退 0；
- PCAP 共 148,311 个 UDP 包；
- 记录过程中两个 stream 同时出现约 448 ms 的空档；
- `time_type=0`，所以本次没有雷达硬件时间戳，包时间退化为主机单调钟。

交叉分析结果：

- 二进制点云流出现 448.1 ms 和 267.2 ms 两次停顿；
- 二进制 IMU 流在相同时间出现 449.2 ms 和 270.8 ms 停顿；
- 独立 PCAP 中点云最大间隔仅 2.86 ms，IMU 最大间隔仅 6.17 ms；
- 因此雷达和网络接收连续，停顿来自记录器同步写 SD 卡阻塞 SDK 回调。

记录器已改为“回调复制入有界队列 + 独立线程异步写盘”，并统计队列丢包。
异步版本复测结果：

- 点云 125,021 包、12,002,016 样本，约 199,660 样本/秒；
- IMU 12,002 包，约 199.66 Hz；
- 点云最大接收间隔 3.18 ms；
- IMU 最大接收间隔 6.73 ms；
- 点云和 IMU 写盘丢包均为 0；
- 格式、载荷长度和声明记录数校验均通过。

原先同步写盘造成的 448 ms / 267 ms 回调停顿已消除，异步记录器可以冻结为
`livox-record-v1` 的当前实现。
