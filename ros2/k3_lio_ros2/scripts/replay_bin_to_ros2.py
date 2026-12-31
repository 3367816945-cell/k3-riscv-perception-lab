#!/usr/bin/env python3
"""Replay k3_lio recorded points.bin + imu.bin as standard ROS 2 topics
(/skylandx/lidar PointCloud2 @ 10 Hz and /skylandx/imu Imu @ 200 Hz)
to benchmark k3_lio_ros2 end-to-end on the exact same K3 datasets."""

import argparse
import struct
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu, PointCloud2, PointField


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--points", required=True)
    ap.add_argument("--imu", required=True)
    ap.add_argument("--max-frames", type=int, default=50)
    ap.add_argument("--rate-hz", type=float, default=10.0)
    args = ap.parse_args()

    rclpy.init()
    node = Node("k3_lio_bin_replayer")
    qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
    )
    pub_lidar = node.create_publisher(PointCloud2, "/skylandx/lidar", qos)
    pub_imu = node.create_publisher(Imu, "/skylandx/imu", qos)

    # Read IMU samples (40B StreamHeader + 64B PacketRecordHeader + 24B payload)
    imu_records = []
    with open(args.imu, "rb") as f:
        f.read(40)  # StreamHeader
        while True:
            hdr = f.read(64)
            if len(hdr) < 64:
                break
            payload_size, ts_ns = struct.unpack_from("<IQ", hdr, 36)
            payload = f.read(payload_size)
            if len(payload) < 24:
                break
            gx, gy, gz, ax, ay, az = struct.unpack_from("<6f", payload, 0)
            imu_records.append((ts_ns, gx, gy, gz, ax, ay, az))

    # Read point packets (40B StreamHeader + 64B PacketRecordHeader + payload)
    frames = []
    cur_pts = []
    base_ts = None
    cur_frame_idx = 0
    frame_ns = int(1e9 / args.rate_hz)

    with open(args.points, "rb") as f:
        f.read(40)  # StreamHeader
        while len(frames) < args.max_frames:
            hdr = f.read(64)
            if len(hdr) < 64:
                break
            dot_num, = struct.unpack_from("<H", hdr, 22)
            payload_len, ts_ns = struct.unpack_from("<IQ", hdr, 36)
            payload = f.read(payload_len)
            if len(payload) < payload_len:
                break
            if base_ts is None:
                base_ts = ts_ns
            fidx = (ts_ns - base_ts) // frame_ns
            if fidx != cur_frame_idx and cur_pts:
                frames.append((base_ts + cur_frame_idx * frame_ns, b"".join(cur_pts), len(cur_pts)))
                cur_pts = []
                cur_frame_idx = fidx
            for i in range(dot_num):
                x, y, z, refl, _tag = struct.unpack_from("<iiiBB", payload, i * 14)
                if x == 0 and y == 0 and z == 0:
                    continue
                cur_pts.append(struct.pack("<ffff", x * 0.001, y * 0.001, z * 0.001, float(refl)))
    if cur_pts and len(frames) < args.max_frames:
        frames.append((base_ts + cur_frame_idx * frame_ns, b"".join(cur_pts), len(cur_pts)))

    node.get_logger().info(f"Loaded {len(frames)} frames and {len(imu_records)} IMU samples; publishing...")
    fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    ]

    imu_i = 0
    for f_ts, raw_bytes, count in frames:
        while imu_i < len(imu_records) and imu_records[imu_i][0] <= f_ts:
            t, gx, gy, gz, ax, ay, az = imu_records[imu_i]
            im = Imu()
            im.header.stamp.sec = int(t // 1_000_000_000)
            im.header.stamp.nanosec = int(t % 1_000_000_000)
            im.header.frame_id = "imu_link"
            im.angular_velocity.x = gx
            im.angular_velocity.y = gy
            im.angular_velocity.z = gz
            im.linear_acceleration.x = ax * 9.80665
            im.linear_acceleration.y = ay * 9.80665
            im.linear_acceleration.z = az * 9.80665
            pub_imu.publish(im)
            imu_i += 1

        pc = PointCloud2()
        pc.header.stamp.sec = int(f_ts // 1_000_000_000)
        pc.header.stamp.nanosec = int(f_ts % 1_000_000_000)
        pc.header.frame_id = "skylandx_frame"
        pc.height = 1
        pc.width = count
        pc.fields = fields
        pc.is_bigendian = False
        pc.point_step = 16
        pc.row_step = count * 16
        pc.is_dense = True
        pc.data = raw_bytes
        pub_lidar.publish(pc)
        time.sleep(1.0 / args.rate_hz)

    node.get_logger().info("Replay complete.")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
