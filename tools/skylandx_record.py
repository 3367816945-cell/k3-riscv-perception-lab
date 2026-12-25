#!/usr/bin/env python3
"""Record SkylandX C01 UDP streams into the project's livox-record-v1 files.

The normalized payload is lossless for the fields used by the current VGICP
replay: x/y/z millimetres and reflectivity/tag bytes. The raw UDP capture is
not written by this diagnostic recorder.
"""

from __future__ import annotations

import argparse
import json
import select
import socket
import struct
import time
from pathlib import Path

from skylandx_protocol import (
    IMU_PACKET_BYTES,
    POINT_PACKET_BYTES,
    POINTS_PER_PACKET,
    SensorClock,
    pack_livox_cartesian_high,
    parse_imu_packet,
    parse_point_packet,
)

STREAM_HEADER = struct.Struct("<8sIIQQII")
RECORD_HEADER = struct.Struct("<4sHHII6B5HII3Q")
POINT_PORT = 56301
IMU_PORT = 56401
HIGH_CARTESIAN = 1
LIVOX_IMU = 0
POINT_WINDOW_100NS = 2400


def _record_header(
    data_type: int,
    dot_num: int,
    time_interval: int,
    timestamp_ns: int,
    steady_ns: int,
    unix_ns: int,
    payload_size: int,
) -> bytes:
    return RECORD_HEADER.pack(
        b"LXP1",
        1,
        RECORD_HEADER.size,
        RECORD_HEADER.size + payload_size,
        0,
        0,
        0,
        data_type,
        1,
        0,
        1,
        dot_num,
        1,
        time_interval,
        payload_size,
        0,
        0,
        payload_size,
        timestamp_ns,
        steady_ns,
        unix_ns,
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="192.168.100.150")
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    start_unix = time.time_ns()
    start_steady = time.monotonic_ns()
    points_path = output / "points.bin"
    imu_path = output / "imu.bin"
    points_file = points_path.open("w+b")
    imu_file = imu_path.open("w+b")
    header = STREAM_HEADER.pack(b"LIVOXRC1", 1, 40, start_unix, start_steady, 0, 0)
    points_file.write(header)
    imu_file.write(header)

    sockets: dict[socket.socket, int] = {}
    for port in (POINT_PORT, IMU_PORT):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        sock.bind((args.host, port))
        sock.setblocking(False)
        sockets[sock] = port

    clock = SensorClock()
    counters = {
        "point_packets": 0,
        "point_slots": 0,
        "valid_points": 0,
        "imu_packets": 0,
        "malformed_packets": 0,
        "out_of_order_packets": 0,
        "implausible_imu": 0,
    }
    last_written = {POINT_PORT: None, IMU_PORT: None}
    gaps: dict[int, list[int]] = {POINT_PORT: [], IMU_PORT: []}
    last_receive = {POINT_PORT: None, IMU_PORT: None}
    deadline = time.monotonic() + args.seconds

    while time.monotonic() < deadline:
        ready, _, _ = select.select(list(sockets), [], [], 0.2)
        for sock in ready:
            data, _ = sock.recvfrom(4096)
            port = sockets[sock]
            steady_ns = time.monotonic_ns()
            unix_ns = time.time_ns()
            if last_receive[port] is not None:
                gaps[port].append(steady_ns - last_receive[port])
            last_receive[port] = steady_ns

            expected_size = POINT_PACKET_BYTES if port == POINT_PORT else IMU_PACKET_BYTES
            if len(data) != expected_size:
                counters["malformed_packets"] += 1
                continue

            if port == POINT_PORT:
                raw_timestamp, points = parse_point_packet(data)
                timestamp_ns = clock.unwrap(raw_timestamp)
                if last_written[port] is not None and timestamp_ns < last_written[port]:
                    counters["out_of_order_packets"] += 1
                    continue
                last_written[port] = timestamp_ns
                payload = pack_livox_cartesian_high(points)
                points_file.write(
                    _record_header(
                        HIGH_CARTESIAN,
                        POINTS_PER_PACKET,
                        POINT_WINDOW_100NS,
                        timestamp_ns,
                        steady_ns,
                        unix_ns,
                        len(payload),
                    )
                )
                points_file.write(payload)
                counters["point_packets"] += 1
                counters["point_slots"] += POINTS_PER_PACKET
                counters["valid_points"] += sum(
                    1 for point in points if point.x_mm or point.y_mm or point.z_mm
                )
            else:
                raw_timestamp, sample = parse_imu_packet(data)
                timestamp_ns = clock.unwrap(raw_timestamp)
                if not sample.is_plausible():
                    counters["implausible_imu"] += 1
                    continue
                if last_written[port] is not None and timestamp_ns < last_written[port]:
                    counters["out_of_order_packets"] += 1
                    continue
                last_written[port] = timestamp_ns
                payload = struct.pack("<6f", *(sample.gyro_xyz_rad_s + sample.accel_xyz_g))
                imu_file.write(
                    _record_header(
                        LIVOX_IMU,
                        1,
                        0,
                        timestamp_ns,
                        steady_ns,
                        unix_ns,
                        len(payload),
                    )
                )
                imu_file.write(payload)
                counters["imu_packets"] += 1

    for sock in sockets:
        sock.close()
    end_steady = time.monotonic_ns()
    points_file.seek(0)
    points_file.write(
        STREAM_HEADER.pack(
            b"LIVOXRC1", 1, 40, start_unix, start_steady, counters["point_packets"], 0
        )
    )
    points_file.close()
    imu_file.seek(0)
    imu_file.write(
        STREAM_HEADER.pack(
            b"LIVOXRC1", 1, 40, start_unix, start_steady, counters["imu_packets"], 0
        )
    )
    imu_file.close()

    summary = {
        "sensor": "SkylandX C01 / RoboLidar V65",
        "host": args.host,
        "duration_s": (end_steady - start_steady) / 1.0e9,
        "counters": counters,
        "max_receive_gap_ms": {
            str(port): max(gap) / 1.0e6 if gap else None for port, gap in gaps.items()
        },
        "clock_note": "wrapping 32-bit counter mapped to uint64 by signed deltas; units inferred as nanoseconds",
    }
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary))


if __name__ == "__main__":
    main()
