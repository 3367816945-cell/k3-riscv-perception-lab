#!/usr/bin/env python3
"""Generate deterministic Livox/IMU/camera-like timestamps and PCD files."""

from __future__ import annotations

import argparse
import csv
import json
import math
import random
import struct
from pathlib import Path


def write_pcd(path: Path, points: list[tuple[float, float, float, float]]) -> None:
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z intensity\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        f"WIDTH {len(points)}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(points)}\n"
        "DATA binary\n"
    )
    with path.open("wb") as output:
        output.write(header.encode("ascii"))
        for point in points:
            output.write(struct.pack("<ffff", *point))


def generate(args: argparse.Namespace) -> None:
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    random.seed(args.seed)

    duration = args.frames / args.lidar_hz
    lidar_dir = output / "lidar"
    lidar_dir.mkdir(exist_ok=True)
    lidar_rows: list[dict[str, float | int]] = []

    for frame in range(args.frames):
        nominal = frame / args.lidar_hz
        jitter = random.gauss(0.0, 0.00012)
        stamp = nominal + jitter
        shift = frame * 0.025
        points = []
        for index in range(args.points):
            azimuth = 2.0 * math.pi * index / args.points
            radius = 4.0 + (index % 113) * 0.035 + shift
            points.append(
                (
                    radius * math.cos(azimuth),
                    radius * math.sin(azimuth),
                    0.15 * math.sin(3.0 * azimuth + frame * 0.08),
                    float(index % 256),
                )
            )
        write_pcd(lidar_dir / f"frame_{frame:06d}.pcd", points)
        lidar_rows.append(
            {
                "sequence": frame,
                "timestamp_s": stamp,
                "sensor_stamp_s": stamp + args.lidar_clock_offset_s,
                "points": args.points,
                "path": f"lidar/frame_{frame:06d}.pcd",
            }
        )

    with (output / "lidar_index.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=lidar_rows[0].keys())
        writer.writeheader()
        writer.writerows(lidar_rows)

    imu_rows = []
    imu_count = int(duration * args.imu_hz)
    for index in range(imu_count):
        stamp = index / args.imu_hz + random.gauss(0.0, 0.00004)
        imu_rows.append(
            {
                "sequence": index,
                "timestamp_s": f"{stamp:.9f}",
                "sensor_stamp_s": f"{stamp + args.imu_clock_offset_s:.9f}",
                "ax": f"{0.02 * math.sin(index * 0.01):.9f}",
                "ay": f"{0.015 * math.cos(index * 0.013):.9f}",
                "az": f"{9.80665 + 0.08 * math.sin(index * 0.031):.9f}",
            }
        )
    with (output / "imu.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=imu_rows[0].keys())
        writer.writeheader()
        writer.writerows(imu_rows)

    camera_rows = []
    camera_count = int(duration * args.camera_hz)
    for index in range(camera_count):
        stamp = index / args.camera_hz + random.gauss(0.0, 0.0005)
        camera_rows.append(
            {
                "sequence": index,
                "timestamp_s": f"{stamp:.9f}",
                "sensor_stamp_s": f"{stamp + args.camera_clock_offset_s:.9f}",
            }
        )
    with (output / "camera.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=camera_rows[0].keys())
        writer.writeheader()
        writer.writerows(camera_rows)

    manifest = {
        "seed": args.seed,
        "frames": args.frames,
        "points_per_frame": args.points,
        "lidar_hz": args.lidar_hz,
        "imu_hz": args.imu_hz,
        "camera_hz": args.camera_hz,
        "clock_offsets_s": {
            "lidar": args.lidar_clock_offset_s,
            "imu": args.imu_clock_offset_s,
            "camera": args.camera_clock_offset_s,
        },
    }
    (output / "manifest.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--frames", type=int, default=30)
    parser.add_argument("--points", type=int, default=20000)
    parser.add_argument("--lidar-hz", type=float, default=10.0)
    parser.add_argument("--imu-hz", type=float, default=200.0)
    parser.add_argument("--camera-hz", type=float, default=30.0)
    parser.add_argument("--lidar-clock-offset-s", type=float, default=0.0018)
    parser.add_argument("--imu-clock-offset-s", type=float, default=-0.0007)
    parser.add_argument("--camera-clock-offset-s", type=float, default=0.0031)
    parser.add_argument("--seed", type=int, default=20261112)
    return parser.parse_args()


if __name__ == "__main__":
    generate(parse_args())

