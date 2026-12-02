#!/usr/bin/env python3
"""Validate rates, monotonic timestamps, frame counts and expected clock skew."""

from __future__ import annotations

import argparse
import csv
import json
import statistics
from pathlib import Path


def read_rows(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def intervals(rows: list[dict[str, str]]) -> list[float]:
    stamps = [float(row["timestamp_s"]) for row in rows]
    return [right - left for left, right in zip(stamps, stamps[1:])]


def check_stream(
    name: str, rows: list[dict[str, str]], expected_hz: float, tolerance_pct: float
) -> tuple[float, dict[str, float]]:
    if len(rows) < 2:
        raise ValueError(f"{name}: too few samples")
    deltas = intervals(rows)
    if any(delta <= 0 for delta in deltas):
        raise ValueError(f"{name}: timestamps are not strictly increasing")
    mean_delta = statistics.fmean(deltas)
    measured_hz = 1.0 / mean_delta
    error_pct = abs(measured_hz - expected_hz) / expected_hz * 100.0
    if error_pct > tolerance_pct:
        raise ValueError(
            f"{name}: {measured_hz:.3f} Hz outside {expected_hz:.3f} Hz "
            f"+/-{tolerance_pct:.1f}%"
        )
    return measured_hz, {
        "mean_period_ms": mean_delta * 1000.0,
        "jitter_ms": statistics.pstdev(deltas) * 1000.0,
        "min_period_ms": min(deltas) * 1000.0,
        "max_period_ms": max(deltas) * 1000.0,
    }


def pcd_point_count(path: Path) -> int:
    with path.open("rb") as handle:
        for raw in handle:
            line = raw.decode("ascii", errors="strict").strip()
            if line.startswith("POINTS "):
                return int(line.split()[1])
            if line == "DATA binary":
                break
    raise ValueError(f"{path}: missing POINTS header")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("capture")
    args = parser.parse_args()
    root = Path(args.capture)
    manifest = json.loads((root / "manifest.json").read_text(encoding="utf-8"))

    lidar = read_rows(root / "lidar_index.csv")
    imu = read_rows(root / "imu.csv")
    camera = read_rows(root / "camera.csv")

    lidar_hz, lidar_stats = check_stream(
        "lidar", lidar, manifest["lidar_hz"], 5.0
    )
    imu_hz, imu_stats = check_stream("imu", imu, manifest["imu_hz"], 2.0)
    camera_hz, camera_stats = check_stream(
        "camera", camera, manifest["camera_hz"], 5.0
    )

    if len(lidar) != manifest["frames"]:
        raise ValueError(
            f"lidar frame count {len(lidar)} != expected {manifest['frames']}"
        )
    for row in lidar:
        path = root / row["path"]
        expected = int(row["points"])
        actual = pcd_point_count(path)
        if actual != expected:
            raise ValueError(f"{path}: {actual} points != expected {expected}")

    lidar_offsets = [
        float(row["sensor_stamp_s"]) - float(row["timestamp_s"]) for row in lidar
    ]
    imu_offsets = [
        float(row["sensor_stamp_s"]) - float(row["timestamp_s"]) for row in imu
    ]
    measured_offset_ms = (
        statistics.fmean(lidar_offsets) - statistics.fmean(imu_offsets)
    ) * 1000.0
    expected_offset_ms = (
        manifest["clock_offsets_s"]["lidar"] - manifest["clock_offsets_s"]["imu"]
    ) * 1000.0
    if abs(measured_offset_ms - expected_offset_ms) > 0.1:
        raise ValueError(
            f"lidar/imu offset {measured_offset_ms:.3f} ms != "
            f"expected {expected_offset_ms:.3f} ms"
        )
    if abs(measured_offset_ms) > 5.0:
        raise ValueError(
            f"lidar/imu offset {measured_offset_ms:.3f} ms exceeds the 5 ms gate"
        )

    summary = {
        "capture": str(root),
        "lidar": {"hz": lidar_hz, **lidar_stats},
        "imu": {"hz": imu_hz, **imu_stats},
        "camera": {"hz": camera_hz, **camera_stats},
        "frames": len(lidar),
        "points_per_frame": manifest["points_per_frame"],
        "measured_lidar_imu_offset_ms": measured_offset_ms,
        "result": "PASS",
    }
    print(json.dumps(summary, indent=2))
    (root / "validation.json").write_text(
        json.dumps(summary, indent=2) + "\n", encoding="utf-8"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

