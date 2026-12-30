#!/usr/bin/env python3
"""Automatic LiDAR-IMU Axis, Bias, Extrinsic Rotation & Time-Offset Calibrator.

Designed for SkylandX C01 / RoboLidar V65 + SpacemiT K3 (no turntable or target required).

Workflow:
  1. Takes a recorded handheld calibration dataset (`points.bin` + `imu.bin`) +
     the LiDAR-only trajectory (`trajectory.csv` from `vgicp_probe --handheld --no-deskew`).
  2. Estimates static gyro bias and gravity vector / accel scale from the initial stationary window.
  3. Computes LiDAR angular velocity omega_L(t) from consecutive LiDAR poses and aligns it
     with IMU gyro omega_I(t) via cross-correlation (time offset td) + Wahba/SVD (3x3 rotation R_IL).
  4. Reports both the exact continuous SO(3) rotation R_IL and the nearest axis-signed permutation
     so you can immediately verify whether the IMU axes are flipped/swapped.
  5. Writes `skylandx_imu_calib.json` directly loadable by `vgicp_probe --calib <file> --lio-iekf`.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import struct
from pathlib import Path
from typing import Any

import numpy as np

STREAM_HEADER_BYTES = 40
RECORD_HEADER = struct.Struct("<4sHHII6B5HII3Q")
IMU_PAYLOAD = struct.Struct("<6f")
GRAVITY_M_S2 = 9.80665


def load_imu_bin(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Load livox-record-v1 imu.bin -> (t_sec, gyro[N,3], accel[N,3])."""
    data = path.read_bytes()
    if len(data) < STREAM_HEADER_BYTES or data[:8] != b"LIVOXRC1":
        raise ValueError(f"Invalid IMU stream header: {path}")
    offset = STREAM_HEADER_BYTES
    ts_list: list[int] = []
    gyro_list: list[tuple[float, float, float]] = []
    accel_list: list[tuple[float, float, float]] = []
    while offset + RECORD_HEADER.size <= len(data):
        hdr = RECORD_HEADER.unpack_from(data, offset)
        if hdr[0] != b"LXP1":
            break
        payload_size = hdr[17]
        sensor_ts_ns = hdr[18]
        offset += RECORD_HEADER.size
        if offset + payload_size > len(data):
            break
        if payload_size >= IMU_PAYLOAD.size:
            gx, gy, gz, ax, ay, az = IMU_PAYLOAD.unpack_from(data, offset)
            ts_list.append(sensor_ts_ns)
            gyro_list.append((gx, gy, gz))
            accel_list.append((ax, ay, az))
        offset += payload_size
    if not ts_list:
        raise ValueError("No IMU samples found")
    t_ns = np.array(ts_list, dtype=np.int64)
    order = np.argsort(t_ns)
    t_sec = (t_ns[order] - t_ns[order[0]]) * 1e-9
    gyro = np.array(gyro_list, dtype=np.float64)[order]
    accel = np.array(accel_list, dtype=np.float64)[order]
    return t_sec, gyro, accel


def quat_mul(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return np.array([
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    ], dtype=np.float64)


def quat_conj(q: np.ndarray) -> np.ndarray:
    return np.array([-q[0], -q[1], -q[2], q[3]], dtype=np.float64)


def quat_log(q: np.ndarray) -> np.ndarray:
    q = q / max(np.linalg.norm(q), 1e-12)
    if q[3] < 0.0:
        q = -q
    v = q[:3]
    vn = float(np.linalg.norm(v))
    if vn < 1e-12:
        return 2.0 * v
    angle = 2.0 * math.atan2(vn, float(q[3]))
    return v * (angle / vn)


def load_lidar_angular_velocity(traj_csv: Path, t0_ns: int) -> tuple[np.ndarray, np.ndarray]:
    """Compute mid-interval body-frame angular velocity omega_L (rad/s) from trajectory.csv."""
    rows = list(csv.DictReader(traj_csv.open(encoding="utf-8")))
    if len(rows) < 5:
        raise ValueError("Need at least 5 trajectory frames for calibration")
    t_mid: list[float] = []
    omega_l: list[np.ndarray] = []
    for i in range(1, len(rows)):
        t_prev = int(rows[i - 1]["start_ns"])
        t_curr = int(rows[i]["start_ns"])
        dt = (t_curr - t_prev) * 1e-9
        if dt <= 1e-4 or dt > 1.0:
            continue
        q_prev = np.array([
            float(rows[i - 1]["qx"]), float(rows[i - 1]["qy"]),
            float(rows[i - 1]["qz"]), float(rows[i - 1]["qw"]),
        ], dtype=np.float64)
        q_curr = np.array([
            float(rows[i]["qx"]), float(rows[i]["qy"]),
            float(rows[i]["qz"]), float(rows[i]["qw"]),
        ], dtype=np.float64)
        dq = quat_mul(quat_conj(q_prev), q_curr)
        rot_vec = quat_log(dq)
        # Without deskew, each frame pose represents the frame midpoint (start_ns + 0.5 * dt),
        # so the inter-frame rotation spans [start_prev + 0.5*dt, start_curr + 0.5*dt],
        # whose midpoint is simply t_curr.
        t_mid.append((t_curr - t0_ns) * 1e-9)
        omega_l.append(rot_vec / dt)
    return np.array(t_mid, dtype=np.float64), np.array(omega_l, dtype=np.float64)


def solve_so3_wahba(src: np.ndarray, dst: np.ndarray) -> np.ndarray:
    """Find R in SO(3) minimizing sum || R @ src[i] - dst[i] ||^2."""
    H = dst.T @ src
    U, _, Vt = np.linalg.svd(H)
    R = U @ Vt
    if np.linalg.det(R) < 0.0:
        U[:, -1] *= -1.0
        R = U @ Vt
    return R


def nearest_axis_mapping(R: np.ndarray) -> list[str]:
    axes = ["X", "Y", "Z"]
    mapping: list[str] = []
    for r in range(3):
        c = int(np.argmax(np.abs(R[r])))
        sign = "+" if R[r, c] >= 0 else "-"
        mapping.append(f"Lidar_{axes[r]} <- {sign}IMU_{axes[c]} ({R[r, c]:+.3f})")
    return mapping


def main() -> None:
    parser = argparse.ArgumentParser(description="Automatic LiDAR-IMU Axis & Extrinsic Calibrator")
    parser.add_argument("--imu", required=True, help="Path to imu.bin")
    parser.add_argument("--trajectory", required=True, help="Path to LiDAR-only trajectory.csv")
    parser.add_argument("--output", required=True, help="Output JSON calibration file")
    parser.add_argument("--static-s", type=float, default=1.0, help="Initial stationary window (seconds)")
    parser.add_argument("--max-td-ms", type=float, default=50.0, help="Max time-offset search range (ms)")
    args = parser.parse_args()

    # Load IMU + base timestamp
    raw_imu = Path(args.imu).read_bytes()
    first_hdr = RECORD_HEADER.unpack_from(raw_imu, STREAM_HEADER_BYTES)
    t0_ns = int(first_hdr[18])
    t_imu, gyro, accel = load_imu_bin(Path(args.imu))

    # 1. Static gyro bias & accel unit detection
    static_mask = t_imu <= args.static_s
    if np.count_nonzero(static_mask) < 10:
        static_mask[: min(100, len(t_imu))] = True
    gyro_bias = gyro[static_mask].mean(axis=0)
    gyro_std = gyro[static_mask].std(axis=0)
    accel_mean = accel[static_mask].mean(axis=0)
    accel_norm = float(np.linalg.norm(accel_mean))
    # Auto-detect whether accel is in g (~1.0) or m/s^2 (~9.81)
    accel_scale = GRAVITY_M_S2 if accel_norm < 3.0 else 1.0
    gyro_corr = gyro - gyro_bias

    # 2. Load LiDAR angular velocity
    t_l, omega_l = load_lidar_angular_velocity(Path(args.trajectory), t0_ns)
    omega_l_norm = np.linalg.norm(omega_l, axis=1)
    excited_mask = omega_l_norm > 0.08  # > ~4.5 deg/s excitation
    excited_count = int(np.count_nonzero(excited_mask))

    best_td_s = 0.0
    R_il = np.eye(3, dtype=np.float64)
    rms_rad_s = 0.0
    corr_score = 0.0
    calibrated_rotation = False

    if excited_count >= 10:
        # Coarse-to-fine time-offset search + Wahba SO(3) alignment
        td_grid = np.linspace(-args.max_td_ms * 1e-3, args.max_td_ms * 1e-3, 101)
        best_err = float("inf")
        for td in td_grid:
            omega_i = np.column_stack([
                np.interp(t_l + td, t_imu, gyro_corr[:, k]) for k in range(3)
            ])
            R_cand = solve_so3_wahba(omega_i[excited_mask], omega_l[excited_mask])
            pred = (R_cand @ omega_i[excited_mask].T).T
            err = float(np.sqrt(np.mean(np.sum((pred - omega_l[excited_mask]) ** 2, axis=1))))
            if err < best_err:
                best_err = err
                best_td_s = float(td)
                R_il = R_cand

        omega_i_best = np.column_stack([
            np.interp(t_l + best_td_s, t_imu, gyro_corr[:, k]) for k in range(3)
        ])
        pred_best = (R_il @ omega_i_best[excited_mask].T).T
        rms_rad_s = best_err
        num = float(np.sum(pred_best * omega_l[excited_mask]))
        den = float(np.linalg.norm(pred_best) * np.linalg.norm(omega_l[excited_mask])) + 1e-12
        corr_score = num / den
        calibrated_rotation = True

    gravity_lidar = (R_il @ (accel_mean * accel_scale))
    gravity_norm = float(np.linalg.norm(gravity_lidar))

    calib: dict[str, Any] = {
        "schema": "skylandx-imu-calib-v1",
        "sensor": "SkylandX C01 / RoboLidar V65",
        "gyro_bias_rad_s": [round(float(x), 7) for x in gyro_bias],
        "gyro_noise_std_rad_s": [round(float(x), 7) for x in gyro_std],
        "accel_scale_to_m_s2": round(accel_scale, 6),
        "accel_static_mean_raw": [round(float(x), 6) for x in accel_mean],
        "gravity_lidar_m_s2": [round(float(x), 6) for x in gravity_lidar],
        "gravity_norm_m_s2": round(gravity_norm, 5),
        "R_imu_to_lidar": [[round(float(v), 7) for v in row] for row in R_il],
        "t_imu_in_lidar_m": [0.0, 0.0, 0.0],
        "time_offset_s": round(best_td_s, 6),
        "diagnostics": {
            "calibrated_rotation": calibrated_rotation,
            "excited_frames": excited_count,
            "total_frames": len(t_l),
            "angular_vel_rms_rad_s": round(rms_rad_s, 5),
            "angular_vel_cosine_similarity": round(corr_score, 5),
            "nearest_axis_mapping": nearest_axis_mapping(R_il),
        },
    }

    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(calib, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(calib, indent=2))


if __name__ == "__main__":
    main()
