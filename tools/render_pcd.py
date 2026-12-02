#!/usr/bin/env python3
"""Render an XYZI binary PCD as orthogonal and perspective point-cloud views."""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import Normalize


def load_binary_pcd(path: Path) -> np.ndarray:
    marker = b"DATA binary\n"
    payload = path.read_bytes()
    offset = payload.index(marker) + len(marker)
    return np.frombuffer(payload[offset:], dtype="<f4").reshape(-1, 4)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("input")
    parser.add_argument("output")
    parser.add_argument("--max-range", type=float, default=25.0)
    parser.add_argument("--voxel-size", type=float, default=0.0)
    parser.add_argument("--max-2d-points", type=int, default=500000)
    parser.add_argument("--max-3d-points", type=int, default=120000)
    parser.add_argument(
        "--title", default="Livox Mid-360 real point cloud"
    )
    args = parser.parse_args()

    points = load_binary_pcd(Path(args.input))
    xyz = points[:, :3].astype(np.float64)
    intensity = points[:, 3].astype(np.float64)
    distance = np.linalg.norm(xyz, axis=1)
    valid = (
        np.isfinite(points).all(axis=1)
        & (distance > 0.25)
        & (distance < args.max_range)
    )
    xyz = xyz[valid]
    intensity = intensity[valid]
    distance = distance[valid]
    if len(xyz) < 100:
        raise SystemExit("too few valid points to render")

    if args.voxel_size > 0:
        keys = np.floor(xyz / args.voxel_size).astype(np.int64)
        _, unique_indexes = np.unique(keys, axis=0, return_index=True)
        xyz = xyz[unique_indexes]
        intensity = intensity[unique_indexes]
        distance = distance[unique_indexes]

    x, y, z = xyz.T
    low, high = np.percentile(z, [2, 98])
    norm = Normalize(vmin=low, vmax=high, clip=True)
    cmap = plt.get_cmap("turbo")
    colors = cmap(norm(z))

    plt.style.use("dark_background")
    figure = plt.figure(figsize=(18, 14), dpi=110)

    if len(xyz) > args.max_2d_points:
        indexes_2d = np.linspace(0, len(xyz) - 1, args.max_2d_points, dtype=np.int64)
    else:
        indexes_2d = np.arange(len(xyz))
    x2, y2, z2 = x[indexes_2d], y[indexes_2d], z[indexes_2d]

    ax = figure.add_subplot(2, 2, 1)
    scatter = ax.scatter(x2, y2, c=z2, cmap=cmap, norm=norm, s=0.35, alpha=0.45)
    ax.set_title(f"Top view: X-Y ({len(xyz):,} points)")
    ax.set_xlabel("X forward [m]")
    ax.set_ylabel("Y left [m]")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(alpha=0.15)
    figure.colorbar(scatter, ax=ax, shrink=0.78, label="Z [m]")

    ax = figure.add_subplot(2, 2, 2)
    scatter = ax.scatter(x2, z2, c=z2, cmap=cmap, norm=norm, s=0.35, alpha=0.45)
    ax.set_title("Front view: X-Z")
    ax.set_xlabel("X forward [m]")
    ax.set_ylabel("Z height [m]")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(alpha=0.15)
    figure.colorbar(scatter, ax=ax, shrink=0.78, label="Z [m]")

    ax = figure.add_subplot(2, 2, 3)
    scatter = ax.scatter(y2, z2, c=z2, cmap=cmap, norm=norm, s=0.35, alpha=0.45)
    ax.set_title("Side view: Y-Z")
    ax.set_xlabel("Y left [m]")
    ax.set_ylabel("Z height [m]")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(alpha=0.15)
    figure.colorbar(scatter, ax=ax, shrink=0.78, label="Z [m]")

    if len(xyz) > args.max_3d_points:
        indexes = np.linspace(0, len(xyz) - 1, args.max_3d_points, dtype=np.int64)
    else:
        indexes = np.arange(len(xyz))
    ax = figure.add_subplot(2, 2, 4, projection="3d")
    scatter = ax.scatter(
        x[indexes],
        y[indexes],
        z[indexes],
        c=z[indexes],
        cmap=cmap,
        norm=norm,
        s=0.18,
        alpha=0.32,
        depthshade=False,
    )
    ax.set_title("3D perspective")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_zlabel("Z [m]")
    ax.view_init(elev=24, azim=-62)
    figure.colorbar(scatter, ax=ax, shrink=0.62, pad=0.08, label="Z [m]")

    figure.suptitle(args.title, fontsize=18)
    figure.text(
        0.5,
        0.015,
        f"range filter: 0.25-{args.max_range:.0f} m | "
        f"height color = Z | intensity median = {np.median(intensity):.0f}",
        ha="center",
        color="0.75",
        fontsize=10,
    )
    figure.tight_layout(rect=(0.02, 0.04, 0.98, 0.96))
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, facecolor=figure.get_facecolor())
    print(
        f"rendered={output} points={len(xyz)} "
        f"voxel_size={args.voxel_size:.3f} xyz_min={xyz.min(axis=0)}"
    )


if __name__ == "__main__":
    main()

