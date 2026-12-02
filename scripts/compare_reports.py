#!/usr/bin/env python3
"""Create a compact Markdown comparison between two platform probe JSON files."""

from __future__ import annotations

import argparse
import json
from pathlib import Path


def load(path: str) -> dict:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("baseline")
    parser.add_argument("candidate")
    parser.add_argument("--output")
    args = parser.parse_args()
    left = load(args.baseline)
    right = load(args.candidate)

    rows = [
        ("主机名", left.get("hostname"), right.get("hostname")),
        ("架构", left.get("architecture"), right.get("architecture")),
        ("编译 ISA", left.get("compile_isa"), right.get("compile_isa")),
        ("CPU", left.get("cpu_model"), right.get("cpu_model")),
        ("硬件线程", left.get("hardware_threads"), right.get("hardware_threads")),
        ("内存 GiB", left.get("total_ram_gib"), right.get("total_ram_gib")),
    ]
    metrics = [
        ("顺序内存 GiB/s", "sequential_memory_gib_s"),
        ("依赖随机访问 Mops/s", "dependent_random_access_mops"),
        ("点云代理 FPS", "pointcloud_proxy_fps"),
    ]
    candidate_quick = bool(right.get("quick_mode"))
    for label, key in metrics:
        candidate_value = right.get("benchmarks", {}).get(key)
        if candidate_quick:
            candidate_value = "N/A（功能验证模式）"
        rows.append(
            (
                label,
                left.get("benchmarks", {}).get(key),
                candidate_value,
            )
        )

    lines = [
        "# 平台基准对比",
        "",
        "| 指标 | 基线 | 候选 |",
        "| --- | ---: | ---: |",
    ]
    for label, baseline, candidate in rows:
        lines.append(f"| {label} | {baseline} | {candidate} |")
    lines += [
        "",
        "> 对比时必须保证编译器版本、优化参数、输入规模和系统负载一致。",
    ]
    output = "\n".join(lines) + "\n"
    if args.output:
        Path(args.output).write_text(output, encoding="utf-8")
    print(output, end="")


if __name__ == "__main__":
    main()

