#!/usr/bin/env python3
"""Compare Livox Record v1 timing with an optional raw UDP PCAP."""

from __future__ import annotations

import argparse
import heapq
import json
import statistics
import struct
from pathlib import Path

STREAM_HEADER = struct.Struct("<8sIIQQII")
RECORD_HEADER = struct.Struct("<4sHHII6B5HII3Q")
STREAM_MAGIC = b"LIVOXRC1"
RECORD_MAGIC = b"LXP1"


def percentile(sorted_values: list[float], fraction: float) -> float:
    if not sorted_values:
        return 0.0
    index = min(len(sorted_values) - 1, int(fraction * len(sorted_values)))
    return sorted_values[index]


def timing_stats(
    timestamps: list[int | float], scale: float = 1.0
) -> dict[str, object]:
    gaps = [
        (timestamps[index] - timestamps[index - 1]) / scale
        for index in range(1, len(timestamps))
    ]
    ordered = sorted(gaps)
    top = heapq.nlargest(
        10,
        (
            {
                "gap_ms": (timestamps[index] - timestamps[index - 1]) / scale,
                "previous_time": timestamps[index - 1],
                "current_time": timestamps[index],
                "previous_index": index - 1,
                "current_index": index,
            }
            for index in range(1, len(timestamps))
        ),
        key=lambda item: item["gap_ms"],
    )
    return {
        "count": len(timestamps),
        "first_time": timestamps[0] if timestamps else 0,
        "last_time": timestamps[-1] if timestamps else 0,
        "span_ms": (
            (timestamps[-1] - timestamps[0]) / scale if len(timestamps) > 1 else 0.0
        ),
        "interval_ms": {
            "mean": statistics.fmean(gaps) if gaps else 0.0,
            "p50": percentile(ordered, 0.50),
            "p95": percentile(ordered, 0.95),
            "p99": percentile(ordered, 0.99),
            "max": ordered[-1] if ordered else 0.0,
        },
        "gaps_over_ms": {
            "20": sum(value > 20.0 for value in gaps),
            "50": sum(value > 50.0 for value in gaps),
            "100": sum(value > 100.0 for value in gaps),
            "300": sum(value > 300.0 for value in gaps),
        },
        "top_gaps": top,
    }


def inspect_stream(path: Path) -> dict[str, object]:
    timestamps: list[int] = []
    samples = 0
    payload_bytes = 0
    time_type_counts: dict[str, int] = {}
    data_type_counts: dict[str, int] = {}
    malformed = 0
    with path.open("rb") as stream:
        raw_header = stream.read(STREAM_HEADER.size)
        if len(raw_header) != STREAM_HEADER.size:
            raise ValueError(f"{path}: truncated stream header")
        (
            magic,
            version,
            header_size,
            start_unix_ns,
            start_steady_ns,
            record_count,
            _,
        ) = STREAM_HEADER.unpack(raw_header)
        if magic != STREAM_MAGIC or version != 1 or header_size != 40:
            raise ValueError(f"{path}: unsupported stream header")

        while True:
            raw_record = stream.read(RECORD_HEADER.size)
            if not raw_record:
                break
            if len(raw_record) != RECORD_HEADER.size:
                malformed += 1
                break
            fields = RECORD_HEADER.unpack(raw_record)
            (
                record_magic,
                record_version,
                record_header_size,
                record_bytes,
                _handle,
                _dev_type,
                _packet_version,
                data_type,
                time_type,
                _frame_count,
                _flags,
                dot_num,
                _udp_count,
                _time_interval,
                _packet_length,
                _reserved,
                _crc32,
                payload_size,
                sensor_timestamp_ns,
                _receive_steady_ns,
                _receive_unix_ns,
            ) = fields
            if (
                record_magic != RECORD_MAGIC
                or record_version != 1
                or record_header_size != RECORD_HEADER.size
                or record_bytes != RECORD_HEADER.size + payload_size
            ):
                malformed += 1
                break
            payload = stream.read(payload_size)
            if len(payload) != payload_size:
                malformed += 1
                break
            timestamps.append(int(sensor_timestamp_ns))
            samples += dot_num
            payload_bytes += payload_size
            time_type_counts[str(time_type)] = time_type_counts.get(str(time_type), 0) + 1
            data_type_counts[str(data_type)] = data_type_counts.get(str(data_type), 0) + 1

    result = timing_stats(timestamps, scale=1.0e6)
    result.update(
        {
            "path": str(path),
            "file_bytes": path.stat().st_size,
            "declared_records": record_count,
            "samples": samples,
            "payload_bytes": payload_bytes,
            "malformed_records": malformed,
            "start_unix_ns": start_unix_ns,
            "start_steady_ns": start_steady_ns,
            "time_type_counts": time_type_counts,
            "data_type_counts": data_type_counts,
        }
    )
    return result


def parse_udp_destination_ports(pcap: Path) -> dict[int, list[float]]:
    ports: dict[int, list[float]] = {}
    with pcap.open("rb") as stream:
        header = stream.read(24)
        if len(header) != 24:
            raise ValueError("truncated PCAP header")
        magic = struct.unpack("<I", header[:4])[0]
        if magic == 0xA1B2C3D4:
            fraction_scale = 1.0e6
        elif magic == 0xA1B23C4D:
            fraction_scale = 1.0e9
        else:
            raise ValueError(f"unsupported PCAP magic 0x{magic:08x}")
        link_type = struct.unpack("<I", header[20:24])[0]
        if link_type != 1:
            raise ValueError(f"unsupported PCAP link type {link_type}")

        while True:
            packet_header = stream.read(16)
            if not packet_header:
                break
            if len(packet_header) != 16:
                raise ValueError("truncated PCAP packet header")
            seconds, fraction, included_length, _ = struct.unpack(
                "<IIII", packet_header
            )
            frame = stream.read(included_length)
            if len(frame) != included_length:
                raise ValueError("truncated PCAP packet")
            if len(frame) < 34 or frame[12:14] != b"\x08\x00":
                continue
            ip_offset = 14
            ip = frame[ip_offset:]
            version_ihl = ip[0]
            if version_ihl >> 4 != 4:
                continue
            ip_header_length = (version_ihl & 0x0F) * 4
            protocol = ip[9]
            if protocol != 17:
                continue
            udp_offset = ip_offset + ip_header_length
            if len(frame) < udp_offset + 8:
                continue
            destination_port = struct.unpack(">H", frame[udp_offset + 2 : udp_offset + 4])[0]
            timestamp = seconds + fraction / fraction_scale
            ports.setdefault(destination_port, []).append(timestamp)
    return ports


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--points", required=True, type=Path)
    parser.add_argument("--imu", required=True, type=Path)
    parser.add_argument("--pcap", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    report: dict[str, object] = {
        "schema": "livox-record-analysis-v1",
        "points": inspect_stream(args.points),
        "imu": inspect_stream(args.imu),
    }
    if args.pcap:
        ports = parse_udp_destination_ports(args.pcap)
        report["pcap"] = {
            "path": str(args.pcap),
            "ports": {
                str(port): timing_stats(timestamps, scale=1.0e-3)
                for port, timestamps in sorted(ports.items())
            },
        }

    rendered = json.dumps(report, indent=2)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered + "\n", encoding="utf-8")
    print(rendered)


if __name__ == "__main__":
    main()
