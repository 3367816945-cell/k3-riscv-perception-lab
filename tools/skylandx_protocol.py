"""Wire-format parser for SkylandX C01 / RoboLidar V65 UDP packets.

The layout below was recovered from packets captured on the K3. It is kept
separate from the recorder so malformed UDP input never reaches the file
writer or the SLAM adapter.
"""

from __future__ import annotations

import struct
from typing import NamedTuple

POINT_PACKET_BYTES = 1380
IMU_PACKET_BYTES = 60
PACKET_HEADER_BYTES = 36
POINT_RECORD_BYTES = 14
POINTS_PER_PACKET = 96
TIMESTAMP_OFFSET = 28
TIMESTAMP_MASK = (1 << 32) - 1
HALF_WRAP = 1 << 31
FULL_WRAP = 1 << 32

_POINT = struct.Struct("<iiiBB")
_IMU = struct.Struct("<6f")
_TIMESTAMP = struct.Struct("<I")


class Point(NamedTuple):
    x_mm: int
    y_mm: int
    z_mm: int
    reflectivity: int
    tag: int


class ImuSample(NamedTuple):
    gyro_xyz_rad_s: tuple[float, float, float]
    accel_xyz_g: tuple[float, float, float]

    def is_plausible(self) -> bool:
        values = self.gyro_xyz_rad_s + self.accel_xyz_g
        return all(abs(value) < 100.0 for value in values)


def _raw_timestamp_ns(packet: bytes) -> int:
    return _TIMESTAMP.unpack_from(packet, TIMESTAMP_OFFSET)[0]


def parse_point_packet(packet: bytes) -> tuple[int, tuple[Point, ...]]:
    if len(packet) != POINT_PACKET_BYTES:
        raise ValueError(f"point packet must be {POINT_PACKET_BYTES} bytes")
    points = tuple(
        Point(*_POINT.unpack_from(packet, PACKET_HEADER_BYTES + index * POINT_RECORD_BYTES))
        for index in range(POINTS_PER_PACKET)
    )
    return _raw_timestamp_ns(packet), points


def parse_imu_packet(packet: bytes) -> tuple[int, ImuSample]:
    if len(packet) != IMU_PACKET_BYTES:
        raise ValueError(f"IMU packet must be {IMU_PACKET_BYTES} bytes")
    values = _IMU.unpack_from(packet, PACKET_HEADER_BYTES)
    sample = ImuSample(values[:3], values[3:])
    return _raw_timestamp_ns(packet), sample


def pack_livox_cartesian_high(points: tuple[Point, ...]) -> bytes:
    """Pack points in Livox's pack(1) CartesianHigh layout.

    Both wire formats are 14 bytes: three int32 millimetres followed by two
    uint8 fields. Keeping this conversion explicit prevents accidental
    struct padding from corrupting the replay stream.
    """

    return b"".join(_POINT.pack(*point) for point in points)


class SensorClock:
    """Map the sensor's wrapping 32-bit nanosecond counter to uint64."""

    def __init__(self) -> None:
        self._last: int | None = None

    def unwrap(self, raw_timestamp_ns: int) -> int:
        raw = raw_timestamp_ns & TIMESTAMP_MASK
        if self._last is None:
            value = raw
        else:
            delta = ((raw - (self._last & TIMESTAMP_MASK) + HALF_WRAP) & TIMESTAMP_MASK) - HALF_WRAP
            value = self._last + delta
        self._last = value
        return value
