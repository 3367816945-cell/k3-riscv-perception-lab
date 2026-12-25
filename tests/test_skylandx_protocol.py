import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

from skylandx_protocol import (  # noqa: E402
    POINTS_PER_PACKET,
    ImuSample,
    Point,
    SensorClock,
    pack_livox_cartesian_high,
    parse_imu_packet,
    parse_point_packet,
)


class SkylandxProtocolTests(unittest.TestCase):
    def test_point_packet_layout_and_round_trip(self):
        packet = bytearray(1380)
        struct.pack_into("<I", packet, 28, 0x91234567)
        expected = []
        for index in range(POINTS_PER_PACKET):
            point = Point(index * 1000 - 4000, -index * 125, 1500 + index, index, index % 3)
            expected.append(point)
            struct.pack_into("<iiiBB", packet, 36 + index * 14, *point)

        timestamp, points = parse_point_packet(bytes(packet))

        self.assertEqual(timestamp, 0x91234567)
        self.assertEqual(points, tuple(expected))
        self.assertEqual(pack_livox_cartesian_high(points), bytes(packet[36:]))
        self.assertEqual(len(pack_livox_cartesian_high(points)), 96 * 14)

    def test_imu_packet_layout(self):
        packet = bytearray(60)
        struct.pack_into("<I", packet, 28, 123456789)
        values = (0.01, -0.02, 0.03, 0.04, -0.05, 1.0)
        struct.pack_into("<6f", packet, 36, *values)

        timestamp, sample = parse_imu_packet(bytes(packet))

        self.assertEqual(timestamp, 123456789)
        for actual, expected in zip(sample.gyro_xyz_rad_s + sample.accel_xyz_g, values):
            self.assertAlmostEqual(actual, expected, places=6)
        self.assertTrue(sample.is_plausible())

    def test_shared_clock_unwraps_and_handles_out_of_order_packets(self):
        clock = SensorClock()
        self.assertEqual(clock.unwrap(0xFFFFFF00), 0xFFFFFF00)
        self.assertEqual(clock.unwrap(100), 0x100000064)
        self.assertEqual(clock.unwrap(0xFFFFFE00), 0xFFFFFE00)
        self.assertEqual(clock.unwrap(200), 0x1000000C8)

    def test_wrong_packet_length_is_rejected(self):
        with self.assertRaises(ValueError):
            parse_point_packet(b"\0" * 1379)
        with self.assertRaises(ValueError):
            parse_imu_packet(b"\0" * 59)


if __name__ == "__main__":
    unittest.main()
