#!/usr/bin/env python3
"""Contract tests for the Gazebo->Livox bridge and LIO twist relay.

These import only pure helpers; rospy/livox messages are imported inside main()
so the test runs with plain python3 (numpy optional for the relay math).
"""
import importlib.util
import math
from pathlib import Path
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
SCRIPTS = PACKAGE / "scripts"


def load(name, filename):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


bridge = load("sim_livox_bridge", "sim_livox_bridge.py")
relay = load("lio_odom_relay", "lio_odom_relay.py")


class PointRecordsTest(unittest.TestCase):
    def test_records_pass_faster_lio_avia_gate(self):
        xyz = [(1.0, 0.0, 0.0), (0.0, 2.0, 0.0), (0.0, 0.0, 3.0)]
        records = bridge.point_records(xyz, scan_lines=4, blind=0.4)
        self.assertEqual(len(records), 3)
        for x, y, z, intensity, tag, line, offset_ns in records:
            self.assertEqual(tag & 0x30, 0x00)       # AviaHandler accepts 0x00/0x10
            self.assertLess(line, 4)                 # line < preprocess/scan_line
            self.assertGreaterEqual(offset_ns, 0)
            self.assertEqual(intensity, 100)

    def test_blind_and_invalid_points_removed(self):
        xyz = [(0.1, 0.0, 0.0), (float("nan"), 1.0, 1.0), (2.0, 0.0, 0.0)]
        records = bridge.point_records(xyz, blind=0.4)
        self.assertEqual(len(records), 1)
        self.assertAlmostEqual(records[0][0], 2.0)

    def test_empty_cloud_returns_empty_for_caller_to_skip(self):
        # AviaHandler builds index vector of size point_num-1; zero must not be sent.
        self.assertEqual(bridge.point_records([], scan_lines=4), [])

    def test_zero_spread_is_instantaneous_snapshot(self):
        records = bridge.point_records([(1, 0, 0), (2, 0, 0)],
                                       spread_seconds=0.0)
        self.assertEqual([r[6] for r in records], [0, 0])

    def test_spread_is_monotonic_nanoseconds(self):
        xyz = [(float(i + 1), 0.0, 0.0) for i in range(4)]
        records = bridge.point_records(xyz, spread_seconds=0.1)
        offsets = [r[6] for r in records]
        self.assertEqual(offsets[0], 0)
        self.assertAlmostEqual(offsets[-1], 100_000_000, delta=1)
        self.assertTrue(all(b >= a for a, b in zip(offsets, offsets[1:])))

    def test_invalid_arguments_rejected(self):
        with self.assertRaises(ValueError):
            bridge.point_records([], scan_lines=0)
        with self.assertRaises(ValueError):
            bridge.point_records([], blind=-1.0)

    def test_timebase_ns(self):
        class Stamp:
            secs = 12
            nsecs = 345

        self.assertEqual(bridge.timebase_ns(Stamp()), 12_000_000_345)


class BodyVelocityTest(unittest.TestCase):
    def test_forward_motion_in_body_frame(self):
        q = (1.0, 0.0, 0.0, 0.0)
        v = relay.body_linear_velocity((0, 0, 0), q, (1.0, 0, 0), 0.1)
        self.assertAlmostEqual(v[0], 10.0, places=6)
        self.assertAlmostEqual(v[1], 0.0, places=6)
        self.assertAlmostEqual(v[2], 0.0, places=6)

    def test_world_velocity_rotated_by_current_heading(self):
        # Ry(+90deg): body X points along world -Z? Use a yaw about Z instead:
        # q = 90 deg yaw -> world +X motion is body -Y? Check R_wb^T e_x.
        half = math.sqrt(0.5)
        q = (half, 0.0, 0.0, half)  # w,x,y,z, yaw +90 about Z
        # 0.1 m over 0.1 s -> world velocity (1, 0, 0) m/s.
        v = relay.body_linear_velocity((0, 0, 0), q, (0.1, 0, 0), 0.1)
        # R_wb for yaw +90 maps body X to world +Y; world +X is body -Y.
        self.assertAlmostEqual(v[0], 0.0, places=6)
        self.assertAlmostEqual(v[1], -1.0, places=6)

    def test_invalid_dt_returns_zero(self):
        q = (1.0, 0.0, 0.0, 0.0)
        # dt == 0, negative, or a gap larger than 0.5 s must not produce velocity.
        for dt in (0.0, -0.1, 1.0):
            self.assertEqual(
                relay.body_linear_velocity((0, 0, 0), q, (1, 0, 0), dt),
                (0.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
