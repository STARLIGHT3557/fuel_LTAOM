#!/usr/bin/env python3
"""Pure-helper tests for the dense merged_map.pcd accumulator."""

import importlib.util
import math
from pathlib import Path
import struct
import tempfile
import unittest

import numpy as np

PACKAGE = Path(__file__).resolve().parents[1]
SCRIPT = PACKAGE / "scripts" / "dense_pcd_accumulator.py"


def load_module():
    spec = importlib.util.spec_from_file_location("dense_pcd_accumulator", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class DensePcdAccumulatorTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module = load_module()

    def test_quaternion_rotation_matches_half_turn(self):
        r = self.module.quaternion_to_rotation_matrix(
            (math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4)))
        np.testing.assert_allclose(r, [[0.0, -1.0, 0.0],
                                       [1.0, 0.0, 0.0],
                                       [0.0, 0.0, 1.0]], atol=1e-7)

    def test_transform_applies_lidar_extrinsic_and_odom_rotation(self):
        points = np.array([[1.0, 0.0, 0.0]], dtype=np.float32)
        q = (math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4))
        rotation = np.eye(3).reshape(-1).tolist()
        transformed = self.module.transform_points(
            points, (10.0, 2.0, 1.0), q, (0.5, 0.0, 0.0), rotation)
        # body = (1.5, 0, 0); 90 deg yaw -> world delta = (0, 1.5, 0)
        np.testing.assert_allclose(transformed[0], [10.0, 3.5, 1.0], atol=1e-6)

    def test_transform_filters_min_range_and_nonfinite_points(self):
        points = np.array([[0.1, 0.0, 0.0], [2.0, 0.0, 0.0], [np.nan, 0.0, 0.0]])
        transformed = self.module.transform_points(
            points, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0), [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            min_range=0.6)
        np.testing.assert_allclose(transformed, [[2.0, 0.0, 0.0]])

    def test_write_and_read_pcd_xyz_roundtrip(self):
        points = np.array([[1.5, -2.0, 3.25], [4.0, 5.0, 6.0]], dtype=np.float32)
        with tempfile.TemporaryDirectory() as directory:
            path = str(Path(directory) / "merged.pcd")
            self.module.write_pcd_xyz(path, points)
            loaded = self.module.read_pcd_xyz(path)
        np.testing.assert_allclose(loaded, points)

    def test_extract_xyz_fields_reads_float32_pointcloud2(self):
        class Field:
            def __init__(self, name, offset):
                self.name = name
                self.offset = offset
                self.datatype = 7
                self.count = 1

        class Msg:
            fields = [Field("x", 0), Field("y", 4), Field("z", 8)]
            point_step = 12
            is_bigendian = False
            data = struct.pack("<fff", 1.0, 2.0, 3.0) + struct.pack("<fff", -1.0, -2.0, -3.0)

        points = self.module.extract_xyz_fields(Msg())
        np.testing.assert_allclose(points, [[1.0, 2.0, 3.0], [-1.0, -2.0, -3.0]])


if __name__ == "__main__":
    unittest.main()
