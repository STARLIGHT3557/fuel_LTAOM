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

    def test_voxel_downsample_averages_points_inside_same_voxel(self):
        points = np.array([[0.01, 0.02, 0.03],
                           [0.07, 0.06, 0.05],
                           [0.31, 0.02, 0.03]], dtype=np.float32)
        down = self.module.voxel_downsample(points, 0.1)
        self.assertEqual(down.shape, (2, 3))
        np.testing.assert_allclose(down[0], [0.04, 0.04, 0.04], atol=1e-5)

    def test_voxel_downsample_empty_and_invalid_leaf(self):
        empty = self.module.voxel_downsample(np.empty((0, 3), dtype=np.float32), 0.1)
        self.assertEqual(empty.shape, (0, 3))
        points = np.array([[1.0, 2.0, 3.0]], dtype=np.float32)
        np.testing.assert_allclose(
            self.module.voxel_downsample(points, 0.0), points)

    def test_frame_touches_unknown_only_for_unknown_voxels(self):
        grid = np.ones((10, 10, 10), dtype=bool)
        origin = np.array([0.0, 0.0, 0.0])
        known = (grid, origin, 0.2)
        points = np.array([[1.0, 1.0, 1.0]], dtype=np.float32)
        sensor = np.array([0.5, 0.5, 0.5])
        self.assertFalse(self.module.frame_touches_unknown(
            points, sensor, known, 0.2))
        grid[5, 5, 5] = False
        self.assertTrue(self.module.frame_touches_unknown(
            points, sensor, known, 0.2))
        # Out-of-map points do not count as unknown.
        far = np.array([[50.0, 50.0, 50.0]], dtype=np.float32)
        self.assertFalse(self.module.frame_touches_unknown(
            far, sensor, known, 0.2))

    def test_mark_known_updates_endpoint_voxels(self):
        grid = np.zeros((10, 10, 10), dtype=bool)
        known = (grid, np.array([0.0, 0.0, 0.0]), 0.2)
        points = np.array([[1.0, 1.0, 1.0]], dtype=np.float32)
        self.module.mark_known(points, known, 0.2)
        self.assertTrue(grid[5, 5, 5])

    def test_load_known_grid_reads_occupancy_threshold(self):
        with tempfile.TemporaryDirectory() as directory:
            path = str(Path(directory) / "occ_map.bin")
            dims = (2, 2, 2)
            origin = (-1.0, -1.0, -1.0)
            # logit(0.12)-0.01 is unknown, anything above threshold is known.
            unknown = math.log(0.12 / 0.88) - 0.01
            values = np.array([unknown, 0.0, 1.386, 2.0, unknown, 0.0, 0.5, 1.0])
            with open(path, "wb") as stream:
                stream.write(struct.pack("<3i", *dims))
                stream.write(struct.pack("<3d", *origin))
                stream.write(values.astype("<f8").tobytes())
            grid, loaded_origin, resolution = self.module.load_known_grid(path, 0.2)
        self.assertEqual(grid.shape, dims)
        self.assertEqual(grid.dtype, bool)
        self.assertEqual(int(grid.sum()), 6)
        np.testing.assert_allclose(loaded_origin, origin)
        self.assertEqual(resolution, 0.2)


if __name__ == "__main__":
    unittest.main()
