#!/usr/bin/env python3
"""Accumulate a dense world-frame PCD for merged_map.pcd.

Faster-LIO keeps only every third input point (``point_filter_num: 3``) before
publishing ``/laserMapping/cloud_registered_body``.  This node separately
transforms the raw Gazebo cloud using the same odometry pose and lidar extrinsic
as FUEL and accumulates it into ``merged_map.pcd`` at ``/save_occ_map``.

Raw frames are accumulated with a voxel-grid filter (default leaf 0.1 m) and
periodic compaction so the file stays bounded instead of growing with every
flight.  When ``skip_known_cloud`` is enabled, frames whose endpoints (and
sampled ray points) only touch already-known occupancy voxels are not appended,
so repeated mapping of known regions cannot create ghost walls in the PCD.

Only ``merged_map.pcd`` is affected; FUEL's occupancy map, LTAOM's prior maps
and all Faster-LIO point clouds keep using their existing inputs.
"""

import os
import threading

import numpy as np


def quaternion_to_rotation_matrix(quaternion):
    """Return the 3x3 rotation matrix for a (w, x, y, z) quaternion.

    Returns ``None`` for a non-finite or near-zero quaternion.
    """
    w, x, y, z = (float(v) for v in quaternion)
    norm = (w * w + x * x + y * y + z * z) ** 0.5
    if not np.isfinite(norm) or norm < 1e-6:
        return None
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float64)


def transform_points(points, odom_position, odom_quaternion,
                     cloud_translation, cloud_rotation, min_range=0.0):
    """Transform lidar-frame points into the odometry world frame.

    Matches fuel_bridge: ``body = cloud_translation + cloud_rotation * p`` and
    ``world = odom_position + R_wb * body``.  Points closer than ``min_range``
    to the lidar origin are discarded, again matching fuel_bridge's mapping
    input filter.
    """
    p = np.asarray(points, dtype=np.float64)
    if p.size == 0:
        return np.empty((0, 3), dtype=np.float32)

    finite = np.isfinite(p).all(axis=1)
    p = p[finite]
    if p.size == 0:
        return np.empty((0, 3), dtype=np.float32)

    if min_range > 0.0:
        keep = (p * p).sum(axis=1) >= float(min_range) ** 2
        p = p[keep]
        if p.size == 0:
            return np.empty((0, 3), dtype=np.float32)

    r_wb = quaternion_to_rotation_matrix(odom_quaternion)
    if r_wb is None:
        return np.empty((0, 3), dtype=np.float32)

    r_cl = np.asarray(cloud_rotation, dtype=np.float64).reshape(3, 3)
    t_cl = np.asarray(cloud_translation, dtype=np.float64).reshape(3)
    t_wb = np.asarray(odom_position, dtype=np.float64).reshape(3)
    if not (np.isfinite(r_cl).all() and np.isfinite(t_cl).all() and
            np.isfinite(t_wb).all()):
        return np.empty((0, 3), dtype=np.float32)

    body = p @ r_cl.T + t_cl
    world = body @ r_wb.T + t_wb
    return world.astype(np.float32)


def extract_xyz_fields(msg):
    """Extract an (N, 3) float32 array from a PointCloud2 message buffer."""
    offsets = {}
    formats = {}
    for field in msg.fields:
        if field.name not in ("x", "y", "z"):
            continue
        if field.datatype == 7:       # sensor_msgs/PointField.FLOAT32
            fmt = "f4"
        elif field.datatype == 8:     # sensor_msgs/PointField.FLOAT64
            fmt = "f8"
        else:
            return np.empty((0, 3), dtype=np.float32)
        offsets[field.name] = field.offset
        formats[field.name] = fmt
    if len(offsets) != 3:
        return np.empty((0, 3), dtype=np.float32)

    point_step = int(msg.point_step)
    if point_step <= 0:
        return np.empty((0, 3), dtype=np.float32)
    count = len(msg.data) // point_step
    if count <= 0:
        return np.empty((0, 3), dtype=np.float32)

    byteorder = ">" if getattr(msg, "is_bigendian", False) else "<"
    dtype = np.dtype({
        "names": ["x", "y", "z"],
        "formats": [byteorder + formats["x"], byteorder + formats["y"],
                    byteorder + formats["z"]],
        "offsets": [offsets["x"], offsets["y"], offsets["z"]],
        "itemsize": point_step,
    })
    arr = np.frombuffer(msg.data, dtype=dtype, count=count)
    pts = np.empty((count, 3), dtype=np.float32)
    pts[:, 0] = arr["x"]
    pts[:, 1] = arr["y"]
    pts[:, 2] = arr["z"]
    return pts


def write_pcd_xyz(path, points):
    """Write an XYZ binary PCD atomically, matching map_ros output format."""
    arr = np.ascontiguousarray(points, dtype="<f4")
    if arr.ndim != 2 or arr.shape[1] != 3:
        raise ValueError("points must be an (N, 3) array")
    if not np.isfinite(arr).all():
        arr = arr[np.isfinite(arr).all(axis=1)]

    parent = os.path.dirname(path)
    if parent:
        os.makedirs(parent, exist_ok=True)
    temporary_path = path + ".tmp"
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        "WIDTH {width}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        "POINTS {width}\n"
        "DATA binary\n"
    ).format(width=arr.shape[0])
    with open(temporary_path, "wb") as stream:
        stream.write(header.encode("ascii"))
        stream.write(arr.tobytes())
    os.replace(temporary_path, path)


def read_pcd_xyz(path):
    """Read x/y/z columns from an ASCII or binary PCD file."""
    header = {}
    header_lines = 0
    with open(path, "rb") as stream:
        while True:
            line = stream.readline()
            if not line:
                raise ValueError("truncated PCD header: " + path)
            header_lines += 1
            if line.startswith(b"#") or not line.strip():
                continue
            parts = line.decode("ascii", errors="ignore").split()
            if not parts:
                continue
            if parts[0] == "DATA":
                header["DATA"] = parts[1].lower()
                break
            header[parts[0]] = parts[1:]

        fields = header.get("FIELDS", [])
        if not all(name in fields for name in ("x", "y", "z")):
            raise ValueError("PCD lacks x/y/z fields: " + path)
        sizes = [int(v) for v in header.get("SIZE", [])]
        types = header.get("TYPE", [])
        counts = [int(v) for v in header.get("COUNT", ["1"] * len(fields))]
        point_count = int(header["POINTS"][0])
        if len(sizes) != len(fields) or len(types) != len(fields):
            raise ValueError("invalid PCD field description: " + path)

        field_offsets = {}
        offset = 0
        item_size = 0
        for name, size, type_code, count in zip(fields, sizes, types, counts):
            if name in ("x", "y", "z"):
                field_offsets[name] = (offset, size, type_code)
            offset += size * count
        item_size = offset

        if header["DATA"] == "binary":
            data = stream.read(point_count * item_size)
            formats = []
            offsets = []
            for name in ("x", "y", "z"):
                _, size, type_code = field_offsets[name]
                if type_code != "F" or size not in (4, 8):
                    raise ValueError("unsupported PCD coordinate type: " + path)
                formats.append("<f4" if size == 4 else "<f8")
                offsets.append(field_offsets[name][0])
            dtype = np.dtype({
                "names": ["x", "y", "z"],
                "formats": formats,
                "offsets": offsets,
                "itemsize": item_size,
            })
            arr = np.frombuffer(data, dtype=dtype, count=point_count)
            pts = np.empty((point_count, 3), dtype=np.float32)
            pts[:, 0] = arr["x"]
            pts[:, 1] = arr["y"]
            pts[:, 2] = arr["z"]
            return pts

        if header["DATA"] == "ascii":
            columns = [fields.index(name) for name in ("x", "y", "z")]
            rows = []
            for line in stream:
                parts = line.split()
                if not parts:
                    continue
                rows.append([float(parts[index]) for index in columns])
            return np.asarray(rows, dtype=np.float32).reshape(-1, 3)

        raise ValueError("unsupported PCD DATA mode: " + header["DATA"])


def voxel_downsample(points, leaf):
    """Voxel-grid downsample an (N, 3) cloud, averaging points per voxel."""
    p = np.asarray(points, dtype=np.float32)
    if p.ndim != 2 or p.shape[1] != 3:
        return np.empty((0, 3), dtype=np.float32)
    if p.size == 0 or leaf <= 0.0:
        return p
    finite = np.isfinite(p).all(axis=1)
    p = p[finite]
    if p.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    idx = np.floor(p.astype(np.float64) / float(leaf)).astype(np.int64)
    idx -= idx.min(axis=0)
    dims = idx.max(axis=0) + 1
    keys = (idx[:, 0] * dims[1] + idx[:, 1]) * dims[2] + idx[:, 2]
    _, inverse = np.unique(keys, return_inverse=True)
    counts = np.bincount(inverse).astype(np.float64)
    out = np.empty((len(counts), 3), dtype=np.float32)
    for axis in range(3):
        sums = np.bincount(inverse, weights=p[:, axis].astype(np.float64))
        out[:, axis] = (sums / counts).astype(np.float32)
    return out


def load_known_grid(path, resolution, p_min=0.12):
    """Load occ_map.bin into (known bool grid, origin, resolution) or None.

    Occupancy values below ``logit(p_min) - 1e-3`` are UNKNOWN in SDFMap.
    """
    if not path or not os.path.isfile(path):
        return None
    import struct

    with open(path, "rb") as stream:
        dims = struct.unpack("3i", stream.read(12))
        origin = struct.unpack("3d", stream.read(24))
        count = int(dims[0]) * int(dims[1]) * int(dims[2])
        occupancy = np.fromfile(stream, dtype="<f8", count=count)
    if occupancy.size != count:
        raise ValueError("truncated occupancy map: " + path)
    p_min = min(max(float(p_min), 1e-6), 1.0 - 1e-6)
    unknown_threshold = np.log(p_min / (1.0 - p_min)) - 1e-3
    grid = (occupancy.reshape(dims) >= unknown_threshold)
    return grid, np.asarray(origin, dtype=np.float64), float(resolution)


def make_known_grid(origin, resolution, map_size):
    """Create an all-unknown known grid for save/fresh sessions."""
    dims = [int(np.ceil(float(size) / resolution)) for size in map_size]
    return np.zeros(tuple(dims), dtype=bool), np.asarray(origin, dtype=np.float64), float(resolution)


def _voxel_indices(points, origin, resolution, dims):
    idx = np.floor((points.astype(np.float64) - origin) / resolution).astype(np.int64)
    in_bounds = ((idx >= 0) & (idx < np.asarray(dims, dtype=np.int64))).all(axis=1)
    return idx, in_bounds


def frame_touches_unknown(points_world, sensor_world, known, resolution,
                          ray_fractions=(0.25, 0.5, 0.75, 1.0), stride=1):
    """True when any probed endpoint or ray sample lies in an UNKNOWN voxel.

    Out-of-map samples are ignored (not treated as new information).
    """
    if known is None:
        return True
    grid, origin, _ = known
    if resolution <= 0.0 or not np.isfinite(resolution):
        return True
    p = np.asarray(points_world, dtype=np.float64)
    if p.ndim != 2 or p.shape[1] != 3 or p.size == 0:
        return False
    if stride > 1:
        p = p[::stride]
    sensor = np.asarray(sensor_world, dtype=np.float64).reshape(1, 3)
    samples = [p]
    for fraction in ray_fractions:
        if fraction <= 0.0 or fraction > 1.0:
            continue
        samples.append(sensor + float(fraction) * (p - sensor))
    probe = np.concatenate(samples, axis=0)
    idx, in_bounds = _voxel_indices(probe, origin, resolution, grid.shape)
    if not in_bounds.any():
        return False
    idx = idx[in_bounds]
    return bool((~grid[idx[:, 0], idx[:, 1], idx[:, 2]]).any())


def mark_known(points_world, known, resolution):
    """Mark the voxels of accepted endpoints as known."""
    if known is None:
        return
    grid, origin, _ = known
    p = np.asarray(points_world, dtype=np.float64)
    if p.size == 0:
        return
    idx, in_bounds = _voxel_indices(p, origin, resolution, grid.shape)
    idx = idx[in_bounds]
    if idx.size:
        grid[idx[:, 0], idx[:, 1], idx[:, 2]] = True


def main():
    import rospy
    from message_filters import ApproximateTimeSynchronizer, Subscriber
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Empty

    rospy.init_node("dense_pcd_accumulator")
    cloud_topic = rospy.get_param("~cloud_topic", "/iris_0/mid360/points")
    odom_topic = rospy.get_param("~odom_topic", "/sim/lio/odom")
    save_topic = rospy.get_param("~save_topic", "/save_occ_map")
    session = rospy.get_param("~session", "save")
    pcd_path = rospy.get_param("~pcd_path", "")
    occ_map_path = rospy.get_param("~occ_map_path", "")
    voxel_leaf = float(rospy.get_param("~voxel_leaf", 0.1))
    compact_max_points = int(rospy.get_param("~compact_max_points", 10000000))
    skip_known_cloud = bool(rospy.get_param("~skip_known_cloud", False))
    probe_stride = int(rospy.get_param("~probe_stride", 4))
    map_resolution = float(rospy.get_param("~map_resolution", 0.2))
    p_min = float(rospy.get_param("~p_min", 0.12))
    cloud_translation = rospy.get_param("~cloud_translation", [0.0, 0.0, 0.0])
    cloud_rotation = rospy.get_param(
        "~cloud_rotation", [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])
    min_range = float(rospy.get_param("~min_range", 0.0))
    sync_slop = float(rospy.get_param("~sync_slop", 0.05))
    expected_frame = rospy.get_param("~cloud_frame", "")

    if session == "fresh":
        rospy.loginfo("dense_pcd_accumulator: session=fresh; no PCD load/save")
        rospy.spin()
        return
    if compact_max_points <= 0:
        compact_max_points = 10000000
    if probe_stride < 1:
        probe_stride = 1
    if voxel_leaf < 0.0:
        voxel_leaf = 0.0

    chunks = []
    total_points = 0
    lock = threading.Lock()
    known = None

    if session == "load":
        if occ_map_path and os.path.isfile(occ_map_path):
            try:
                known = load_known_grid(occ_map_path, map_resolution, p_min)
            except Exception as error:  # noqa: BLE001 - keep node alive
                rospy.logwarn("dense_pcd_accumulator: failed to load known map %s: %s",
                              occ_map_path, error)
        else:
            map_size = rospy.get_param("~map_size", [80.0, 64.0, 6.0])
            ground = float(rospy.get_param("~map_ground_height", -1.0))
            origin = [-0.5 * float(map_size[0]), -0.5 * float(map_size[1]), ground]
            known = make_known_grid(origin, map_resolution, map_size)
            rospy.logwarn("dense_pcd_accumulator: occupancy map missing; starting with empty known grid")

        if pcd_path and os.path.isfile(pcd_path):
            try:
                prior = read_pcd_xyz(pcd_path)
            except Exception as error:  # noqa: BLE001 - keep node alive on bad prior
                rospy.logwarn("dense_pcd_accumulator: failed to load prior PCD %s: %s",
                              pcd_path, error)
            else:
                before = int(prior.shape[0])
                prior = voxel_downsample(prior, voxel_leaf)
                if prior.size:
                    chunks.append(prior)
                    total_points = int(prior.shape[0])
                    rospy.loginfo(
                        "dense_pcd_accumulator: loaded prior PCD %s (%d -> %d points, leaf %.3f)",
                        pcd_path, before, total_points, voxel_leaf)
        elif pcd_path:
            rospy.logwarn("dense_pcd_accumulator: prior PCD not found: %s", pcd_path)
    else:
        map_size = rospy.get_param("~map_size", [80.0, 64.0, 6.0])
        ground = float(rospy.get_param("~map_ground_height", -1.0))
        origin = [-0.5 * float(map_size[0]), -0.5 * float(map_size[1]), ground]
        if skip_known_cloud:
            known = make_known_grid(origin, map_resolution, map_size)

    def compact_locked():
        nonlocal chunks, total_points
        if total_points <= 0 or not chunks:
            return
        merged = np.concatenate(chunks, axis=0) if len(chunks) > 1 else chunks[0]
        merged = voxel_downsample(merged, voxel_leaf)
        chunks = [merged]
        total_points = int(merged.shape[0])

    def cloud_odom_callback(cloud_msg, odom_msg):
        nonlocal total_points
        if expected_frame and cloud_msg.header.frame_id and                 cloud_msg.header.frame_id != expected_frame:
            rospy.logwarn_throttle(
                2.0, "dense_pcd_accumulator: cloud frame '%s' != '%s'",
                cloud_msg.header.frame_id, expected_frame)
            return
        pose = odom_msg.pose.pose
        points_lidar = extract_xyz_fields(cloud_msg)
        if points_lidar.size == 0:
            return
        points_world = transform_points(
            points_lidar,
            (pose.position.x, pose.position.y, pose.position.z),
            (pose.orientation.w, pose.orientation.x,
             pose.orientation.y, pose.orientation.z),
            cloud_translation, cloud_rotation, min_range)
        if points_world.size == 0:
            return

        if skip_known_cloud and known is not None:
            r_wb = quaternion_to_rotation_matrix(
                (pose.orientation.w, pose.orientation.x,
                 pose.orientation.y, pose.orientation.z))
            t_cl = np.asarray(cloud_translation, dtype=np.float64).reshape(3)
            t_wb = np.asarray((pose.position.x, pose.position.y,
                               pose.position.z), dtype=np.float64)
            sensor_world = t_wb + (r_wb.dot(t_cl) if r_wb is not None else 0.0)
            if not frame_touches_unknown(points_world, sensor_world, known,
                                         map_resolution, stride=probe_stride):
                rospy.loginfo_throttle(
                    10.0, "dense_pcd_accumulator: skipped cloud in already-known region")
                return
            mark_known(points_world, known, map_resolution)

        with lock:
            chunks.append(points_world)
            total_points += int(points_world.shape[0])
            if total_points >= compact_max_points:
                compact_locked()
        rospy.loginfo_throttle(5.0, "dense_pcd_accumulator: %d points accumulated", total_points)

    def save_callback(_msg):
        if not pcd_path:
            rospy.logwarn("dense_pcd_accumulator: pcd_path is empty; not saving")
            return
        with lock:
            if not chunks:
                rospy.logwarn("dense_pcd_accumulator: no points collected; skipping save")
                return
            points = np.concatenate(chunks, axis=0) if len(chunks) > 1 else chunks[0]
            points = voxel_downsample(points, voxel_leaf)
        try:
            write_pcd_xyz(pcd_path, points)
        except Exception as error:  # noqa: BLE001 - report and preserve old file
            rospy.logerr("dense_pcd_accumulator: failed to save %s: %s",
                         pcd_path, error)
            return
        rospy.loginfo("dense_pcd_accumulator: saved dense merged PCD %s (%d points, leaf %.3f)",
                      pcd_path, int(points.shape[0]), voxel_leaf)

    cloud_sub = Subscriber(cloud_topic, PointCloud2)
    odom_sub = Subscriber(odom_topic, Odometry)
    sync = ApproximateTimeSynchronizer(
        [cloud_sub, odom_sub], queue_size=20, slop=sync_slop)
    sync.registerCallback(cloud_odom_callback)
    rospy.Subscriber(save_topic, Empty, save_callback, queue_size=2)
    rospy.loginfo(
        "dense_pcd_accumulator: session=%s cloud=%s odom=%s -> %s (leaf=%.3f skip_known=%d)",
        session, cloud_topic, odom_topic, pcd_path, voxel_leaf, int(skip_known_cloud))
    rospy.spin()


if __name__ == "__main__":
    main()
