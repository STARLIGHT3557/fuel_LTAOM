#!/usr/bin/env python3
"""Accumulate a dense world-frame PCD for merged_map.pcd.

Faster-LIO keeps only every third input point (``point_filter_num: 3``) before
publishing ``/laserMapping/cloud_registered_body``.  FUEL's map_ros therefore
accumulates only about one third of the raw Gazebo MID360 points into
``merged_map.pcd``.  This node separately transforms the raw Gazebo cloud using
the same odometry pose and lidar extrinsic as FUEL, accumulates every valid
point, and writes the same XYZ binary PCD path at ``/save_occ_map``.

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

    chunks = []
    total_points = 0
    lock = threading.Lock()

    if session == "load" and pcd_path and os.path.isfile(pcd_path):
        try:
            prior = read_pcd_xyz(pcd_path)
        except Exception as error:  # noqa: BLE001 - keep node alive on bad prior
            rospy.logwarn("dense_pcd_accumulator: failed to load prior PCD %s: %s",
                          pcd_path, error)
        else:
            if prior.size:
                chunks.append(prior)
                total_points = int(prior.shape[0])
                rospy.loginfo("dense_pcd_accumulator: loaded prior PCD %s (%d points)",
                              pcd_path, total_points)
    elif session == "load":
        rospy.logwarn("dense_pcd_accumulator: prior PCD not found: %s", pcd_path)

    def cloud_odom_callback(cloud_msg, odom_msg):
        nonlocal total_points
        if expected_frame and cloud_msg.header.frame_id and \
                cloud_msg.header.frame_id != expected_frame:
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
        with lock:
            chunks.append(points_world)
            total_points += int(points_world.shape[0])
            count = total_points
        if count // 500000 != (count - points_world.shape[0]) // 500000:
            rospy.loginfo("dense_pcd_accumulator: %d points accumulated", count)

    def save_callback(_msg):
        if not pcd_path:
            rospy.logwarn("dense_pcd_accumulator: pcd_path is empty; not saving")
            return
        with lock:
            if not chunks:
                rospy.logwarn("dense_pcd_accumulator: no points collected; skipping save")
                return
            points = np.concatenate(chunks, axis=0) if len(chunks) > 1 else chunks[0]
        try:
            write_pcd_xyz(pcd_path, points)
        except Exception as error:  # noqa: BLE001 - report and preserve old file
            rospy.logerr("dense_pcd_accumulator: failed to save %s: %s",
                         pcd_path, error)
            return
        rospy.loginfo("dense_pcd_accumulator: saved dense merged PCD %s (%d points)",
                      pcd_path, int(points.shape[0]))

    cloud_sub = Subscriber(cloud_topic, PointCloud2)
    odom_sub = Subscriber(odom_topic, Odometry)
    sync = ApproximateTimeSynchronizer(
        [cloud_sub, odom_sub], queue_size=20, slop=sync_slop)
    sync.registerCallback(cloud_odom_callback)
    rospy.Subscriber(save_topic, Empty, save_callback, queue_size=2)
    rospy.loginfo(
        "dense_pcd_accumulator: session=%s cloud=%s odom=%s -> %s",
        session, cloud_topic, odom_topic, pcd_path)
    rospy.spin()


if __name__ == "__main__":
    main()
