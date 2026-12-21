#!/usr/bin/env python3
"""Bridge the instantaneous Gazebo MID360 cloud to Faster-LIO's Livox contract.

The bundled Gazebo plugin (src/mid360_plugin.cpp) publishes sensor_msgs/PointCloud2
with x/y/z only.  Faster-LIO's AVIA path subscribes to
``livox_ros_driver/CustomMsg`` and rejects every point unless:

* ``line < preprocess/scan_line`` (4 for the MID360 config);
* ``(tag & 0x30) == 0x00`` or ``0x10``;
* the point is beyond ``blind`` and differs from its predecessor.

The Gazebo sensor is an instantaneous parallel-ray snapshot: all rays share one
physics state.  Fabricating a 100 ms per-point scan clock would claim motion
distortion that the simulator never generated and make undistortion *less*
correct.  ``offset_time`` therefore defaults to zero (a global-shutter scan);
SyncPackages treats a zero-length scan as ending at the message timestamp.
Set ``point_time_spread`` > 0 only when a future plugin advances rays over time.

ROS imports stay inside main() so the pure record builder is unit-testable
without a sourced ROS workspace.
"""

import math


def point_records(xyz, scan_lines=4, blind=0.4, spread_seconds=0.0,
                  reflectivity=100):
    """Convert an iterable of xyz triples into Livox point field tuples.

    Returns a list of ``(x, y, z, reflectivity, tag, line, offset_ns)``.
    ``tag`` is 0x00 (normal Livox point) and ``line`` stays within
    ``scan_lines``, matching the AVIA validity gate in
    faster-lio/src/pointcloud_preprocess.cc.
    """
    if scan_lines <= 0:
        raise ValueError("scan_lines must be positive")
    if blind < 0:
        raise ValueError("blind must be non-negative")
    if spread_seconds < 0:
        raise ValueError("spread_seconds must be non-negative")

    blind_sq = blind * blind
    raw = []
    for index, point in enumerate(xyz):
        try:
            x, y, z = float(point[0]), float(point[1]), float(point[2])
        except (TypeError, IndexError, ValueError):
            continue
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            continue
        if x * x + y * y + z * z <= blind_sq:
            continue
        raw.append((x, y, z))

    count = len(raw)
    spread_ns = int(round(spread_seconds * 1e9))
    records = []
    for index, (x, y, z) in enumerate(raw):
        if spread_ns > 0 and count > 1:
            offset_ns = int(index * spread_ns / (count - 1))
        else:
            offset_ns = 0
        records.append((x, y, z, reflectivity, 0x00, index % scan_lines,
                        offset_ns))
    return records


def timebase_ns(stamp):
    """ROS Time -> uint64 nanoseconds without relying on to_nsec() availability."""
    return int(stamp.secs) * 1_000_000_000 + int(stamp.nsecs)


def main():
    import rospy
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs import point_cloud2
    from livox_ros_driver.msg import CustomMsg, CustomPoint

    input_topic = rospy.get_param("~input_topic", "/iris_0/mid360/points")
    output_topic = rospy.get_param("~output_topic", "/sim/livox/lidar")
    scan_lines = int(rospy.get_param("~scan_lines", 4))
    blind = float(rospy.get_param("~blind", 0.4))
    spread_seconds = float(rospy.get_param("~point_time_spread", 0.0))

    pub = rospy.Publisher(output_topic, CustomMsg, queue_size=10)
    stats = {"received": 0, "published": 0, "dropped": 0}

    def cloud_callback(msg):
        xyz = point_cloud2.read_points(
            msg, field_names=("x", "y", "z"), skip_nans=True)
        records = point_records(
            xyz, scan_lines=scan_lines, blind=blind,
            spread_seconds=spread_seconds)
        stats["received"] += 1
        if not records:
            # AviaHandler sizes an index vector from point_num - 1; never send
            # an empty CustomMsg into that path.
            stats["dropped"] += 1
            rospy.logwarn_throttle(
                2.0, "sim_livox_bridge: no valid points (blind=%.2f m); "
                     "skipped empty frame", blind)
            return

        out = CustomMsg()
        out.header = msg.header
        out.timebase = timebase_ns(msg.header.stamp)
        out.point_num = len(records)
        out.lidar_id = 0
        out.points = []
        for x, y, z, intensity, tag, line, offset_ns in records:
            point = CustomPoint()
            point.x = x
            point.y = y
            point.z = z
            point.reflectivity = intensity
            point.tag = tag
            point.line = line
            point.offset_time = offset_ns
            out.points.append(point)
        pub.publish(out)
        stats["published"] += 1
        if stats["published"] == 1:
            rospy.loginfo(
                "sim_livox_bridge: first frame %d points on %s -> %s "
                "(line<%d, tag=0x00, offset_spread=%.3f s)",
                len(records), input_topic, output_topic, scan_lines,
                spread_seconds)
        elif stats["published"] % 100 == 0:
            rospy.loginfo_throttle(
                5.0, "sim_livox_bridge: %d frames published, last %d points",
                stats["published"], len(records))

    rospy.init_node("sim_livox_bridge")
    rospy.Subscriber(input_topic, PointCloud2, cloud_callback, queue_size=2)
    rospy.loginfo("sim_livox_bridge: %s -> livox_ros_driver/CustomMsg %s",
                  input_topic, output_topic)
    rospy.spin()


if __name__ == "__main__":
    main()
