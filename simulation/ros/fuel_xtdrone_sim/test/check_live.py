#!/usr/bin/env python3
"""Read-only check of the running XTDrone sensor, localization and map input."""
import json
import math
import time
import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State


def main():
    rospy.init_node('fuel_xtdrone_check', anonymous=True)
    if not rospy.get_param('/fuel_xtdrone_simulation', False):
        raise RuntimeError('Expected the dedicated XTDrone simulation launch')
    if not rospy.get_param('/use_sim_time', False):
        raise RuntimeError('Simulation clock must be enabled')
    data = {}
    counts = {}
    subscribers = []
    topics = dict(raw=('/iris_0/mid360/points', PointCloud2),
                  cloud=('/fuel/cloud_world', PointCloud2),
                  sensor=('/fuel/sensor_pose', PoseStamped),
                  odom=('/iris_0/mavros/local_position/odom', Odometry),
                  state=('/iris_0/mavros/state', State))
    def callback(msg, name):
        data[name] = msg
        counts[name] = counts.get(name, 0) + 1
    for name, (topic, kind) in topics.items():
        subscribers.append(rospy.Subscriber(topic, kind, callback, name, queue_size=1))
    deadline = time.monotonic() + 45
    while time.monotonic() < deadline and not rospy.is_shutdown():
        if all(counts.get(key, 0) >= 5 for key in topics):
            break
        time.sleep(0.2)
    missing = [key for key in topics if counts.get(key, 0) < 5]
    if missing:
        raise RuntimeError('Missing streams: ' + ', '.join(missing) + '; received=' + str(counts))
    assert data['state'].connected, 'PX4 not connected'
    assert data['raw'].header.frame_id == 'mid360'
    assert data['cloud'].header.frame_id == data['odom'].header.frame_id == 'map'
    points = np.asarray(list(point_cloud2.read_points(data['raw'], field_names=('x', 'y', 'z'))))
    assert len(points) > 10 and np.isfinite(points).all(), 'Invalid or empty hit cloud'
    ranges = np.linalg.norm(points, axis=1)
    assert ranges.min() > 0.399 and ranges.max() < 40, 'Zero or max-range endpoints leaked'
    world = np.asarray(list(point_cloud2.read_points(data['cloud'], field_names=('x', 'y', 'z'))))
    assert len(world) > 10 and np.isfinite(world).all(), 'Invalid mapping cloud'
    # At rest the simulated floor is horizontal; a repeated tilt would smear it.
    # Sensor/world translation is in local PX4 coordinates, so report its plane
    # support without assuming the PX4 height origin equals Gazebo z=0.
    ground_bins, _ = np.histogram(world[:, 2], bins=np.arange(-0.5, 0.5, 0.02))
    print(json.dumps(dict(stream_counts=counts, raw_points=len(points),
                          range_min=float(ranges.min()), range_max=float(ranges.max()),
                          world_points=len(world), ground_plane_peak=int(ground_bins.max()),
                          local_position=[getattr(data['odom'].pose.pose.position, key) for key in 'xyz'],
                          mode=data['state'].mode), indent=2))


if __name__ == '__main__':
    main()
