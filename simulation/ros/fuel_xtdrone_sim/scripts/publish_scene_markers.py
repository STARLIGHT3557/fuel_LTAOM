#!/usr/bin/env python3
import math
import sys
import xml.etree.ElementTree as ET

import rospy
from visualization_msgs.msg import Marker, MarkerArray


def parse_pose(element):
    if element is None or not element.text:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    values = [float(value) for value in element.text.split()]
    if len(values) != 6:
        raise ValueError("SDF pose must contain six values")
    return tuple(values[:3]), tuple(values[3:])


def compose(first, second):
    (ax, ay, az), (ar, ap, ayaw) = first
    (bx, by, bz), (br, bp, byaw) = second
    cr, sr = math.cos(ar), math.sin(ar)
    cp, sp = math.cos(ap), math.sin(ap)
    cy, sy = math.cos(ayaw), math.sin(ayaw)
    rotated = (
        (cy * cp) * bx + (cy * sp * sr - sy * cr) * by + (cy * sp * cr + sy * sr) * bz,
        (sy * cp) * bx + (sy * sp * sr + cy * cr) * by + (sy * sp * cr - cy * sr) * bz,
        (-sp) * bx + cp * sr * by + cp * cr * bz,
    )
    position = (ax + rotated[0], ay + rotated[1], az + rotated[2])

    q1 = (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )
    cr, sr = math.cos(br), math.sin(br)
    cp, sp = math.cos(bp), math.sin(bp)
    cy, sy = math.cos(byaw), math.sin(byaw)
    q2 = (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    quaternion = (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )
    yaw = math.atan2(
        2.0 * (quaternion[0] * quaternion[3] + quaternion[1] * quaternion[2]),
        1.0 - 2.0 * (quaternion[2] ** 2 + quaternion[3] ** 2),
    )
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (
        quaternion[0] * quaternion[2] - quaternion[3] * quaternion[1]
    ))))
    roll = math.atan2(
        2.0 * (quaternion[0] * quaternion[1] + quaternion[2] * quaternion[3]),
        1.0 - 2.0 * (quaternion[1] ** 2 + quaternion[2] ** 2),
    )
    return position, (roll, pitch, yaw)


def parse_scene(path, frame_id, spawn_x, spawn_y):
    world = ET.parse(path).getroot().find("world")
    if world is None:
        raise ValueError("SDF contains no world")
    markers = MarkerArray()
    marker_id = 0
    for model in world.findall("model"):
        model_pose = parse_pose(model.find("pose"))
        for link in model.findall("link"):
            link_pose = compose(model_pose, parse_pose(link.find("pose")))
            for visual in link.findall("visual"):
                box = visual.find("geometry/box")
                if box is None:
                    continue
                size = [float(value) for value in box.findtext("size", "").split()]
                if len(size) != 3 or any(value <= 0.0 for value in size):
                    raise ValueError("SDF box visual has invalid size")
                position, orientation = compose(link_pose, parse_pose(visual.find("pose")))
                marker = Marker()
                marker.header.frame_id = frame_id
                marker.ns = "simulation_scene"
                marker.id = marker_id
                marker.type = Marker.CUBE
                marker.action = Marker.ADD
                marker.pose.position.x = position[0] - spawn_x
                marker.pose.position.y = position[1] - spawn_y
                marker.pose.position.z = position[2]
                marker.pose.orientation.x = math.sin(orientation[0] / 2.0) * math.cos(orientation[1] / 2.0) * math.cos(orientation[2] / 2.0) - math.cos(orientation[0] / 2.0) * math.sin(orientation[1] / 2.0) * math.sin(orientation[2] / 2.0)
                marker.pose.orientation.y = math.cos(orientation[0] / 2.0) * math.sin(orientation[1] / 2.0) * math.cos(orientation[2] / 2.0) + math.sin(orientation[0] / 2.0) * math.cos(orientation[1] / 2.0) * math.sin(orientation[2] / 2.0)
                marker.pose.orientation.z = math.cos(orientation[0] / 2.0) * math.cos(orientation[1] / 2.0) * math.sin(orientation[2] / 2.0) - math.sin(orientation[0] / 2.0) * math.sin(orientation[1] / 2.0) * math.cos(orientation[2] / 2.0)
                marker.pose.orientation.w = math.cos(orientation[0] / 2.0) * math.cos(orientation[1] / 2.0) * math.cos(orientation[2] / 2.0) + math.sin(orientation[0] / 2.0) * math.sin(orientation[1] / 2.0) * math.sin(orientation[2] / 2.0)
                marker.scale.x, marker.scale.y, marker.scale.z = size
                marker.color.r = 0.72
                marker.color.g = 0.72
                marker.color.b = 0.76
                marker.color.a = 0.75
                marker.lifetime = rospy.Duration(0)
                markers.markers.append(marker)
                marker_id += 1
    if not markers.markers:
        raise ValueError("SDF contains no box visuals to display")
    return markers


def main():
    rospy.init_node("simulation_scene_markers")
    scene_path = rospy.get_param("~scene_file")
    frame_id = rospy.get_param("~frame_id", "map")
    spawn_x = rospy.get_param("~spawn_x", 0.0)
    spawn_y = rospy.get_param("~spawn_y", 0.0)
    try:
        markers = parse_scene(scene_path, frame_id, spawn_x, spawn_y)
    except (OSError, ET.ParseError, ValueError) as error:
        rospy.logfatal("Cannot publish simulation scene markers: %s", error)
        return 1
    publisher = rospy.Publisher("~markers", MarkerArray, queue_size=1, latch=True)
    publisher.publish(markers)
    rospy.loginfo("Published %d scene geometry markers from %s", len(markers.markers), scene_path)
    rospy.spin()
    return 0


if __name__ == "__main__":
    sys.exit(main())
