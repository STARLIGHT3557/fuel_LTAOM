#!/usr/bin/env python3
"""Fill body-frame linear twist on Faster-LIO odometry.

run_mapping_online publishes pose/covariance only; the twist field stays zero.
FUEL's fast_exploration_fsm consumes ``twist.twist.linear`` and, with
``odom_twist_in_body=true``, rotates it by the odometry orientation.  This node
estimates world velocity from consecutive LIO poses and rotates it into the
body frame, preserving timestamps so cloud/odom message_filters stay exact.
"""

import math


def rotation_matrix(q):
    w, x, y, z = q
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]


def body_linear_velocity(position_prev, quaternion_cur, position_cur, dt):
    """World finite-difference velocity expressed in the current body frame.

    ``R_wb`` maps body vectors to world vectors, so ``v_b = R_wb^T v_w``.
    Returns ``(vx, vy, vz)``; zero for an invalid/non-positive dt.
    """
    if not math.isfinite(dt) or dt <= 0.0 or dt > 0.5:
        return (0.0, 0.0, 0.0)

    v_world = [(position_cur[i] - position_prev[i]) / dt for i in range(3)]
    r_wb = rotation_matrix(quaternion_cur)
    return tuple(
        r_wb[0][i] * v_world[0] +
        r_wb[1][i] * v_world[1] +
        r_wb[2][i] * v_world[2]
        for i in range(3)
    )


def main():
    import rospy
    from nav_msgs.msg import Odometry

    input_topic = rospy.get_param("~input_topic", "/laserMapping/odometry")
    output_topic = rospy.get_param("~output_topic", "/sim/lio/odom")

    pub = rospy.Publisher(output_topic, Odometry, queue_size=20)
    state = {"stamp": None, "position": None}

    def odom_callback(msg):
        stamp = msg.header.stamp.to_sec()
        position = (msg.pose.pose.position.x,
                    msg.pose.pose.position.y,
                    msg.pose.pose.position.z)
        orientation = (msg.pose.pose.orientation.w,
                       msg.pose.pose.orientation.x,
                       msg.pose.pose.orientation.y,
                       msg.pose.pose.orientation.z)

        if state["stamp"] is not None:
            dt = stamp - state["stamp"]
            velocity = body_linear_velocity(
                state["position"], orientation, position, dt)
        else:
            velocity = (0.0, 0.0, 0.0)

        # Faster-LIO leaves angular twist unset; FUEL only reads linear twist.
        msg.twist.twist.linear.x = velocity[0]
        msg.twist.twist.linear.y = velocity[1]
        msg.twist.twist.linear.z = velocity[2]
        pub.publish(msg)

        state["stamp"] = stamp
        state["position"] = position

    rospy.init_node("lio_odom_relay")
    rospy.Subscriber(input_topic, Odometry, odom_callback, queue_size=50)
    rospy.loginfo("lio_odom_relay: %s -> %s (body linear twist)",
                  input_topic, output_topic)
    rospy.spin()


if __name__ == "__main__":
    main()
