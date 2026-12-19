#!/usr/bin/env python3
"""Monitor initial localization without stopping the real-time LTAOM frontend."""
import rospy
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Bool


class LocalizationSupervisor:
    def __init__(self):
        self.localized_at = None
        self.transform_stamp = rospy.Time()
        self.stopped = False
        rospy.Subscriber("/ltaom/localized", Bool, self.localization_callback, queue_size=1)
        rospy.Subscriber("/ltaom/map_to_odom", TransformStamped,
                         self.transform_callback, queue_size=5)
        rospy.Timer(rospy.Duration(0.25), self.check_localization)

    def localization_callback(self, msg):
        if msg.data and self.localized_at is None:
            self.localized_at = rospy.Time.now()
            rospy.loginfo("LTAOM localization complete; waiting for the final map transform")

    def transform_callback(self, msg):
        self.transform_stamp = msg.header.stamp

    def check_localization(self, _event):
        if self.stopped or self.localized_at is None:
            return
        now = rospy.Time.now()
        if (now - self.localized_at).to_sec() < 0.5:
            return
        if self.transform_stamp.is_zero() or (now - self.transform_stamp).to_sec() > 0.25:
            rospy.logwarn_throttle(5.0, "LTAOM is localized but its map transform is not fresh")
            return

        self.stopped = True
        rospy.loginfo(
            "定位成功，可以开始探索；LTAOM PCL 回环、PGO 和 odom adapter "
            "继续运行以提供实时位姿矫正。"
        )


if __name__ == "__main__":
    rospy.init_node("ltaom_localization_supervisor")
    LocalizationSupervisor()
    rospy.spin()
