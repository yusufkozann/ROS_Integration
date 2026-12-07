#!/usr/bin/env python3
"""ROS 1 host-side driver bridging firmware pose/IR topics to Odometry, TF, and Range."""

from __future__ import annotations

import rospy
import tf
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from std_msgs.msg import Float32

from robotcraft2024_driver_g2.driver_core import (
    DEFAULT_IR_SENSORS,
    IRSensorSpec,
    normalize_quaternion,
    sanitize_ir_distance,
)


class RobotCraftDriverNode:
    """Translates raw Arduino rosserial telemetry into standard ROS navigation topics."""

    def __init__(self) -> None:
        self.odom_frame = rospy.get_param("~odom_frame", "odom")
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.input_in_mm = bool(rospy.get_param("~ir_input_in_millimeters", False))

        self.tf_broadcaster = tf.TransformBroadcaster()
        self.odom_pub = rospy.Publisher("/odom", Odometry, queue_size=10)
        self.pose_sub = rospy.Subscriber("/pose", Pose, self._pose_callback, queue_size=10)

        self.ir_publishers = {}
        self.ir_subscribers = []
        for spec in DEFAULT_IR_SENSORS.values():
            pub = rospy.Publisher(spec.output_topic, Range, queue_size=10)
            self.ir_publishers[spec.name] = pub
            sub = rospy.Subscriber(
                spec.input_topic,
                Float32,
                self._make_ir_callback(spec, pub),
                queue_size=10,
            )
            self.ir_subscribers.append(sub)

        rospy.loginfo(
            "robot_driver initialized (odom_frame=%s, base_frame=%s, ir_input_in_mm=%s)",
            self.odom_frame,
            self.base_frame,
            self.input_in_mm,
        )

    def _pose_callback(self, pose_msg: Pose) -> None:
        now = rospy.Time.now()
        qx, qy, qz, qw = normalize_quaternion(
            pose_msg.orientation.x,
            pose_msg.orientation.y,
            pose_msg.orientation.z,
            pose_msg.orientation.w,
        )

        odom_msg = Odometry()
        odom_msg.header.stamp = now
        odom_msg.header.frame_id = self.odom_frame
        odom_msg.child_frame_id = self.base_frame
        odom_msg.pose.pose.position = pose_msg.position
        odom_msg.pose.pose.orientation.x = qx
        odom_msg.pose.pose.orientation.y = qy
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw
        self.odom_pub.publish(odom_msg)

        pos = pose_msg.position
        self.tf_broadcaster.sendTransform(
            (pos.x, pos.y, pos.z),
            (qx, qy, qz, qw),
            now,
            self.base_frame,
            self.odom_frame,
        )

    def _make_ir_callback(self, spec: IRSensorSpec, pub: rospy.Publisher):
        def _callback(distance_msg: Float32) -> None:
            range_msg = Range()
            range_msg.header.stamp = rospy.Time.now()
            range_msg.header.frame_id = spec.frame_id
            range_msg.radiation_type = Range.INFRARED
            range_msg.field_of_view = spec.field_of_view_rad
            range_msg.min_range = spec.min_range_m
            range_msg.max_range = spec.max_range_m
            range_msg.range = sanitize_ir_distance(
                distance_msg.data,
                spec,
                input_in_millimeters=self.input_in_mm,
            )
            pub.publish(range_msg)

        return _callback


def main() -> None:
    rospy.init_node("robot_driver")
    RobotCraftDriverNode()
    rospy.spin()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
