#!/usr/bin/env python3

import math

import rospy
from geometry_msgs.msg import PointStamped, PoseStamped


class RvizGoalRelay:
    def __init__(self):
        self.world_frame = rospy.get_param("~world_frame", "uav1/gps_baro_origin")
        self.goal_altitude = float(rospy.get_param("~goal_altitude", 1.8))
        self.min_goal_altitude = float(rospy.get_param("~min_goal_altitude", 0.5))
        self.max_goal_altitude = float(rospy.get_param("~max_goal_altitude", 4.0))
        self.use_clicked_point_z = bool(rospy.get_param("~use_clicked_point_z", False))
        self.set_goal_topic = rospy.get_param("~set_goal_topic", "/move_base_simple/goal")
        self.clicked_point_topic = rospy.get_param("~clicked_point_topic", "/clicked_point")
        self.output_topic = rospy.get_param("~output_topic", "/super_mrs/mission_goal")

        self.goal_pub = rospy.Publisher(self.output_topic, PoseStamped, queue_size=1, latch=True)
        rospy.Subscriber(self.set_goal_topic, PoseStamped, self.set_goal_callback, queue_size=1)
        rospy.Subscriber(self.clicked_point_topic, PointStamped, self.clicked_point_callback, queue_size=1)

        rospy.loginfo(
            "rviz_goal_relay active: set_goal=%s clicked_point=%s output=%s altitude=%.2f",
            self.set_goal_topic,
            self.clicked_point_topic,
            self.output_topic,
            self.goal_altitude,
        )

    def clamp_altitude(self, z):
        if not math.isfinite(z):
            z = self.goal_altitude
        return min(max(z, self.min_goal_altitude), self.max_goal_altitude)

    def publish_goal(self, frame_id, x, y, z, yaw=None):
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = frame_id or self.world_frame
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = self.clamp_altitude(z)
        msg.pose.orientation.w = 1.0
        if yaw is not None and math.isfinite(yaw):
            msg.pose.orientation.z = math.sin(yaw * 0.5)
            msg.pose.orientation.w = math.cos(yaw * 0.5)
        self.goal_pub.publish(msg)
        rospy.loginfo(
            "RViz mission goal: frame=%s x=%.2f y=%.2f z=%.2f",
            msg.header.frame_id,
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
        )

    def set_goal_callback(self, msg):
        self.publish_goal(
            msg.header.frame_id,
            msg.pose.position.x,
            msg.pose.position.y,
            self.goal_altitude,
        )

    def clicked_point_callback(self, msg):
        goal_z = msg.point.z if self.use_clicked_point_z else self.goal_altitude
        self.publish_goal(
            msg.header.frame_id,
            msg.point.x,
            msg.point.y,
            goal_z,
        )


if __name__ == "__main__":
    rospy.init_node("rviz_goal_relay")
    RvizGoalRelay()
    rospy.spin()
