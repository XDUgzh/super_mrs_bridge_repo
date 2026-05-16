#!/usr/bin/env python3

import math
import threading

import rospy
import sensor_msgs.point_cloud2 as pc2
import tf2_ros
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField


def quaternion_to_rotation(w, x, y, z):
    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z
    return (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)),
        (2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
        (2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)),
    )


class CloudRegisteredRelay:
    def __init__(self):
        self.world_frame = rospy.get_param("~world_frame", "uav1/gps_baro_origin")
        self.odom_topic = rospy.get_param("~odom_topic", "/uav1/estimation_manager/odom_main")
        self.body_frame = rospy.get_param("~body_frame", "")
        self.input_topic = rospy.get_param("~input_topic", "/uav1/pcl_filter_mid360/points_processed")
        self.output_topic = rospy.get_param("~output_topic", "/uav1/cloud_registered")
        self.tf_timeout = rospy.Duration(rospy.get_param("~tf_timeout", 0.05))
        self.max_points = int(rospy.get_param("~max_points", 0))

        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.lock = threading.Lock()
        self.latest_odom = None

        self.pub = rospy.Publisher(self.output_topic, PointCloud2, queue_size=1)
        self.odom_sub = rospy.Subscriber(self.odom_topic, Odometry, self.odom_callback, queue_size=10)
        self.sub = rospy.Subscriber(self.input_topic, PointCloud2, self.cloud_callback, queue_size=1)

        rospy.loginfo(
            "cloud_registered_relay active: input=%s output=%s odom=%s world=%s",
            self.input_topic,
            self.output_topic,
            self.odom_topic,
            self.world_frame,
        )

    @staticmethod
    def rotate_point(point, quaternion):
        rot = quaternion_to_rotation(quaternion.w, quaternion.x, quaternion.y, quaternion.z)
        x, y, z = point
        return (
            rot[0][0] * x + rot[0][1] * y + rot[0][2] * z,
            rot[1][0] * x + rot[1][1] * y + rot[1][2] * z,
            rot[2][0] * x + rot[2][1] * y + rot[2][2] * z,
        )

    @classmethod
    def transform_point(cls, point, transform: TransformStamped):
        tx = transform.transform.translation.x
        ty = transform.transform.translation.y
        tz = transform.transform.translation.z
        rx, ry, rz = cls.rotate_point(point, transform.transform.rotation)
        return (rx + tx, ry + ty, rz + tz)

    def odom_callback(self, msg):
        with self.lock:
            self.latest_odom = msg
            if not self.body_frame and msg.child_frame_id:
                self.body_frame = msg.child_frame_id

    def lookup_sensor_to_body(self, cloud_frame):
        if not self.body_frame or cloud_frame == self.body_frame:
            return None
        try:
            return self.tf_buffer.lookup_transform(
                self.body_frame, cloud_frame, rospy.Time(0), self.tf_timeout
            )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as exc:
            rospy.logwarn_throttle(
                2.0,
                "cloud_registered_relay dropping cloud, missing TF %s -> %s: %s",
                cloud_frame,
                self.body_frame,
                exc,
            )
            return None

    def cloud_callback(self, msg):
        cloud_frame = msg.header.frame_id
        if not cloud_frame:
            return

        with self.lock:
            odom = self.latest_odom
            body_frame = self.body_frame

        if odom is None:
            rospy.logwarn_throttle(2.0, "cloud_registered_relay waiting for odom on %s", self.odom_topic)
            return

        sensor_to_body = self.lookup_sensor_to_body(cloud_frame)
        if cloud_frame != body_frame and sensor_to_body is None:
            return

        world_translation = odom.pose.pose.position
        world_rotation = odom.pose.pose.orientation

        points = []
        stride = 1
        total_points = msg.width * msg.height if msg.width and msg.height else 0
        if self.max_points > 0 and total_points > self.max_points:
            stride = max(1, total_points // self.max_points)

        for idx, point in enumerate(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)):
            if stride > 1 and (idx % stride) != 0:
                continue
            x, y, z = point[:3]
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                continue
            p = (float(x), float(y), float(z))
            if sensor_to_body is not None:
                p = self.transform_point(p, sensor_to_body)
            p = self.rotate_point(p, world_rotation)
            points.append(
                (
                    p[0] + world_translation.x,
                    p[1] + world_translation.y,
                    p[2] + world_translation.z,
                )
            )

        if not points:
            return

        header = msg.header
        header.frame_id = self.world_frame
        cloud_out = pc2.create_cloud(
            header,
            [
                PointField("x", 0, PointField.FLOAT32, 1),
                PointField("y", 4, PointField.FLOAT32, 1),
                PointField("z", 8, PointField.FLOAT32, 1),
            ],
            points,
        )
        self.pub.publish(cloud_out)


if __name__ == "__main__":
    rospy.init_node("cloud_registered_relay", anonymous=False)
    CloudRegisteredRelay()
    rospy.spin()
