#!/usr/bin/env python3
"""Relay ground-truth odometry Gazebo ke /odometry/filtered + TF odom->base_link.

Dipakai khusus saat auto-mapping simulasi agar hasil rtabmap.db bebas drift
dan 100% sejajar dengan koordinat frame `map` pada campus_route.geojson.
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_ros import TransformBroadcaster


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quat_from_yaw(yaw):
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


class GroundTruthOdomRelay(Node):
    """Mengubah /ground_truth/odom Gazebo menjadi /odometry/filtered & TF odom->base_link."""

    def __init__(self):
        super().__init__('ground_truth_odom_relay')
        self.declare_parameter('origin_x', 34.5)
        self.declare_parameter('origin_y', 74.8)
        self.declare_parameter('origin_yaw', -1.72)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')

        self._ox = float(self.get_parameter('origin_x').value)
        self._oy = float(self.get_parameter('origin_y').value)
        self._oyaw = float(self.get_parameter('origin_yaw').value)
        self._odom_frame = str(self.get_parameter('odom_frame').value)
        self._base_frame = str(self.get_parameter('base_frame').value)

        self._cos = math.cos(self._oyaw)
        self._sin = math.sin(self._oyaw)
        self._use_world_transform = None

        self._tf_broadcaster = TransformBroadcaster(self)
        self._pub = self.create_publisher(Odometry, '/odometry/filtered', 20)

        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._sub = self.create_subscription(Odometry, '/ground_truth/odom', self._cb, qos)
        self.get_logger().info(
            f'GroundTruthOdomRelay aktif (origin=({self._ox}, {self._oy}, {self._oyaw})).'
        )

    def _cb(self, msg: Odometry):
        xw = msg.pose.pose.position.x
        yw = msg.pose.pose.position.y
        yaww = yaw_from_quat(msg.pose.pose.orientation)

        if self._use_world_transform is None:
            # Deteksi otomatis apakah plugin mengirim pose absolut world Gazebo atau relatif spawn
            if math.hypot(xw, yw) < 1.5 and math.hypot(self._ox, self._oy) > 5.0:
                self._use_world_transform = False
                self.get_logger().info('Mode ground-truth: relatif spawn terdeteksi.')
            else:
                self._use_world_transform = True
                self.get_logger().info(
                    f'Mode ground-truth: world Gazebo terdeteksi (pos awal=({xw:.2f}, {yw:.2f}, yaw={yaww:.2f})).'
                )

        if self._use_world_transform:
            dx = xw - self._ox
            dy = yw - self._oy
            xm = dx * self._cos + dy * self._sin
            ym = -dx * self._sin + dy * self._cos
            yawm = math.atan2(math.sin(yaww - self._oyaw), math.cos(yaww - self._oyaw))
        else:
            xm, ym, yawm = xw, yw, yaww

        qx, qy, qz, qw = quat_from_yaw(yawm)

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self._odom_frame
        out.child_frame_id = self._base_frame
        out.pose.pose.position.x = xm
        out.pose.pose.position.y = ym
        out.pose.pose.position.z = 0.0
        out.pose.pose.orientation.x = qx
        out.pose.pose.orientation.y = qy
        out.pose.pose.orientation.z = qz
        out.pose.pose.orientation.w = qw
        out.pose.covariance[0] = 1e-5
        out.pose.covariance[7] = 1e-5
        out.pose.covariance[35] = 1e-5
        out.twist = msg.twist
        self._pub.publish(out)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = msg.header.stamp
        tf_msg.header.frame_id = self._odom_frame
        tf_msg.child_frame_id = self._base_frame
        tf_msg.transform.translation.x = xm
        tf_msg.transform.translation.y = ym
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.x = qx
        tf_msg.transform.rotation.y = qy
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self._tf_broadcaster.sendTransform(tf_msg)


def main():
    rclpy.init()
    node = GroundTruthOdomRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
