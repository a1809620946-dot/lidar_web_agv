#!/usr/bin/env python3
"""Fake IMU + odom source for offline P1 integration checks (ROS domain 77)."""

import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu


class FakeSource(Node):
    def __init__(self):
        super().__init__('p1_fake_imu_source')
        self.declare_parameter('gyro_bias', 0.006927)
        self.declare_parameter('noise', 0.000266)
        self.bias = float(self.get_parameter('gyro_bias').value)
        self.noise = float(self.get_parameter('noise').value)
        self.index = 0
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.zero_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.01, self._imu)
        self.create_timer(0.02, self._odom)
        self.create_timer(0.5, self._zero)

    def _imu(self):
        self.index += 1
        message = Imu()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'imu_link'
        message.orientation.w = 1.0
        value = self.bias + self.noise * math.sin(self.index * 0.7)
        message.angular_velocity.z = value
        message.angular_velocity_covariance[8] = 1e-6
        self.imu_pub.publish(message)

    def _odom(self):
        message = Odometry()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'odom'
        message.child_frame_id = 'base_footprint'
        message.pose.pose.orientation.w = 1.0
        message.twist.twist.linear.x = 0.0
        message.twist.twist.angular.z = 0.0
        self.odom_pub.publish(message)

    def _zero(self):
        self.zero_pub.publish(Twist())


def main():
    rclpy.init()
    node = FakeSource()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
