"""Give SLAM the wheel pose while keeping the existing chassis TF tree."""

import math
from collections import deque

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


def sample(message):
    pose = message.pose.pose
    q = pose.orientation
    return (
        message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec,
        pose.position.x,
        pose.position.y,
        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
    )


def angle_difference(target, source):
    return math.remainder(target - source, math.tau)


class MappingOdometry(Node):
    def __init__(self):
        super().__init__('mapping_odometry')
        self.wheel = deque(maxlen=40)
        self.pending = deque(maxlen=10)
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/odom', self.on_wheel, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom_combined', self.on_filtered, qos_profile_sensor_data)

    def on_wheel(self, message):
        if message.child_frame_id != 'base_footprint':
            return
        point = sample(message)
        if self.wheel and point[0] <= self.wheel[-1][0]:
            return
        self.wheel.append(point)
        self.publish_ready()

    def on_filtered(self, message):
        if (message.header.frame_id, message.child_frame_id) != ('odom_combined', 'base_footprint'):
            return
        self.pending.append(message)
        self.publish_ready()

    def publish_ready(self):
        if len(self.wheel) < 2:
            return
        while self.pending:
            message = self.pending[0]
            t, x, y, yaw = sample(message)
            if t > self.wheel[-1][0]:
                return
            self.pending.popleft()
            while len(self.wheel) > 2 and self.wheel[1][0] <= t:
                self.wheel.popleft()
            (start, x0, y0, yaw0), (end, x1, y1, yaw1) = self.wheel[0], self.wheel[1]
            if t < start or end - start > 200_000_000:
                continue
            weight = (t - start) / (end - start)
            wheel_x = x0 + weight * (x1 - x0)
            wheel_y = y0 + weight * (y1 - y0)
            wheel_yaw = yaw0 + weight * angle_difference(yaw1, yaw0)

            # mapping_odom -> odom_combined = wheel pose * inverse(fused pose).
            # Use the stamp of the EKF's matching odom_combined -> base_footprint.
            delta = angle_difference(wheel_yaw, yaw)
            c, s = math.cos(delta), math.sin(delta)
            transform = TransformStamped()
            transform.header.stamp = message.header.stamp
            transform.header.frame_id = 'mapping_odom'
            transform.child_frame_id = 'odom_combined'
            transform.transform.translation.x = wheel_x - (c * x - s * y)
            transform.transform.translation.y = wheel_y - (s * x + c * y)
            transform.transform.rotation.z = math.sin(delta / 2)
            transform.transform.rotation.w = math.cos(delta / 2)
            self.broadcaster.sendTransform(transform)


def main():
    rclpy.init()
    node = MappingOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
