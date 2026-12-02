#!/usr/bin/env python3
"""Guard EKF inputs without changing the original sensor publishers."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


class FusionInputs(Node):
    def __init__(self):
        super().__init__('fusion_inputs')
        for key, value in {
            'wheel_topic': '/wheel_controller/odom',
            'imu_topic': '/imu/out',
            'vision_topic': '/vision/odom',
            'use_vision': False,
            'wheel_vx_variance': 0.01,
            'wheel_yaw_rate_variance': 0.04,
            'imu_yaw_rate_variance': 0.0025,
            'vision_linear_variance_floor': 0.01,
            'vision_yaw_rate_variance_floor': 0.01,
            'vision_max_variance': 10.0,
        }.items():
            self.declare_parameter(key, value)
        self.wheel_pub = self.create_publisher(Odometry, 'wheel_input', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu_input', 10)
        self.wheel_sub = self.create_subscription(
            Odometry, self.p('wheel_topic'), self.wheel_cb, qos_profile_sensor_data)
        self.imu_sub = self.create_subscription(
            Imu, self.p('imu_topic'), self.imu_cb, qos_profile_sensor_data)
        if self.p('use_vision'):
            self.vision_pub = self.create_publisher(Odometry, 'vision_input', 10)
            self.vision_sub = self.create_subscription(
                Odometry, self.p('vision_topic'), self.vision_cb, qos_profile_sensor_data)

    def p(self, key):
        return self.get_parameter(key).value

    @staticmethod
    def floor(covariance, index, variance):
        value = covariance[index]
        if not math.isfinite(value) or value <= 0:
            covariance[index] = variance
        else:
            covariance[index] = max(value, variance)

    def wheel_cb(self, msg):
        if msg.child_frame_id != 'base_footprint':
            return
        if not all(map(math.isfinite, (msg.twist.twist.linear.x, msg.twist.twist.angular.z))):
            return
        self.floor(msg.twist.covariance, 0, self.p('wheel_vx_variance'))
        self.floor(msg.twist.covariance, 35, self.p('wheel_yaw_rate_variance'))
        self.wheel_pub.publish(msg)

    def imu_cb(self, msg):
        if not msg.header.frame_id or msg.angular_velocity_covariance[0] == -1:
            return
        if not math.isfinite(msg.angular_velocity.z):
            return
        self.floor(msg.angular_velocity_covariance, 8, self.p('imu_yaw_rate_variance'))
        self.imu_pub.publish(msg)

    def vision_cb(self, msg):
        if msg.child_frame_id != 'base_footprint':
            return
        values = (msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z)
        if not all(map(math.isfinite, values)):
            return
        # Reject lost/uninitialized tracking (invalid or very large variance).
        c = msg.twist.covariance
        if not all(math.isfinite(c[i]) and 0 < c[i] < self.p('vision_max_variance')
                   for i in (0, 7, 35)):
            return
        self.floor(c, 0, self.p('vision_linear_variance_floor'))
        self.floor(c, 7, self.p('vision_linear_variance_floor'))
        self.floor(c, 35, self.p('vision_yaw_rate_variance_floor'))
        self.vision_pub.publish(msg)


def main():
    rclpy.init()
    node = FusionInputs()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
