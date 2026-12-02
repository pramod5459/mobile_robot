#!/usr/bin/env python3
"""Relay ideal simulated stereo images and set the rectified projection baseline."""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo


class Relay(Node):
    def __init__(self):
        super().__init__('sim_stereo_relay')
        self.pub = {}
        self.subs = []
        for side in ('left', 'right'):
            for key, kind, topic, callback in (
                ('image', Image, 'image_raw', self.image_cb),
                ('info', CameraInfo, 'camera_info', self.info_cb)):
                self.pub[side, key] = self.create_publisher(
                    kind, '/stereo/' + side + '/' + ('image_rect' if key == 'image' else 'camera_info'),
                    qos_profile_sensor_data)
                self.subs.append(self.create_subscription(
                    kind, '/' + side + '_camera/' + topic,
                    lambda msg, s=side, cb=callback: cb(msg, s), qos_profile_sensor_data))

    def image_cb(self, msg, side):
        msg.header.frame_id = side + '_stereo_optical'
        self.pub[side, 'image'].publish(msg)

    def info_cb(self, msg, side):
        fx, fy, cx, cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        if fx <= 0 or fy <= 0:
            return
        msg.header.frame_id = side + '_stereo_optical'
        msg.distortion_model = 'plumb_bob'
        msg.d = [0.] * 5
        msg.r = [1.,0.,0.,0.,1.,0.,0.,0.,1.]
        msg.p = [fx,0.,cx,-fx*0.10 if side == 'right' else 0.,0.,fy,cy,0.,0.,0.,1.,0.]
        self.pub[side, 'info'].publish(msg)


def main():
    rclpy.init()
    node = Relay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
