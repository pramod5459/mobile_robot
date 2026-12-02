#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Adapted from AntoBrandi's Perception/Vision course, Section9 feature_detector.py.
# Modified for Mechabot: raw camera input, distortion correction, ratio matching,
# RANSAC/inlier checks and explicitly scale-free relative motion output.
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import TransformStamped
from cv_bridge import CvBridge
import message_filters


class MonocularMotion(Node):
    def __init__(self):
        super().__init__('monocular_motion')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('min_inliers', 25)
        self.declare_parameter('max_frame_gap', 0.5)
        self.bridge = CvBridge()
        self.orb = cv2.ORB_create(nfeatures=1200)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.prev = None
        self.image_sub = message_filters.Subscriber(
            self, Image, self.get_parameter('image_topic').value,
            qos_profile=qos_profile_sensor_data)
        self.info_sub = message_filters.Subscriber(
            self, CameraInfo, self.get_parameter('camera_info_topic').value,
            qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.image_sub, self.info_sub], 10, 0.05)
        self.sync.registerCallback(self.callback)
        self.matches_pub = self.create_publisher(Image, '/vision/matches', qos_profile_sensor_data)
        self.motion_pub = self.create_publisher(TransformStamped, '/vision/relative_motion', 10)

    @staticmethod
    def stamp(header):
        return header.stamp.sec + header.stamp.nanosec * 1e-9

    def callback(self, msg, info):
        K = np.asarray(info.k, dtype=np.float64).reshape(3, 3)
        if K[0, 0] <= 0 or K[1, 1] <= 0 or info.width != msg.width or info.height != msg.height:
            self.prev = None
            return
        if info.distortion_model not in ('', 'plumb_bob', 'rational_polynomial'):
            self.prev = None
            return
        D = np.asarray(info.d, dtype=np.float64)
        try:
            image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            kp, desc = self.orb.detectAndCompute(gray, None)
        except (cv2.error, ValueError) as exc:
            self.get_logger().warning(str(exc))
            self.prev = None
            return
        previous = self.prev
        self.prev = (image, kp, desc, msg.header, K, D)
        if previous is None or desc is None:
            return
        old_image, old_kp, old_desc, old_header, old_K, old_D = previous
        dt = self.stamp(msg.header) - self.stamp(old_header)
        if (old_desc is None or not 0 < dt <= self.get_parameter('max_frame_gap').value
                or msg.header.frame_id != old_header.frame_id
                or not np.allclose(K, old_K) or D.shape != old_D.shape
                or not np.allclose(D, old_D)):
            return
        pairs = self.matcher.knnMatch(old_desc, desc, k=2)
        good = [a for pair in pairs if len(pair) == 2 for a, b in [pair]
                if a.distance < 0.75 * b.distance]
        minimum = max(8, self.get_parameter('min_inliers').value)
        if len(good) < minimum:
            return
        p0 = np.float32([old_kp[m.queryIdx].pt for m in good])
        p1 = np.float32([kp[m.trainIdx].pt for m in good])
        try:
            p0 = cv2.undistortPoints(p0.reshape(-1, 1, 2), K, D if D.size else None, P=K).reshape(-1, 2)
            p1 = cv2.undistortPoints(p1.reshape(-1, 1, 2), K, D if D.size else None, P=K).reshape(-1, 2)
            E, mask = cv2.findEssentialMat(p0, p1, K, cv2.RANSAC, 0.999, 1.0)
            if E is None or mask is None or E.shape != (3, 3):
                return
            count, R, t, inlier = cv2.recoverPose(E, p0, p1, K, mask=mask)
        except cv2.error:
            return
        if count < minimum or count / len(good) < 0.4:
            return
        # recoverPose: X_current = R X_previous + t.
        # Camera motion expressed in previous optical coordinates is its inverse.
        R_inv = R.T
        direction = (-R_inv @ t).reshape(3)
        rotvec, _ = cv2.Rodrigues(R_inv)
        axis_angle = rotvec.reshape(3)
        theta = float(np.linalg.norm(axis_angle))
        xyz = axis_angle * (np.sin(theta / 2) / theta) if theta > 1e-9 else np.zeros(3)
        out = TransformStamped()
        out.header = old_header
        out.child_frame_id = 'relative_camera_current'
        out.transform.translation.x, out.transform.translation.y, out.transform.translation.z = map(float, direction)
        out.transform.rotation.x, out.transform.rotation.y, out.transform.rotation.z = map(float, xyz)
        out.transform.rotation.w = float(np.cos(theta / 2))
        # Diagnostic message only: t is a UNIT DIRECTION, not metres. Never broadcast to TF.
        self.motion_pub.publish(out)
        drawn = cv2.drawMatches(old_image, old_kp, image, kp, good, None,
                                matchesMask=(inlier.reshape(-1) != 0).astype(int).tolist())
        display = self.bridge.cv2_to_imgmsg(drawn, 'bgr8')
        display.header = msg.header
        self.matches_pub.publish(display)


def main():
    rclpy.init()
    node = MonocularMotion()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
