#!/usr/bin/env python3

import os
import yaml
import cv2
import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import TransformStamped
from cv_bridge import CvBridge
from tf2_ros import TransformBroadcaster
from ament_index_python.packages import get_package_share_directory
from scipy.spatial.transform import Rotation


class ImagePublisher(Node):

    def __init__(self):
        super().__init__('image_publisher')

        self.image_pub = self.create_publisher(Image, '/image_raw', 10)
        self.info_pub = self.create_publisher(CameraInfo, '/camera_info', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.bridge = CvBridge()

        # Package paths
        package_path = get_package_share_directory('eye_to_hand')

        self.image_path = os.path.join(package_path, 'images')
        calibration_path = os.path.join(package_path, 'config', 'ost.yaml')
        robot_path = os.path.join(package_path, 'config', 'robot_poses.txt')

        # Load camera calibration
        with open(calibration_path, 'r') as file:
            data = yaml.safe_load(file)

        self.camera_info = CameraInfo()
        self.camera_info.width = data['image_width']
        self.camera_info.height = data['image_height']
        self.camera_info.distortion_model = data['distortion_model']
        self.camera_info.d = data['distortion_coefficients']['data']
        self.camera_info.k = data['camera_matrix']['data']
        self.camera_info.r = data['rectification_matrix']['data']
        self.camera_info.p = data['projection_matrix']['data']

        # Load robot transformations
        with open(robot_path, 'r') as file:
            values = file.read().split()

        self.num_images = int(values[0])  # 88

        self.robot_transforms = np.array(
            [float(x) for x in values[1:]]
        ).reshape(self.num_images, 4, 4)

        self.index = 0

        # Publish every 0.5 seconds
        self.timer = self.create_timer(0.5, self.publish_sample)

    def publish_sample(self):

        # Load image
        filename = os.path.join(
            self.image_path, f'image{self.index}.png'
        )

        image = cv2.imread(filename)

        if image is None:
            self.get_logger().error(f'Could not load {filename}')
            return

        stamp = self.get_clock().now().to_msg()

        # Publish image
        image_msg = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
        image_msg.header.stamp = stamp
        image_msg.header.frame_id = 'camera_optical_frame'

        self.image_pub.publish(image_msg)

        # Publish camera calibration
        self.camera_info.header.stamp = stamp
        self.camera_info.header.frame_id = 'camera_optical_frame'

        self.info_pub.publish(self.camera_info)

        # Publish robot transform
        # Original dataset: ^E T_B (mm)
        # ROS TF: ^B T_E (m)

        T = self.robot_transforms[self.index].copy()
        T[:3, 3] /= 1000.0

        T = np.linalg.inv(T)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = 'base_link'
        tf_msg.child_frame_id = 'end_effector'

        tf_msg.transform.translation.x = float(T[0, 3])
        tf_msg.transform.translation.y = float(T[1, 3])
        tf_msg.transform.translation.z = float(T[2, 3])

        q = Rotation.from_matrix(T[:3, :3]).as_quat()

        tf_msg.transform.rotation.x = float(q[0])
        tf_msg.transform.rotation.y = float(q[1])
        tf_msg.transform.rotation.z = float(q[2])
        tf_msg.transform.rotation.w = float(q[3])

        self.tf_broadcaster.sendTransform(tf_msg)

        self.get_logger().info(f'Published sample {self.index}')

        # Move to next image
        self.index = (self.index + 1) % self.num_images


def main(args=None):
    rclpy.init(args=args)

    node = ImagePublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()