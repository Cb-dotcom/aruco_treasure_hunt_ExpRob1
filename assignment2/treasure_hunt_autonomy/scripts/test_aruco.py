#!/usr/bin/env python3
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image


class ArucoSearchTest(Node):
    def __init__(self):
        super().__init__('aruco_search_test')

        self.bridge = CvBridge()
        self.dictionary = cv2.aruco.Dictionary_get(
            cv2.aruco.DICT_ARUCO_ORIGINAL
        )
        self.parameters = cv2.aruco.DetectorParameters_create()

        self.target_id = 1
        self.found = False
        self.frames = 0

        self.subscription = self.create_subscription(
            Image,
            '/camera/image',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.publisher = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        self.get_logger().info(
            'Searching for ArUco ID 1 using /camera/image'
        )

    def image_callback(self, msg):
        self.frames += 1

        try:
            image = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8'
            )
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

            corners, ids, rejected = cv2.aruco.detectMarkers(
                gray,
                self.dictionary,
                parameters=self.parameters
            )

            if ids is None:
                return

            detected_ids = ids.flatten().tolist()

            if not self.found:
                self.get_logger().info(
                    f'Detected marker IDs: {detected_ids}'
                )

            if self.target_id in detected_ids:
                self.found = True
                self.get_logger().info(
                    'SUCCESS: Expected marker 1 detected!'
                )

        except Exception as exc:
            self.get_logger().error(
                f'Image processing error: {exc}'
            )


def main():
    rclpy.init()
    node = ArucoSearchTest()

    start = time.monotonic()
    last_command = start
    timeout = 35.0

    try:
        while rclpy.ok() and not node.found:
            rclpy.spin_once(node, timeout_sec=0.1)

            now = time.monotonic()

            if now - start > timeout:
                node.get_logger().warning(
                    'TIMEOUT: Marker 1 was not detected'
                )
                break

            if now - last_command >= 0.1:
                command = Twist()
                command.angular.z = 0.3
                node.publisher.publish(command)
                last_command = now

    finally:
        stop = Twist()

        for _ in range(5):
            node.publisher.publish(stop)
            time.sleep(0.05)

        node.get_logger().info(
            f'Total camera frames received: {node.frames}'
        )
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
