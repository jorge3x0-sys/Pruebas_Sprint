#!/usr/bin/env python3

import json
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge


class ArucoDetector(Node):

    def __init__(self):
        super().__init__('aruco_detector')

        self.bridge = CvBridge()

        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        self.publisher = self.create_publisher(
            String,
            '/aruco_detections',
            10
        )

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)

        if hasattr(cv2.aruco, 'DetectorParameters'):
            self.parameters = cv2.aruco.DetectorParameters()
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.parameters)
            self.use_new_api = True
        else:
            self.parameters = cv2.aruco.DetectorParameters_create()
            self.use_new_api = False

        self.get_logger().info('Nodo ArucoDetector iniciado (DICT_5X5_100) escuchando /camera/image_raw')

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Error convirtiendo imagen: {e}')
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        if self.use_new_api:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.aruco_dict, parameters=self.parameters
            )

        markers_list = []

        if ids is not None:
            for i, marker_id in enumerate(ids.flatten()):
                pts = corners[i]
                cx = float(np.mean(pts[:, 0]))
                cy = float(np.mean(pts[:, 1]))

                markers_list.append({
                    'id': int(marker_id),
                    'x': round(cx, 2),
                    'y': round(cy, 2)
                })

        out_msg = String()
        out_msg.data = json.dumps({'markers': markers_list})
        self.publisher.publish(out_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
