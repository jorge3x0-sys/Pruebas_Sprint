import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point


class ArucoOverheadDetector(Node):
    def __init__(self):
        super().__init__('aruco_overhead_detector')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        self.declare_parameter('robot_aruco_id', 52)
        self.declare_parameter('camera_topic', '')

        self.robot_id = self.get_parameter('robot_aruco_id').value
        param_topic = self.get_parameter('camera_topic').value

        # Diccionario DICT_4X4_100
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.aruco_params = cv2.aruco.DetectorParameters()
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
            self.use_new_api = True
        else:
            self.aruco_params = cv2.aruco.DetectorParameters_create()
            self.use_new_api = False

        self.aruco_pubs = {}
        self.debug_pub = self.create_publisher(Image, '/overhead_camera/debug_image', 10)

        camera_topic = param_topic if param_topic else self.detectar_topic_camara()
        self.sub = self.create_subscription(Image, camera_topic, self.image_callback, 10)
        self.get_logger().info(
            f'Detector listo | Cámara: {camera_topic} | ArUco Robot: {self.robot_id}'
        )

    def detectar_topic_camara(self):
        candidatos = [
            '/overhead_camera/image_raw',
            '/zenital_camera/image_raw',
            '/camera/image_raw',
        ]
        topics_activos = dict(self.get_topic_names_and_types())
        for cand in candidatos:
            if cand in topics_activos:
                return cand
        for topic_name, types in topics_activos.items():
            if 'sensor_msgs/msg/Image' in types and 'debug' not in topic_name and 'depth' not in topic_name:
                return topic_name
        return '/overhead_camera/image_raw'

    def ros_img_to_bgr(self, msg):
        """Convierte sensor_msgs/Image a array BGR sin usar cv_bridge."""
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
        if msg.encoding == 'rgb8':
            return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        elif msg.encoding == 'mono8':
            return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        return img.copy()

    def bgr_to_ros_img(self, frame, header):
        """Convierte array BGR a sensor_msgs/Image sin usar cv_bridge."""
        out = Image()
        out.header = header
        out.height, out.width = frame.shape[:2]
        out.encoding = 'bgr8'
        out.is_bigendian = False
        out.step = frame.shape[1] * 3
        out.data = frame.tobytes()
        return out

    def image_callback(self, msg):
        frame = self.ros_img_to_bgr(msg)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        if self.use_new_api:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.aruco_dict, parameters=self.aruco_params
            )

        detected_ids = set()

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            for i, marker_id_arr in enumerate(ids.flatten()):
                marker_id = int(marker_id_arr)
                detected_ids.add(marker_id)

                pts = corners[i][0]
                cx = float(np.mean(pts[:, 0]))
                cy = float(np.mean(pts[:, 1]))

                top_mid_x = (pts[0][0] + pts[1][0]) / 2.0
                top_mid_y = (pts[0][1] + pts[1][1]) / 2.0
                dx = top_mid_x - cx
                dy = top_mid_y - cy
                yaw_img = math.atan2(dy, dx)

                if marker_id not in self.aruco_pubs:
                    topic_name = f'/overhead_camera/aruco_{marker_id}'
                    self.aruco_pubs[marker_id] = self.create_publisher(Point, topic_name, 10)
                    self.get_logger().info(f'Detectado ArUco {marker_id} -> {topic_name}')

                pt_msg = Point()
                pt_msg.x = cx
                pt_msg.y = cy
                pt_msg.z = yaw_img
                self.aruco_pubs[marker_id].publish(pt_msg)

                cv2.circle(frame, (int(cx), int(cy)), 5, (0, 0, 255), -1)
                if marker_id == self.robot_id or (51 <= marker_id <= 59):
                    arrow_end = (int(cx + dx * 2.5), int(cy + dy * 2.5))
                    cv2.arrowedLine(
                        frame, (int(cx), int(cy)), arrow_end, (0, 255, 0), 3, tipLength=0.3
                    )

        lost_ids = set(self.aruco_pubs.keys()) - detected_ids
        for lost_id in lost_ids:
            self.destroy_publisher(self.aruco_pubs[lost_id])
            del self.aruco_pubs[lost_id]

        self.debug_pub.publish(self.bgr_to_ros_img(frame, msg.header))


def main(args=None):
    rclpy.init(args=args)
    node = ArucoOverheadDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
