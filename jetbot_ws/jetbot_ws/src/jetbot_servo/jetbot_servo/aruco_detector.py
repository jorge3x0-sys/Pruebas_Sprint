"""PBI 4.1: detecta ArUco (DICT_4X4_100) con una camara USB y publica un topic por marcador.

    ros2 run jetbot_servo aruco_detector --ros-args -p camera_index:=0

Topic:  /overhead_camera/aruco_<id>   (std_msgs/String con JSON)
        {"id": 23, "x": 812.4, "y": 301.7, "angle": -1.57, "stamp": 1234.5}
x, y = centro del marcador en pixeles;  angle = orientacion del marcador en la imagen (rad).
Si un marcador deja de verse, su topic deja de publicar (el echo se queda quieto).
"""
import json
import time

import cv2
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from jetbot_servo.aruco_utils import ArucoDetector, draw_arrow
from jetbot_servo.tracker import declare


class ArucoDetectorNode(Node):
    def __init__(self):
        super().__init__('aruco_detector')
        self.prefix = declare(self, 'topic_prefix', '/overhead_camera/aruco_')
        cam = int(declare(self, 'camera_index', 0))
        width = int(declare(self, 'width', 1280))
        height = int(declare(self, 'height', 720))
        fps = float(declare(self, 'fps', 30.0))
        self.show = bool(declare(self, 'show', False))
        valid = str(declare(self, 'valid_ids', '20,21,22,23,51,52,53,54,55,56,57,58,59'))
        self.valid = set(int(i) for i in valid.split(',') if i.strip())

        self.detector = ArucoDetector(str(declare(self, 'dictionary', 'DICT_4X4_100')))
        self.cap = cv2.VideoCapture(cam)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        if not self.cap.isOpened():
            raise RuntimeError('No se pudo abrir la camara %d' % cam)
        self.pubs = {}
        self.t_log = 0.0
        self.create_timer(1.0 / fps, self.tick)
        self.get_logger().info('Camara %d abierta; publicando en %s<id>' % (cam, self.prefix))

    def tick(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('No llega imagen de la camara', throttle_duration_sec=2.0)
            return
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        seen = []
        for mid, cx, cy, ang, pts in self.detector.detect(gray):
            if mid not in self.valid:
                continue
            if mid not in self.pubs:
                self.pubs[mid] = self.create_publisher(String, '%s%d' % (self.prefix, mid), 10)
            msg = String()
            msg.data = json.dumps({'id': mid, 'x': round(cx, 1), 'y': round(cy, 1),
                                   'angle': round(ang, 4), 'stamp': round(time.time(), 3)})
            self.pubs[mid].publish(msg)
            seen.append(mid)
            if self.show:
                cv2.circle(frame, (int(cx), int(cy)), 6, (0, 255, 0), -1)
                cv2.putText(frame, str(mid), (int(cx) + 10, int(cy) - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
                draw_arrow(frame, cx, cy, ang, 50, (255, 0, 0), 2)
        now = time.monotonic()
        if now - self.t_log > 2.0:
            self.t_log = now
            self.get_logger().info('Detectados: %s' % (sorted(seen) if seen else 'ninguno'))
        if self.show:
            cv2.imshow('aruco_detector', frame)
            cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cap.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
