"""Fase 1 (percepcion): imagen de depuracion con el centro de cada marcador y una flecha con
el frente del robot.

Lee los topics /overhead_camera/aruco_<id>.  Si se indica `image_topic` (p. ej. la imagen de la
camara) dibuja encima; si no, dibuja sobre un lienzo negro de canvas_w x canvas_h pixeles.

Publica  debug_image  (sensor_msgs/Image, bgr8)  -> verla con:  rqt_image_view
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from jetbot_servo import calib
from jetbot_servo.aruco_utils import blank_canvas, draw_overlay
from jetbot_servo.servo_core import wrap
from jetbot_servo.tracker import MarkerTracker, declare


class ArucoOverlay(Node):
    def __init__(self):
        super().__init__('aruco_overlay')
        self.robot_aruco = int(declare(self, 'robot_aruco', 51))
        board = [20, 21, 22, 23]
        ids = [self.robot_aruco] + board
        self.board = board
        self.canvas_w = int(declare(self, 'canvas_w', 1280))
        self.canvas_h = int(declare(self, 'canvas_h', 720))
        self.stale = float(declare(self, 'stale', 0.5))
        self.show = bool(declare(self, 'show', False))
        image_topic = str(declare(self, 'image_topic', ''))
        cal = calib.load(str(declare(self, 'calib_file', calib.DEFAULT_FILE)))
        self.angle_sign = float(declare(self, 'angle_sign', 1.0))
        self.offset = float(declare(self, 'heading_offset', 0.0))
        if cal:
            self.angle_sign = float(cal.get('angle_sign', self.angle_sign))
            self.offset = float(cal.get('heading_offset', self.offset))
        self.tracker = MarkerTracker(self, ids, str(declare(self, 'topic_fmt', '/overhead_camera/aruco_{id}')),
                                     str(declare(self, 'array_layout', 'id,x,y,theta')))
        self.bg = None
        if image_topic:
            self.create_subscription(Image, image_topic, self.on_image, qos_profile_sensor_data)
        self.pub = self.create_publisher(Image, 'debug_image', 1)
        self.create_timer(1.0 / 15.0, self.tick)
        self.get_logger().info('heading = %+.0f*theta + %.3f rad  (calibracion: %s)' %
                               (self.angle_sign, self.offset, 'si' if cal else 'no, valores por defecto'))

    def on_image(self, msg):
        if msg.encoding in ('bgr8', 'rgb8'):
            img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, 3)
            self.bg = img if msg.encoding == 'bgr8' else cv2.cvtColor(img, cv2.COLOR_RGB2BGR)

    def heading_of(self, theta):
        return wrap(self.angle_sign * theta + self.offset)

    def tick(self):
        img = self.bg.copy() if self.bg is not None else blank_canvas(self.canvas_w, self.canvas_h)
        vis = dict((i, (m.x, m.y, m.theta)) for i, m in self.tracker.visible(self.stale).items())
        draw_overlay(img, vis, self.robot_aruco, self.heading_of, self.board)
        out = Image()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'overhead_camera'
        out.height, out.width = img.shape[:2]
        out.encoding, out.step = 'bgr8', img.shape[1] * 3
        out.data = img.tobytes()
        self.pub.publish(out)
        if self.show:
            cv2.imshow('aruco_overlay', img)
            cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoOverlay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
