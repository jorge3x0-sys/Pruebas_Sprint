"""Suscripcion a los topics /overhead_camera/aruco_<id> sin conocer de antemano su tipo de mensaje."""
import time
from importlib import import_module

from rclpy.qos import qos_profile_sensor_data

from jetbot_servo.marker_parse import parse_marker_msg


class Marker(object):
    __slots__ = ('id', 'x', 'y', 'theta', 'stamp')

    def __init__(self, mid, x, y, theta, stamp):
        self.id, self.x, self.y, self.theta, self.stamp = mid, x, y, theta, stamp


def declare(node, name, default):
    node.declare_parameter(name, default)
    return node.get_parameter(name).value


def msg_class(type_str):
    """'geometry_msgs/msg/PoseStamped' -> clase (valido en cualquier distro de ROS 2)."""
    pkg, _, name = type_str.split('/')
    return getattr(import_module(pkg + '.msg'), name)


class MarkerTracker(object):
    def __init__(self, node, ids, topic_fmt='/overhead_camera/aruco_{id}',
                 array_layout='id,x,y,theta'):
        self.node = node
        self.ids = list(ids)
        self.topic_fmt = topic_fmt
        self.array_layout = array_layout
        self.markers = {}            # id -> Marker (ultimo recibido)
        self._subs = {}
        self._warned = set()
        self._timer = node.create_timer(1.0, self._discover)
        self._discover()

    # El topic de un ArUco solo existe mientras la camara lo publica: se reintenta cada segundo.
    def _discover(self):
        pending = [i for i in self.ids if i not in self._subs]
        if not pending:
            return
        topics = dict(self.node.get_topic_names_and_types())
        for i in pending:
            name = self.topic_fmt.format(id=i)
            types = topics.get(name)
            if not types:
                continue
            try:
                cls = msg_class(types[0])
            except (ImportError, AttributeError, ValueError):
                if i not in self._warned:
                    self.node.get_logger().error('No puedo importar el tipo %s de %s' % (types[0], name))
                    self._warned.add(i)
                continue
            self._subs[i] = self.node.create_subscription(
                cls, name, lambda m, mid=i: self._cb(mid, m), qos_profile_sensor_data)
            self.node.get_logger().info('Suscrito a %s [%s]' % (name, types[0]))

    def _cb(self, mid, msg):
        parsed = parse_marker_msg(msg, self.array_layout)
        if parsed is None:
            if mid not in self._warned:
                self.node.get_logger().error(
                    'Mensaje de aruco_%d no reconocido (%s). Revisa marker_parse.py' % (mid, type(msg)))
                self._warned.add(mid)
            return
        x, y, theta = parsed
        self.markers[mid] = Marker(mid, x, y, theta, time.monotonic())

    def get(self, mid, max_age=0.5):
        """Marcador visto hace menos de max_age segundos (None si no se detecta ahora)."""
        m = self.markers.get(mid)
        if m is None or time.monotonic() - m.stamp > max_age:
            return None
        return m

    def last(self, mid):
        """Ultima posicion conocida, aunque ya no se vea (para los ArUco fijos del tablero)."""
        return self.markers.get(mid)

    def visible(self, max_age=0.5):
        now = time.monotonic()
        return dict((i, m) for i, m in self.markers.items() if now - m.stamp <= max_age)
