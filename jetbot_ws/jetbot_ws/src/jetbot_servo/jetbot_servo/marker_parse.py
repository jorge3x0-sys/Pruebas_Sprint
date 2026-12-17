"""Convierte el mensaje de un topic /overhead_camera/aruco_<id> en (x, y, theta).

No sabemos con certeza que tipo de mensaje publica el software de la camara del I3L7, asi que
se aceptan los formatos habituales (por "duck typing"):
  * std_msgs/String con JSON      {"id":23,"x":..,"y":..,"angle":..}   (formato de aruco_detector)
  * geometry_msgs/PoseStamped, Pose, PoseWithCovarianceStamped        (theta = yaw del cuaternion)
  * geometry_msgs/PointStamped, Point, Vector3, Pose2D                (Pose2D trae theta)
  * std_msgs/Float32MultiArray / Float64MultiArray                    (ver array_layout)
Devuelve None si no entiende el mensaje.  theta puede ser None si el mensaje no trae orientacion.
"""
import json
import math

_X = ('x', 'cx', 'u')
_Y = ('y', 'cy', 'v')
_T = ('theta', 'angle', 'yaw', 'rotation', 'heading')


def _first(d, keys):
    for k in keys:
        if k in d and d[k] is not None:
            return float(d[k])
    return None


def _quat_yaw(q):
    n = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
    if n < 1e-9:
        return None
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def parse_marker_msg(msg, array_layout='id,x,y,theta'):
    # --- datos "planos": String JSON o array numerico ---
    if hasattr(msg, 'data'):
        d = msg.data
        if isinstance(d, str):
            try:
                obj = json.loads(d)
            except ValueError:
                return None
            if not isinstance(obj, dict):
                return None
            x, y, t = _first(obj, _X), _first(obj, _Y), _first(obj, _T)
            return (x, y, t) if x is not None and y is not None else None
        try:
            values = list(d)
        except TypeError:
            return None
        fields = [f.strip() for f in array_layout.split(',')]
        obj = dict(zip(fields, values))
        x, y, t = _first(obj, _X), _first(obj, _Y), _first(obj, _T)
        return (x, y, t) if x is not None and y is not None else None

    # --- poses ---
    p = msg
    if hasattr(p, 'point'):                      # PointStamped
        p = p.point
    for _ in range(2):                           # PoseStamped -> Pose ; PoseWithCovarianceStamped
        if hasattr(p, 'pose'):
            p = p.pose
    if hasattr(p, 'position'):
        theta = _quat_yaw(p.orientation) if hasattr(p, 'orientation') else None
        return (float(p.position.x), float(p.position.y), theta)

    # --- Point / Vector3 / Pose2D ---
    if hasattr(p, 'x') and hasattr(p, 'y'):
        theta = float(p.theta) if hasattr(p, 'theta') else None
        return (float(p.x), float(p.y), theta)
    return None
