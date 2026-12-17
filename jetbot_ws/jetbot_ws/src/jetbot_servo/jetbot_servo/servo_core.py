"""Logica de control del visual servoing, sin dependencias de ROS (se puede probar sola).

Convenio: todo se calcula en el plano de la IMAGEN de la camara cenital
(x hacia la derecha, y hacia abajo, angulos = atan2(dy, dx)).

turn_sign = signo de  d(rumbo_en_imagen)/d(angular.z).
  Con la camara mirando al tablero sin espejo, un giro antihorario del robot
  (angular.z > 0) en la imagen DISMINUYE el angulo (porque y va hacia abajo),
  asi que lo normal es turn_sign = -1.  La fase 2 (calibrate) lo mide.
"""
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def sign(x):
    return 1.0 if x >= 0.0 else -1.0


class Params(object):
    def __init__(self, **kw):
        # --- llegada / alineacion ---
        self.arrive_dist = 35.0      # px: umbral de llegada
        self.align_tol = 0.12        # rad: error de rumbo para pasar de girar a avanzar
        self.realign_tol = 0.55      # rad: si el error crece mas, vuelve a girar en el sitio
        self.no_realign_dist = 90.0  # px: cerca del objetivo no se vuelve a girar en el sitio
        # --- ganancias (proporcionales al error en pixeles / radianes) ---
        self.kw = 1.6                # (rad/s) por rad, giro en el sitio
        self.wmin = 0.45
        self.wmax = 1.2
        self.kv = 0.0006             # (m/s) por pixel
        self.vmin = 0.06
        self.vmax = 0.14
        self.kh = 1.5                # correccion de rumbo mientras avanza
        self.wh_max = 0.8
        # --- signo ---
        self.turn_sign = -1.0
        for k, v in kw.items():
            if not hasattr(self, k):
                raise AttributeError('parametro desconocido: ' + k)
            setattr(self, k, v)


class Result(object):
    __slots__ = ('v', 'w', 'state', 'dist', 'err', 'arrived')

    def __init__(self, v, w, state, dist, err, arrived=False):
        self.v, self.w, self.state = v, w, state
        self.dist, self.err, self.arrived = dist, err, arrived


class TargetController(object):
    """Girar en el sitio hasta encarar el objetivo y luego avanzar corrigiendo el rumbo."""

    def __init__(self, params):
        self.p = params
        self.state = 'ROTATE'

    def reset(self):
        self.state = 'ROTATE'

    def update(self, rx, ry, heading, tx, ty):
        p = self.p
        dx, dy = tx - rx, ty - ry
        dist = math.hypot(dx, dy)
        err = wrap(math.atan2(dy, dx) - heading)   # >0: el objetivo esta a "mayor angulo de imagen"

        if dist <= p.arrive_dist:
            return Result(0.0, 0.0, 'ARRIVED', dist, err, True)

        if self.state == 'ROTATE' and abs(err) <= p.align_tol:
            self.state = 'DRIVE'
        elif (self.state == 'DRIVE' and abs(err) > p.realign_tol
              and dist > p.no_realign_dist):
            self.state = 'ROTATE'

        if self.state == 'ROTATE':
            w = clamp(p.kw * abs(err), p.wmin, p.wmax) * sign(err) * p.turn_sign
            return Result(0.0, w, 'ROTATE', dist, err)

        v = clamp(p.kv * dist, p.vmin, p.vmax)
        v *= max(0.35, math.cos(clamp(err, -1.2, 1.2)))      # frena si va mal encarado
        w = p.turn_sign * clamp(p.kh * err, -p.wh_max, p.wh_max)
        return Result(v, w, 'DRIVE', dist, err)


def circ_mean(angles):
    return math.atan2(sum(math.sin(a) for a in angles), sum(math.cos(a) for a in angles))


def compute_calibration(dir_a, theta_a, dir_b, theta_b, spin_dtheta_msg, min_spin=0.3):
    """Calcula (angle_sign, heading_offset, turn_sign, notas) a partir de la secuencia de calibracion:

        avance A  ->  giro con angular.z > 0  ->  avance B

      dir_a, dir_b      : direccion del movimiento en la imagen, atan2(dy, dx), en cada avance
      theta_a, theta_b  : angulo del marcador (segun el topic) justo antes de cada avance
      spin_dtheta_msg   : variacion acumulada (sin saltos de +-pi) del angulo del topic durante el giro

    heading_imagen = angle_sign * theta_topic + heading_offset
    """
    notes = []
    best = None
    for s in (1.0, -1.0):
        off_a = wrap(dir_a - s * theta_a)
        off_b = wrap(dir_b - s * theta_b)
        inconsist = abs(wrap(off_b - off_a))
        if best is None or inconsist < best[0] - 1e-9:
            best = (inconsist, s, off_a, off_b)
    inconsist, angle_sign, off_a, off_b = best

    if abs(spin_dtheta_msg) < min_spin:
        angle_sign = 1.0
        off_a, off_b = wrap(dir_a - theta_a), wrap(dir_b - theta_b)
        inconsist = abs(wrap(off_b - off_a))
        notes.append('El robot giro poco (%.2f rad): no se puede decidir el signo del angulo del '
                     'topic, se asume +1.' % abs(spin_dtheta_msg))
    if inconsist > 0.5:
        notes.append('Los dos avances dan offsets distintos (%.2f rad): el angulo del topic no es '
                     'coherente con el movimiento. Repite la calibracion con mas espacio.' % inconsist)

    offset = circ_mean([off_a, off_b])
    turn_sign = sign(angle_sign * spin_dtheta_msg)   # d(rumbo_imagen)/d(angular.z)
    return angle_sign, offset, turn_sign, notes
