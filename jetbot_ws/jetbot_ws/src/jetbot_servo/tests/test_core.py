"""Pruebas sin ROS:  python3 -m pytest tests  (o  python3 tests/test_core.py)"""
import json
import math
import os
import random
import sys
from types import SimpleNamespace as NS

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from jetbot_servo.marker_parse import parse_marker_msg
from jetbot_servo.servo_core import (Params, TargetController, compute_calibration, wrap)


# ---------------- simulador de un robot diferencial visto desde arriba ----------------
class Sim(object):
    """Robot en la imagen (y hacia abajo). angular.z>0 => el angulo de imagen DISMINUYE."""

    def __init__(self, x, y, th, theta_off=0.0, ang_sign=1.0, delay=3, noise=0.0, w_scale=1.0):
        self.x, self.y, self.th = x, y, th
        self.off, self.sg, self.noise, self.ws = theta_off, ang_sign, noise, w_scale
        self.q = [(x, y, th)] * delay               # latencia de la camara
        self.ppm = 400.0                            # px por metro

    def step(self, v, w, dt=0.05):
        # el driver real tiene zona muerta: nada de velocidades pequenas
        self.th = wrap(self.th - w * self.ws * dt)
        self.x += v * math.cos(self.th) * self.ppm * dt
        self.y += v * math.sin(self.th) * self.ppm * dt
        self.q.append((self.x, self.y, self.th))
        return self.q.pop(0)

    def reading(self, state):
        x, y, th = state
        th_topic = (th - self.off) / self.sg
        return (x + random.gauss(0, self.noise), y + random.gauss(0, self.noise),
                wrap(th_topic + random.gauss(0, self.noise * 0.002)))


def run_route(targets, start, noise=1.5, off=0.7, sg=-1.0, max_t=240.0, **kw):
    random.seed(1)
    p = Params(turn_sign=-1.0, **kw)
    ctrl = TargetController(p)
    sim = Sim(start[0], start[1], start[2], theta_off=off, ang_sign=sg, noise=noise)
    state = (sim.x, sim.y, sim.th)
    v = w = 0.0
    reached, t, i = [], 0.0, 0
    worst_dist = 0.0
    while i < len(targets) and t < max_t:
        x, y, th_t = sim.reading(sim.q[0])
        heading = wrap(sg * th_t + off)             # lo que reconstruye visual_servo
        res = ctrl.update(x, y, heading, *targets[i])
        if res.arrived:
            reached.append(i)
            ctrl.reset()
            i += 1
            v = w = 0.0
        else:
            v, w = res.v, res.w
        sim.step(v, w)
        t += 0.05
    return reached, t


def test_route_four_markers():
    board = [(300, 180), (980, 180), (980, 540), (300, 540)]     # 4 ArUco del tablero (px)
    reached, t = run_route(board, (640, 360, 2.0))
    assert reached == [0, 1, 2, 3], (reached, t)
    print('ruta completa en %.1f s simulados' % t)


def test_route_with_noise_and_other_orientation():
    for start in [(100, 100, 0.0), (1200, 650, -2.5), (640, 360, 3.0)]:
        reached, t = run_route([(300, 180), (980, 540)], start, noise=3.0, off=-1.2, sg=1.0)
        assert reached == [0, 1], (start, reached)


def test_turn_sign_wrong_diverges():
    """Con el signo de giro equivocado no llega nunca: por eso existe la Fase 2."""
    ctrl = TargetController(Params(turn_sign=+1.0))
    sim = Sim(100, 100, 0.0)
    for _ in range(800):
        x, y, th = sim.q[0]
        res = ctrl.update(x, y, th, 900, 500)
        assert not res.arrived
        sim.step(res.v, res.w)


# ---------------- calibracion ----------------
def _calib_case(off, sg, spin_msg):
    th_a = 0.4
    th_img_a = wrap(sg * th_a + off)
    dir_a = th_img_a
    th_img_b = wrap(th_img_a + (-1.0 if sg > 0 else 1.0) * 0 + wrap(sg * spin_msg))
    th_b = (th_img_b - off) / sg
    return compute_calibration(dir_a, th_a, th_img_b, th_b, spin_msg)


def test_calibration_recovers_offset_and_signs():
    for off in (0.0, 1.0, -2.0, 3.0):
        for sg in (1.0, -1.0):
            for spin in (1.1, -1.1, 3.4):
                s, o, ts, notes = _calib_case(off, sg, spin)
                assert s == sg, (off, sg, spin, s, notes)
                assert abs(wrap(o - off)) < 1e-6, (off, o)
                assert ts == (1.0 if sg * spin > 0 else -1.0)


# ---------------- parser de mensajes ----------------
def test_parse_formats():
    assert parse_marker_msg(NS(data=json.dumps({'id': 23, 'x': 10.5, 'y': 20, 'angle': 1.0}))) == (10.5, 20.0, 1.0)
    assert parse_marker_msg(NS(data=json.dumps({'x': 1, 'y': 2}))) == (1.0, 2.0, None)
    assert parse_marker_msg(NS(data=[23.0, 5.0, 6.0, 0.3])) == (5.0, 6.0, 0.3)
    assert parse_marker_msg(NS(data=[5.0, 6.0, 0.3]), 'x,y,theta') == (5.0, 6.0, 0.3)
    q = NS(x=0.0, y=0.0, z=math.sin(0.4), w=math.cos(0.4))
    ps = NS(header=None, pose=NS(position=NS(x=3.0, y=4.0, z=0.0), orientation=q))
    x, y, t = parse_marker_msg(ps)
    assert (x, y) == (3.0, 4.0) and abs(t - 0.8) < 1e-9
    zero_q = NS(x=0.0, y=0.0, z=0.0, w=0.0)
    assert parse_marker_msg(NS(pose=NS(position=NS(x=1.0, y=2.0), orientation=zero_q))) == (1.0, 2.0, None)
    assert parse_marker_msg(NS(point=NS(x=1.0, y=2.0, z=0.0))) == (1.0, 2.0, None)
    assert parse_marker_msg(NS(x=1.0, y=2.0, theta=0.5)) == (1.0, 2.0, 0.5)
    assert parse_marker_msg(NS(data='no json')) is None


# ---------------- detector con OpenCV real ----------------
def test_detector_finds_ids_and_angle():
    import cv2
    import numpy as np
    from jetbot_servo.aruco_utils import ArucoDetector
    aruco = cv2.aruco
    d = aruco.getPredefinedDictionary(aruco.DICT_4X4_100)
    gen = getattr(aruco, 'generateImageMarker', None) or aruco.drawMarker
    canvas = np.full((600, 900), 255, np.uint8)
    for mid, (cx, cy) in {20: (200, 150), 55: (600, 400)}.items():
        m = gen(d, mid, 120)
        canvas[cy - 60:cy + 60, cx - 60:cx + 60] = m
    # rotar el segundo marcador 90 grados en torno a su centro
    M = cv2.getRotationMatrix2D((600, 400), -90, 1.0)       # +90 deg visual (horario en pantalla)
    rot = cv2.warpAffine(canvas, M, (900, 600), borderValue=255)
    canvas2 = canvas.copy()
    canvas2[330:470, 530:670] = rot[330:470, 530:670]
    det = ArucoDetector('DICT_4X4_100')
    found = dict((m[0], m) for m in det.detect(canvas2))
    assert set(found) == {20, 55}, found.keys()
    assert abs(found[20][1] - 200) < 2 and abs(found[20][2] - 150) < 2
    assert abs(found[20][3]) < 0.05                           # sin rotar: angulo 0
    assert abs(abs(found[55][3]) - math.pi / 2) < 0.05        # rotado 90 deg
    print('angulos:', found[20][3], found[55][3])


if __name__ == '__main__':
    for name, fn in sorted(globals().items()):
        if name.startswith('test_'):
            fn()
            print('OK', name)
