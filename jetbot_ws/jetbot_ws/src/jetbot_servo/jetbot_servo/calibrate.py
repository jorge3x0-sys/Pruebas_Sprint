"""Fase 2 (sentido de giro) + calibracion del frente del robot.

Secuencia (el robot debe verse en la camara y tener ~40 cm libres):
    1. avance recto  (mide hacia donde se mueve en la imagen)
    2. giro con angular.z = +0.5 durante 2 s   <- la prueba de la Fase 2
    3. avance recto  (comprueba que el angulo del marcador sigue al frente tras girar)
Resultado: turn_sign, angle_sign y heading_offset, impresos y guardados en ~/.jetbot_servo_calib.json
(los usan visual_servo y aruco_overlay).

    ros2 run jetbot_servo calibrate --ros-args -r __ns:=/robot6 -p robot_aruco:=51
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from jetbot_servo import calib
from jetbot_servo.servo_core import compute_calibration, wrap
from jetbot_servo.tracker import MarkerTracker, declare


def deg(r):
    return math.degrees(r)


class Calibrate(Node):
    def __init__(self):
        super().__init__('calibrate')
        self.robot_aruco = int(declare(self, 'robot_aruco', 51))
        self.v = float(declare(self, 'forward_speed', 0.10))
        self.t_fwd = float(declare(self, 'forward_time', 1.5))
        self.w = float(declare(self, 'spin_w', 0.5))              # lo que pide el enunciado
        self.t_spin = float(declare(self, 'spin_time', 2.0))
        self.t_settle = float(declare(self, 'settle_time', 0.8))
        self.min_move = float(declare(self, 'min_move', 15.0))    # en unidades del topic (px)
        self.calib_file = str(declare(self, 'calib_file', calib.DEFAULT_FILE))
        self.tracker = MarkerTracker(self, [self.robot_aruco],
                                     str(declare(self, 'topic_fmt', '/overhead_camera/aruco_{id}')),
                                     str(declare(self, 'array_layout', 'id,x,y,theta')))
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.steps = [('avance A', self.v, 0.0, self.t_fwd),
                      ('reposo', 0.0, 0.0, self.t_settle),
                      ('giro', 0.0, self.w, self.t_spin),
                      ('reposo', 0.0, 0.0, self.t_settle),
                      ('avance B', self.v, 0.0, self.t_fwd),
                      ('reposo', 0.0, 0.0, self.t_settle)]
        self.i = -1                  # -1 = esperando a ver el robot
        self.t0 = time.monotonic()
        self.entry = []              # (x, y, theta, acumulado_theta) al entrar en cada paso
        self.acc = 0.0
        self.prev_theta = None
        self.finished = False
        self.create_timer(0.05, self.tick)
        self.get_logger().info('Calibracion: el robot se movera. Ctrl+C para abortar.')

    def say(self, text):
        self.get_logger().info(text)

    def stop(self):
        self.pub.publish(Twist())

    def tick(self):
        if self.finished:
            return
        now = time.monotonic()
        m = self.tracker.get(self.robot_aruco, 0.5)
        if m is not None and m.theta is not None:
            if self.prev_theta is not None:
                self.acc += wrap(m.theta - self.prev_theta)
            self.prev_theta = m.theta

        if self.i == -1:
            if m is None:
                if now - self.t0 > 15.0:
                    self.get_logger().error('No veo el ArUco %d en 15 s. Abortando.' % self.robot_aruco)
                    self.finished = True
                else:
                    self.get_logger().warn('Esperando a ver el ArUco %d...' % self.robot_aruco,
                                           throttle_duration_sec=2.0)
                return
            if m.theta is None:
                self.get_logger().error('El topic no trae orientacion (theta): este calibrado no '
                                        'puede continuar. Ver README, seccion "Si el topic no trae angulo".')
                self.finished = True
                return
            self._enter(0, m, now)
            return

        if m is None:                              # se perdio de vista: parar y esperar
            self.stop()
            self.t_step += 0.05                    # no cuenta el tiempo sin verlo
            self.get_logger().warn('Marcador perdido, pausa...', throttle_duration_sec=2.0)
            return

        name, v, w, dur = self.steps[self.i]
        if now - self.t_step < dur:
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = v, w
            self.pub.publish(cmd)
            return
        if self.i + 1 < len(self.steps):
            self._enter(self.i + 1, m, now)
        else:
            self._enter(len(self.steps), m, now)
            self.stop()
            self.finish()

    def _enter(self, i, m, now):
        self.i = i
        self.t_step = now
        self.entry.append((m.x, m.y, m.theta, self.acc))
        if i < len(self.steps):
            self.say('Paso %d/%d: %s' % (i + 1, len(self.steps), self.steps[i][0]))

    def finish(self):
        self.finished = True
        e = self.entry
        ax, ay, ath, _ = e[0]
        bx, by, _, _ = e[2]
        cx, cy, cth, _ = e[4]
        dx, dy = e[6][0], e[6][1]
        move_a, move_b = math.hypot(bx - ax, by - ay), math.hypot(dx - cx, dy - cy)
        if move_a < self.min_move or move_b < self.min_move:
            self.get_logger().error('El robot casi no se movio (%.1f y %.1f). Sube forward_speed o '
                                    'revisa motores/min_power. Nada guardado.' % (move_a, move_b))
            return
        dir_a, dir_b = math.atan2(by - ay, bx - ax), math.atan2(dy - cy, dx - cx)
        spin = e[3][3] - e[2][3]                      # variacion acumulada durante el giro
        angle_sign, offset, turn_sign, notes = compute_calibration(dir_a, ath, dir_b, cth, spin)

        rate = abs(spin) / self.t_spin
        self.say('--------------- RESULTADO ---------------')
        self.say('Con angular.z = %+.2f durante %.1f s, el angulo del marcador cambio %+.1f deg '
                 '(%.2f rad/s reales).' % (self.w, self.t_spin, deg(spin), rate))
        self.say('=> turn_sign = %+d  (en la imagen el giro %s signo que en el mundo)' %
                 (turn_sign, 'tiene el MISMO' if turn_sign > 0 else 'tiene DISTINTO'))
        self.say('=> angle_sign = %+d,  heading_offset = %.3f rad (%.1f deg)' %
                 (angle_sign, offset, deg(offset)))
        for n in notes:
            self.get_logger().warn(n)
        path = calib.save({'turn_sign': turn_sign, 'angle_sign': angle_sign,
                           'heading_offset': offset, 'measured_spin_rate': rate,
                           'commanded_spin_rate': self.w}, self.calib_file)
        self.say('Guardado en %s' % path)


def main(args=None):
    rclpy.init(args=args)
    node = Calibrate()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
