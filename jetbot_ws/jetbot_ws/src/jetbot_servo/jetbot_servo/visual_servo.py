"""Fases 3 y 4: visual servoing con la camara cenital (sin odometria, sin Nav2).

Control en pixeles: gira en el sitio hasta encarar el ArUco objetivo y avanza corrigiendo el
rumbo, con velocidades proporcionales al error y un umbral de llegada en pixeles.

    # Fase 3: solo el primer ArUco
    ros2 launch jetbot_servo servo.launch.py group:=6 robot_aruco:=51 targets:=20
    # Fase 4: ruta completa
    ros2 launch jetbot_servo servo.launch.py group:=6 robot_aruco:=51 targets:=20,21,23,22

Registro del error: ~/servo_logs/servo_<fecha>.csv  (graficar con tools/plot_error.py)
"""
import csv
import math
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from jetbot_servo import calib
from jetbot_servo.servo_core import Params, TargetController, wrap
from jetbot_servo.tracker import MarkerTracker, declare


class VisualServo(Node):
    def __init__(self):
        super().__init__('visual_servo')
        self.robot_aruco = int(declare(self, 'robot_aruco', 51))
        self.targets = [int(t) for t in str(declare(self, 'targets', '20,21,23,22')).split(',') if t.strip()]
        self.stale = float(declare(self, 'stale', 0.5))
        self.pause = float(declare(self, 'pause_at_target', 1.0))
        self.target_timeout = float(declare(self, 'target_timeout', 120.0))
        rate = float(declare(self, 'rate', 20.0))

        # --- calibracion (fichero) o valores a mano ---
        cal = calib.load(str(declare(self, 'calib_file', calib.DEFAULT_FILE))) \
            if bool(declare(self, 'use_calib', True)) else {}
        self.angle_sign = float(cal.get('angle_sign', declare(self, 'angle_sign', 1.0)))
        self.offset = float(cal.get('heading_offset', declare(self, 'heading_offset', 0.0)))
        turn_sign = float(cal.get('turn_sign', declare(self, 'turn_sign', -1.0)))

        names = ['arrive_dist', 'align_tol', 'realign_tol', 'no_realign_dist', 'kw', 'wmin', 'wmax',
                 'kv', 'vmin', 'vmax', 'kh', 'wh_max']
        defaults = Params()
        kw = dict((n, float(declare(self, n, getattr(defaults, n)))) for n in names)
        self.ctrl = TargetController(Params(turn_sign=turn_sign, **kw))

        self.tracker = MarkerTracker(self, [self.robot_aruco] + self.targets,
                                     str(declare(self, 'topic_fmt', '/overhead_camera/aruco_{id}')),
                                     str(declare(self, 'array_layout', 'id,x,y,theta')))
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.idx = 0
        self.done = False
        self.pause_until = 0.0
        now = time.monotonic()
        self.t_start = now
        self.t_target = now
        self.t_print = 0.0

        logdir = os.path.expanduser('~/servo_logs')
        os.makedirs(logdir, exist_ok=True)
        self.log_path = os.path.join(logdir, 'servo_%s.csv' % time.strftime('%Y%m%d_%H%M%S'))
        self.log_f = open(self.log_path, 'w')
        self.log = csv.writer(self.log_f)
        self.log.writerow(['t', 'target', 'state', 'dist_px', 'err_rad', 'v', 'w', 'rx', 'ry', 'heading'])

        self.get_logger().info('Ruta: %s | robot ArUco %d | turn_sign=%+d angle_sign=%+d offset=%.3f' %
                               (self.targets, self.robot_aruco, turn_sign, self.angle_sign, self.offset))
        self.get_logger().info('Registro del error en %s' % self.log_path)
        self.create_timer(1.0 / rate, self.tick)

    def send(self, v, w):
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.pub.publish(cmd)

    def stop(self):
        self.send(0.0, 0.0)

    def next_target(self, ok, now):
        tid = self.targets[self.idx]
        self.get_logger().info('ArUco %d: %s' % (tid, 'ALCANZADO' if ok else 'FALLADO (timeout)'))
        self.idx += 1
        self.ctrl.reset()
        self.pause_until = now + self.pause
        self.t_target = now + self.pause
        if self.idx >= len(self.targets):
            self.done = True
            self.get_logger().info('Ruta terminada.')
            self.log_f.flush()

    def tick(self):
        now = time.monotonic()
        if self.done or now < self.pause_until:
            self.stop()
            return

        robot = self.tracker.get(self.robot_aruco, self.stale)
        if robot is None or robot.theta is None:
            self.stop()
            self.get_logger().warn('No veo el ArUco del robot (%d) o no trae angulo: parado' %
                                   self.robot_aruco, throttle_duration_sec=2.0)
            self.t_target += 1.0 / 20.0            # el tiempo sin verlo no cuenta para el timeout
            return
        tid = self.targets[self.idx]
        target = self.tracker.last(tid)
        if target is None:
            self.stop()
            self.get_logger().warn('Aun no he visto el ArUco objetivo %d' % tid, throttle_duration_sec=2.0)
            self.t_target += 1.0 / 20.0
            return

        heading = wrap(self.angle_sign * robot.theta + self.offset)
        res = self.ctrl.update(robot.x, robot.y, heading, target.x, target.y)
        self.log.writerow(['%.3f' % (now - self.t_start), tid, res.state, '%.1f' % res.dist,
                           '%.4f' % res.err, '%.3f' % res.v, '%.3f' % res.w,
                           '%.1f' % robot.x, '%.1f' % robot.y, '%.4f' % heading])
        if res.arrived:
            self.stop()
            self.next_target(True, now)
            return
        if now - self.t_target > self.target_timeout:
            self.stop()
            self.next_target(False, now)
            return
        self.send(res.v, res.w)
        if now - self.t_print > 1.0:
            self.t_print = now
            self.get_logger().info('-> ArUco %d | %-6s | dist %6.1f px | error rumbo %+6.1f deg | v %.2f w %+.2f' %
                                   (tid, res.state, res.dist, math.degrees(res.err), res.v, res.w))


def main(args=None):
    rclpy.init(args=args)
    node = VisualServo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop()
            node.stop()
        except Exception:
            pass
        node.log_f.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
