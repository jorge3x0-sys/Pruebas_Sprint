"""Driver del JetBot: /robot<N>/cmd_vel (Twist) -> motores.

Backends:
  jetbot   : libreria `jetbot` de NVIDIA (jetbot.Robot, Adafruit MotorHAT).  [por defecto]
  adafruit : Adafruit_MotorHAT directo (motor 1 = izq, motor 2 = der)
  dummy    : no mueve nada, solo imprime (para probar sin hardware)
"""
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from jetbot_servo.tracker import declare


class JetbotBackend(object):
    def __init__(self):
        from jetbot import Robot
        self.robot = Robot()

    def set(self, left, right):
        self.robot.set_motors(left, right)

    def stop(self):
        self.robot.stop()


class AdafruitBackend(object):
    def __init__(self, addr=0x60):
        from Adafruit_MotorHAT import Adafruit_MotorHAT
        self.mh = Adafruit_MotorHAT
        self.hat = Adafruit_MotorHAT(addr=addr)
        self.left = self.hat.getMotor(1)
        self.right = self.hat.getMotor(2)

    def _drive(self, motor, value):
        motor.setSpeed(int(min(255, abs(value) * 255)))
        if value > 0:
            motor.run(self.mh.FORWARD)
        elif value < 0:
            motor.run(self.mh.BACKWARD)
        else:
            motor.run(self.mh.RELEASE)

    def set(self, left, right):
        self._drive(self.left, left)
        self._drive(self.right, right)

    def stop(self):
        self.set(0.0, 0.0)


class DummyBackend(object):
    def set(self, left, right):
        print('[dummy] left=%.2f right=%.2f' % (left, right))

    def stop(self):
        print('[dummy] stop')


class JetbotDriver(Node):
    def __init__(self):
        super().__init__('jetbot_driver')
        backend = declare(self, 'backend', 'jetbot')
        self.wheel_sep = float(declare(self, 'wheel_separation', 0.12))      # m
        self.max_wheel_speed = float(declare(self, 'max_wheel_speed', 0.30))  # m/s con motor = 1.0
        self.min_power = float(declare(self, 'min_power', 0.30))             # zona muerta de los motores
        self.left_gain = float(declare(self, 'left_gain', 1.0))              # para compensar que se vaya de lado
        self.right_gain = float(declare(self, 'right_gain', 1.0))
        self.timeout = float(declare(self, 'cmd_timeout', 0.5))              # watchdog (s)

        self.hw = {'jetbot': JetbotBackend, 'adafruit': AdafruitBackend,
                   'dummy': DummyBackend}[backend]()
        self.hw.stop()
        self.last_cmd = time.monotonic()
        self.moving = False
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_timer(0.1, self.watchdog)
        self.get_logger().info('JetBot listo (%s) escuchando en %s' %
                               (backend, self.resolve_topic_name('cmd_vel')))

    def on_cmd(self, msg):
        self.last_cmd = time.monotonic()
        v, w = msg.linear.x, msg.angular.z
        left = (v - w * self.wheel_sep / 2.0) / self.max_wheel_speed
        right = (v + w * self.wheel_sep / 2.0) / self.max_wheel_speed
        peak = max(abs(left), abs(right))
        if peak > 1.0:                       # conserva la relacion entre ruedas
            left, right = left / peak, right / peak
        left, right = self._deadzone(left), self._deadzone(right)
        self.moving = (left != 0.0 or right != 0.0)
        self.hw.set(max(-1.0, min(1.0, left * self.left_gain)),
                    max(-1.0, min(1.0, right * self.right_gain)))

    def _deadzone(self, m):
        if abs(m) < 0.02:
            return 0.0
        return m if abs(m) >= self.min_power else self.min_power * (1.0 if m > 0 else -1.0)

    def watchdog(self):
        if self.moving and time.monotonic() - self.last_cmd > self.timeout:
            self.hw.stop()
            self.moving = False
            self.get_logger().warn('Sin cmd_vel: motores parados')

    def shutdown(self):
        self.hw.stop()


def main(args=None):
    rclpy.init(args=args)
    node = JetbotDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
