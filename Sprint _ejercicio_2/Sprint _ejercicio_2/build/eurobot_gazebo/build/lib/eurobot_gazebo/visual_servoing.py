import math
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Point, Twist


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class VisualServoingController(Node):
    def __init__(self):
        super().__init__('visual_servoing_controller')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        self.declare_parameter('robot_aruco_id', 52)
        self.declare_parameter('modo', 'ruta')  # 'uno' o 'ruta'
        self.declare_parameter('signo_giro', -1.0)
        self.declare_parameter('cmd_vel_topic', '')

        self.robot_id = self.get_parameter('robot_aruco_id').value
        self.modo = self.get_parameter('modo').value
        self.signo_giro = float(self.get_parameter('signo_giro').value)
        param_cmd = self.get_parameter('cmd_vel_topic').value

        self.ruta_ids = [20, 21, 22, 23]
        self.indice_objetivo = 0

        self.raw_robot_pose = None
        self.last_robot_msg_time = 0.0
        self.objetivos_memoria = {}

        # Variables para auto-calibrar el ángulo real de avance del robot
        self.calibrado = False
        self.calib_start_pose = None
        self.calib_start_time = None
        self.offset_yaw = 0.0

        self.create_subscription(
            Point, f'/overhead_camera/aruco_{self.robot_id}', self.robot_cb, 10
        )
        for aid in self.ruta_ids:
            self.create_subscription(
                Point,
                f'/overhead_camera/aruco_{aid}',
                lambda msg, marker_id=aid: self.target_cb(msg, marker_id),
                10,
            )

        cmd_topic = param_cmd if param_cmd else self.detectar_topic_cmd_vel()
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)

        self.kp_ang = 1.0
        self.kp_lin = 0.0022
        self.max_lin = 0.16
        self.max_ang = 0.45
        self.umbral_llegada_px = 18.0

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info(
            f'=== Visual Servoing Auto-Calibrado === ID: {self.robot_id} | Modo: {self.modo}'
        )

    def detectar_topic_cmd_vel(self):
        topics_activos = dict(self.get_topic_names_and_types())
        if '/cmd_vel' in topics_activos:
            return '/cmd_vel'
        for topic_name, types in topics_activos.items():
            if 'geometry_msgs/msg/Twist' in types and 'cmd_vel' in topic_name:
                return topic_name
        return '/cmd_vel'

    def robot_cb(self, msg):
        self.raw_robot_pose = (msg.x, msg.y, msg.z)
        self.last_robot_msg_time = self.get_clock().now().nanoseconds / 1e9

    def target_cb(self, msg, marker_id):
        if marker_id not in self.objetivos_memoria:
            self.objetivos_memoria[marker_id] = (msg.x, msg.y)
            self.get_logger().info(
                f'Memorizado ArUco {marker_id} en ({msg.x:.1f}, {msg.y:.1f}) px'
            )

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def control_loop(self):
        if self.raw_robot_pose is None:
            return

        now_sec = self.get_clock().now().nanoseconds / 1e9
        if now_sec == 0.0:
            return

        if (now_sec - self.last_robot_msg_time) > 0.35:
            self.stop_robot()
            return

        rx, ry, raw_yaw = self.raw_robot_pose

        # PASO 0: Auto-calibración de 0.6s avanzando recto para medir el frente real del robot
        if not self.calibrado:
            if self.calib_start_pose is None:
                self.calib_start_pose = (rx, ry, raw_yaw)
                self.calib_start_time = now_sec
                self.get_logger().info('Calibrando orientación real de avance (0.6s)...')
                return

            elapsed = now_sec - self.calib_start_time
            if elapsed < 0.6:
                cmd = Twist()
                cmd.linear.x = 0.12
                self.cmd_pub.publish(cmd)
                return
            else:
                self.stop_robot()
                sx, sy, syaw = self.calib_start_pose
                dx_move = rx - sx
                dy_move = ry - sy
                dist_move = math.hypot(dx_move, dy_move)
                if dist_move > 5.0:
                    real_heading = math.atan2(dy_move, dx_move)
                    self.offset_yaw = normalize_angle(real_heading - syaw)
                    self.calibrado = True
                    self.get_logger().info(
                        f'Calibración OK | Desfase ArUco-Robot detectado: {math.degrees(self.offset_yaw):.1f}°'
                    )
                else:
                    # Si no se movió suficiente, reintentar
                    self.calib_start_pose = None
                return

        # Rumbo real corregido del robot
        ryaw = normalize_angle(raw_yaw + self.offset_yaw)

        if self.indice_objetivo >= len(self.ruta_ids):
            self.get_logger().info('¡RUTA COMPLETA! Todos los ArUco (20-23) alcanzados.')
            self.stop_robot()
            rclpy.shutdown()
            return

        target_id = self.ruta_ids[self.indice_objetivo]
        if target_id not in self.objetivos_memoria:
            self.get_logger().warn(
                f'Esperando ver ArUco {target_id} en la imagen...', throttle_duration_sec=2.0
            )
            return

        tx, ty = self.objetivos_memoria[target_id]
        dx = tx - rx
        dy = ty - ry
        dist_px = math.hypot(dx, dy)

        target_yaw = math.atan2(dy, dx)
        err_yaw = normalize_angle(target_yaw - ryaw)

        if dist_px <= self.umbral_llegada_px:
            self.stop_robot()
            self.get_logger().info(
                f'[ALCANZADO] ArUco {target_id} alcanzado | Error final: {dist_px:.1f} px'
            )
            if self.modo == 'uno':
                rclpy.shutdown()
                return
            self.indice_objetivo += 1
            return

        cmd = Twist()
        ang_vel = self.signo_giro * self.kp_ang * err_yaw
        cmd.angular.z = max(-self.max_ang, min(self.max_ang, ang_vel))

        # Gira en el sitio hasta encarar (< 12°); luego avanza directo al objetivo
        if abs(err_yaw) > 0.21:
            cmd.linear.x = 0.0
        else:
            lin_vel = self.kp_lin * dist_px
            cmd.linear.x = max(0.05, min(self.max_lin, lin_vel))
        
        self.get_logger().info(
            f'[ArUco {target_id}] Error dist: {dist_px:.1f} px | Error ang: {math.degrees(err_yaw):.1f}°',
            throttle_duration_sec=0.4,
        )
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = VisualServoingController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
