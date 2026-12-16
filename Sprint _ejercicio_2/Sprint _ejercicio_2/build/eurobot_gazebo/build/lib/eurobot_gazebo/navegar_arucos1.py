import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


def euler_to_quaternion(yaw):
    """Convierte un ángulo yaw (radianes) a cuaternión (z, w)."""
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class EurobotNavigator(Node):
    def __init__(self):
        super().__init__('eurobot_navigator')
        # Activar reloj de simulación para sincronizar con Gazebo y Nav2
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        self._action_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        # Coordenadas en metros (origen en esquina inferior izquierda, tablero 3.0m x 2.0m)
        self.waypoints = [
            ("ArUco 1 (Sup-Izq)",  0.60, 1.40, 0.0),
            ("ArUco 2 (Sup-Der)",  2.40, 1.40, -math.pi / 2),
            ("ArUco 3 (Inf-Der)",  2.40, 0.60, math.pi),
            ("ArUco 4 (Inf-Izq)",  0.60, 0.60, math.pi / 2),
            ("Centro del tablero", 1.50, 1.00, 0.0),
        ]
        self.current_index = 0

    def send_next_goal(self):
        if self.current_index >= len(self.waypoints):
            self.get_logger().info('¡Recorrido completo! El robot ha vuelto al centro.')
            rclpy.shutdown()
            return

        nombre, x, y, yaw = self.waypoints[self.current_index]

        self.get_logger().info('Esperando al servidor /navigate_to_pose...')
        self._action_client.wait_for_server()

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        # stamp = 0 evita rechazos por desfase de reloj entre nodos
        goal_msg.pose.header.stamp.sec = 0
        goal_msg.pose.header.stamp.nanosec = 0

        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.position.z = 0.0

        qz, qw = euler_to_quaternion(yaw)
        goal_msg.pose.pose.orientation.x = 0.0
        goal_msg.pose.pose.orientation.y = 0.0
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw

        self.get_logger().info(
            f'[{self.current_index + 1}/{len(self.waypoints)}] Yendo a {nombre} -> (x={x:.2f} m, y={y:.2f} m)'
        )
        self._send_goal_future = self._action_client.send_goal_async(goal_msg)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Objetivo rechazado por Nav2. Revisa la terminal de navigation.launch.py.')
            self.current_index += 1
            self.send_next_goal()
            return

        self.get_logger().info('Objetivo aceptado. Navegando...')
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        status = future.result().status
        nombre = self.waypoints[self.current_index][0]

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'[ALCANZADO] {nombre}')
        else:
            self.get_logger().warn(f'[FALLO] No se alcanzó {nombre} (estado: {status})')

        self.current_index += 1
        self.send_next_goal()


def main(args=None):
    rclpy.init(args=args)
    navigator = EurobotNavigator()
    navigator.send_next_goal()
    rclpy.spin(navigator)


if __name__ == '__main__':
    main()
