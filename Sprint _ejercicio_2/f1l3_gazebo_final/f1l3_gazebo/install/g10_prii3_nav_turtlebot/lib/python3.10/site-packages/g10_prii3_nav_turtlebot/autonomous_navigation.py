#!/usr/bin/env python3

import json
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose


class AutonomousNavigation(Node):

    def __init__(self):
        super().__init__('autonomous_navigation')

        self.aruco_sub = self.create_subscription(
            String,
            '/aruco_detections',
            self.aruco_callback,
            10
        )

        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.amcl_callback,
            10
        )

        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose'
        )

        # Coordenada fija de la puerta (no se cambia)
        self.door_pose = (3.31, 1.66, 1.57)

        # Destinos finales (yaw = 1.57 apunta al frente hacia dentro del aula)
        self.destinations = {
            5: (3.62, 5.7, 1.57),    # ArUco 5 (entrada) -> Interior puerta mirando al frente
            6: (-2.01, 5.94, 0.0),   # ArUco 6 -> Esquina superior derecha
            17: (3.18, 12.1, 0.0)    # ArUco 17 -> Esquina inferior izquierda
        }

        self.state = 'WAIT_LOCALIZATION'
        self.goal_active = False
        self.selected_id = None

        self.get_logger().info(
            'AutonomousNavigation listo. Marca el 2D Pose Estimate en RViz2 para iniciar...'
        )

    def amcl_callback(self, msg):
        if self.state != 'WAIT_LOCALIZATION':
            return

        if not self.nav_client.server_is_ready():
            self.get_logger().info('Pose recibida, esperando a que Nav2 este activo...')
            return

        self.state = 'TO_DOOR'
        x, y, yaw = self.door_pose
        self.get_logger().info(
            f'Robot localizado. Navegando desde pasillo hasta la puerta ({x}, {y})...'
        )
        self.send_goal(x, y, yaw)

    def aruco_callback(self, msg):
        if self.state != 'WAITING_ARUCO':
            return

        try:
            data = json.loads(msg.data)
            markers = data.get('markers', [])

            for marker in markers:
                marker_id = int(marker['id'])
                if marker_id in self.destinations:
                    self.selected_id = marker_id
                    self.state = 'TO_FINAL'
                    x, y, yaw = self.destinations[marker_id]
                    self.get_logger().info(
                        f'ArUco {marker_id} leido -> Navegando a destino ({x}, {y})'
                    )
                    self.send_goal(x, y, yaw)
                    break

        except (ValueError, KeyError, TypeError, json.JSONDecodeError) as error:
            self.get_logger().error(f'Error leyendo ArUco: {error}')

    def send_goal(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.x = 0.0
        goal.pose.pose.orientation.y = 0.0
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.goal_active = True
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warning('Objetivo rechazado por Nav2. Reintentando...')
            self.goal_active = False
            if self.state == 'TO_DOOR':
                self.state = 'WAIT_LOCALIZATION'
            return

        self.get_logger().info('Objetivo aceptado. Robot en movimiento...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def result_callback(self, future):
        result = future.result()
        self.goal_active = False

        if result.status != 4:
            self.get_logger().warning(f'Navegacion finalizada con estado {result.status}')
            return

        if self.state == 'TO_DOOR':
            self.state = 'WAITING_ARUCO'
            self.get_logger().info(
                'Puerta alcanzada. Esperando lectura de ArUco (5, 6 o 17)...'
            )
        elif self.state == 'TO_FINAL':
            if self.selected_id == 5:
                # Si entro con el ArUco 5, queda listo mirando al frente para leer 6 o 17
                self.state = 'WAITING_ARUCO'
                self.get_logger().info(
                    'Entrada interior (3.62, 5.7) alcanzada. Esperando ArUco 6 o 17...'
                )
            else:
                self.state = 'DONE'
                self.get_logger().info(
                    f'Destino final del ArUco {self.selected_id} alcanzado correctamente.'
                )


def main(args=None):
    rclpy.init(args=args)
    node = AutonomousNavigation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
