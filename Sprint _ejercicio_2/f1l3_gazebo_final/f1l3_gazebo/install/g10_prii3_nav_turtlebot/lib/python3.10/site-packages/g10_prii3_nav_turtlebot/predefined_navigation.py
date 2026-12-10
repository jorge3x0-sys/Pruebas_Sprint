#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose


class PredefinedNavigation(Node):

    def __init__(self):
        super().__init__('predefined_navigation')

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

        # Punto fijo dentro del laboratorio F1L3 (frame_id = 'map')
        self.target_x = -2.01
        self.target_y = 5.94
        self.target_yaw = 0.0
        self.started = False

        self.get_logger().info(
            'PredefinedNavigation listo. Marca el 2D Pose Estimate en RViz2 para iniciar...'
        )

    def amcl_callback(self, msg):
        if self.started or not self.nav_client.server_is_ready():
            return

        self.started = True
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(self.target_x)
        goal.pose.pose.position.y = float(self.target_y)
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.x = 0.0
        goal.pose.pose.orientation.y = 0.0
        goal.pose.pose.orientation.z = math.sin(self.target_yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(self.target_yaw / 2.0)

        self.get_logger().info(
            f'Robot localizado. Navegando al punto predefinido ({self.target_x}, {self.target_y})...'
        )
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warning('Objetivo rechazado por Nav2. Reintentando...')
            self.started = False
            return

        self.get_logger().info('Objetivo aceptado. Robot desplazandose al aula...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def result_callback(self, future):
        result = future.result()
        if result.status == 4:
            self.get_logger().info('Destino predefinido en el laboratorio alcanzado correctamente.')
        else:
            self.get_logger().warning(f'Navegacion finalizada con estado {result.status}')


def main(args=None):
    rclpy.init(args=args)
    node = PredefinedNavigation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
