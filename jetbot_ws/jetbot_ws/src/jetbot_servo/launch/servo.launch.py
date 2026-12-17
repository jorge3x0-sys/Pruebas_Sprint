"""Visual servoing (Fases 3 y 4) en el namespace robot<group>.  Requiere jetbot_bringup ya lanzado.

    ros2 launch jetbot_servo servo.launch.py group:=6 robot_aruco:=51 targets:=20          # Fase 3
    ros2 launch jetbot_servo servo.launch.py group:=6 robot_aruco:=51 targets:=20,21,23,22  # Fase 4
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('group', description='Numero de grupo = robotID'),
        DeclareLaunchArgument('robot_aruco', default_value='51', description='ID del ArUco (51-59) del robot'),
        DeclareLaunchArgument('targets', default_value='20,21,23,22', description='ArUco destino, en orden'),
        GroupAction([
            PushRosNamespace(PythonExpression(["'robot' + '", LaunchConfiguration('group'), "'"])),
            Node(package='jetbot_servo', executable='visual_servo', name='visual_servo', output='screen',
                 parameters=[{'robot_aruco': LaunchConfiguration('robot_aruco'),
                              'targets': LaunchConfiguration('targets')}]),
        ]),
    ])
