"""Fase 2: prueba de sentido de giro + calibracion del frente del robot.

    ros2 launch jetbot_servo calibrate.launch.py group:=6 robot_aruco:=51
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('group'),
        DeclareLaunchArgument('robot_aruco', default_value='51'),
        DeclareLaunchArgument('forward_speed', default_value='0.10'),
        GroupAction([
            PushRosNamespace(PythonExpression(["'robot' + '", LaunchConfiguration('group'), "'"])),
            Node(package='jetbot_servo', executable='calibrate', name='calibrate', output='screen',
                 parameters=[{'robot_aruco': LaunchConfiguration('robot_aruco'),
                              'forward_speed': LaunchConfiguration('forward_speed')}]),
        ]),
    ])
