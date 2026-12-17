"""Fase 1: imagen de depuracion (centros + flecha del frente del robot) en /robot<group>/debug_image.

    ros2 launch jetbot_servo perception.launch.py group:=6 robot_aruco:=51
    ros2 run rqt_image_view rqt_image_view     # en el PC, con ROS_DOMAIN_ID=28
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('group'),
        DeclareLaunchArgument('robot_aruco', default_value='51'),
        DeclareLaunchArgument('image_topic', default_value=''),
        GroupAction([
            PushRosNamespace(PythonExpression(["'robot' + '", LaunchConfiguration('group'), "'"])),
            Node(package='jetbot_servo', executable='aruco_overlay', name='aruco_overlay', output='screen',
                 parameters=[{'robot_aruco': LaunchConfiguration('robot_aruco'),
                              'image_topic': LaunchConfiguration('image_topic')}]),
        ]),
    ])
