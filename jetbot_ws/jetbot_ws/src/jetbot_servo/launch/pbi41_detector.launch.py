"""PBI 4.1 (en el PC con la camara USB): publica /overhead_camera/aruco_<id>.

    export ROS_DOMAIN_ID=28
    ros2 launch jetbot_servo pbi41_detector.launch.py camera_index:=0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('camera_index', default_value='0'),
        DeclareLaunchArgument('show', default_value='true'),
        Node(package='jetbot_servo', executable='aruco_detector', name='aruco_detector', output='screen',
             parameters=[{'camera_index': LaunchConfiguration('camera_index'),
                          'show': LaunchConfiguration('show')}]),
    ])
