"""Arranca el driver de motores del JetBot dentro del namespace robot<group> (cmd_vel -> /robot<group>/cmd_vel).

    ros2 launch jetbot_servo jetbot_bringup.launch.py group:=6
    ros2 launch jetbot_servo jetbot_bringup.launch.py group:=6 backend:=dummy   # sin motores
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('group', description='Numero de grupo = robotID (namespace robot<group>)'),
        DeclareLaunchArgument('backend', default_value='jetbot', description='jetbot | adafruit | dummy'),
        DeclareLaunchArgument('min_power', default_value='0.30'),
        DeclareLaunchArgument('max_wheel_speed', default_value='0.30'),
        DeclareLaunchArgument('left_gain', default_value='1.0'),
        DeclareLaunchArgument('right_gain', default_value='1.0'),
        GroupAction([
            PushRosNamespace(PythonExpression(["'robot' + '", LaunchConfiguration('group'), "'"])),
            Node(package='jetbot_servo', executable='jetbot_driver', name='jetbot_driver',
                 output='screen',
                 parameters=[{'backend': LaunchConfiguration('backend'),
                              'min_power': LaunchConfiguration('min_power'),
                              'max_wheel_speed': LaunchConfiguration('max_wheel_speed'),
                              'left_gain': LaunchConfiguration('left_gain'),
                              'right_gain': LaunchConfiguration('right_gain')}]),
        ]),
    ])
