import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    f1l3_pkg = get_package_share_directory('f1l3_gazebo')
    nav2_pkg = get_package_share_directory('turtlebot3_navigation2')
    my_pkg = get_package_share_directory('g10_prii3_nav_turtlebot')
    map_file = os.path.expanduser('~/Descargas/f1l3_gazebo/Mapa_F1L3_g10_prii3.yaml')
    params_file = os.path.join(my_pkg, 'config', 'nav2_params.yaml')

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(f1l3_pkg, 'launch', 'f1l3_world.launch.py')
        )
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_pkg, 'launch', 'navigation2.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'True',
            'map': map_file,
            'params_file': params_file
        }.items()
    )

    aruco_node = Node(
        package='g10_prii3_nav_turtlebot',
        executable='aruco_detector',
        name='aruco_detector',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    nav_node = Node(
        package='g10_prii3_nav_turtlebot',
        executable='autonomous_navigation',
        name='autonomous_navigation',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        gazebo_launch,
        TimerAction(
            period=5.0,
            actions=[nav2_launch, aruco_node, nav_node]
        )
    ])
