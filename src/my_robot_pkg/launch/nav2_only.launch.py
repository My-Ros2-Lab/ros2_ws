import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = get_package_share_directory('my_robot_pkg')
    nav2_pkg = get_package_share_directory('nav2_bringup')

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_pkg, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': os.path.join(pkg, 'maps', 'my_custom_robot_map.yaml'),
            'use_sim_time': 'true',
            'params_file': os.path.join(pkg, 'config', 'nav2_params.yaml'),
            'use_velocity_smoother': 'false',
        }.items())

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(pkg, 'config', 'nav2.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen')

    scan_repub = Node(
        package='my_robot_pkg', executable='scan_republisher',
        name='scan_republisher',
        parameters=[{'use_sim_time': True}],
        output='screen')

    return LaunchDescription([nav2, rviz, scan_repub])