from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg = get_package_share_directory('my_robot_pkg')
    
    # 1. Start Gazebo with your robot 
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'gazebo_sim.launch.py')
        )
    )
    
    
    # 2. Start RViz2 with saved config 
    rviz_config = os.path.join(pkg, 'config', 'robot_rviz.rviz')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
        output='screen'
    )
    
    # 3. Start obstacle avoider — DELAYED 5s to let Gazebo finish loading 
    avoider = TimerAction(
        period=5.0,
        actions=[Node(
            package='my_robot_pkg',
            executable='obstacle_avoider',
            parameters=[{
                'front_threshold': 0.6,
                'forward_speed': 0.3,
                'turn_speed': 0.8,
                'use_sim_time': True,
            }],
            output='screen'
        )]
    )
    
    # 4. Status publisher — also delayed 
    status = TimerAction(
        period=5.0,
        actions=[Node(
            package='my_robot_pkg',
            executable='status_pub',
            output='screen'
        )]
    )
    
    return LaunchDescription([gazebo, rviz, avoider, status])