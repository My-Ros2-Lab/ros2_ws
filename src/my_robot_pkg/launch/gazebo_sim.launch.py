import os
from launch import LaunchDescription
from launch.actions import (IncludeLaunchDescription, TimerAction )
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory



def generate_launch_description():
    # # CRITICAL FIX: Forces Gazebo to bypass audio card checks directly via code
    # os.environ["GAZEBO_AUDIO_DEVICE"] = "none"
    
    pkg = get_package_share_directory('my_robot_pkg')
    urdf_path = os.path.join(pkg, 'urdf', 'diff_bot.urdf')

    with open(urdf_path, 'r') as f:
        robot_desc = f.read()

    # Path to your saved RViz configuration file
    rviz_config_path = os.path.join(pkg, 'config', 'robot.rviz')

    # 1 Launch Gazebo (Empty world)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gazebo_ros'),
                'launch',
                'gazebo.launch.py'
            )
        ),
        launch_arguments={'world': ''}.items()
    )

    # 2. robot_state_publisher: reads URDF, publishes TF for all links 
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True
        }],
        output='screen'
    )

   

    spawn = TimerAction(
    period=10.0,
    actions=[Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'diff_bot',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.1',
        ],
        output='screen'
        )]
    )


    # 4. Launch RViz2 automatically with your saved layout config
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
        # CORRECT ROS 2 LOG LOGIC SYNTAX:
        ros_arguments=['--log-level', 'WARN'], 
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([gazebo, rsp, spawn, rviz])