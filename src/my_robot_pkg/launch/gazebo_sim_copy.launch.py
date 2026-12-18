import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = get_package_share_directory('my_robot_pkg')
    urdf_path = os.path.join(pkg, 'urdf', 'diff_bot.urdf')
    tb3_gazebo_pkg = get_package_share_directory('turtlebot3_gazebo')



    world_file = os.path.join(tb3_gazebo_pkg, 'worlds', 'turtlebot3_world.world')

    with open(urdf_path, 'r') as f:
        robot_desc = f.read()

    rviz_config_path = os.path.join(pkg, 'config', 'robot.rviz')
    
    # === FIX: Point to your actual world file ===
    # world_path = os.path.join(pkg, 'worlds', 'my_custom_robot_map.world')
    # If your world is in a different package, adjust the path above

    # 1. Launch Gazebo with YOUR WORLD
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gazebo_ros'),
                'launch',
                'gazebo.launch.py'
            )
        ),
        launch_arguments={'world': world_file}.items()   # ← WAS: ''
    )

    # 2. robot_state_publisher
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True
        }],
        output='screen'
    )

    # 3. Spawn robot
    spawn = TimerAction(
        period=3.0,   # 10s was too long, 3s is enough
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

    # 4. RViz2
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
        ros_arguments=['--log-level', 'WARN'],
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([gazebo, rsp, spawn, rviz])