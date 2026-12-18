import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node as RosNode

def generate_launch_description():
    pkg = get_package_share_directory('my_robot_pkg')
    nav2_pkg = get_package_share_directory('nav2_bringup')
    
    map_file = os.path.join(pkg, 'maps', 'my_custom_robot_map.yaml')
    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    
    # Load robot URDF
    with open(os.path.join(pkg, 'urdf', 'diff_bot.urdf')) as f:
        robot_desc = f.read()
        
    # 1. Launch a clean Gazebo instance pointing only to the world file
    world_file = os.path.join(
        get_package_share_directory('turtlebot3_gazebo'),
        'worlds', 'turtlebot3_world.world'
    )
    
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
        ]),
        launch_arguments={'world': world_file}.items()
    )
    
    # 2. Robot State Publisher
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output = 'screen'
    )
    
    # 3. Spawn ONLY your custom diff_bot (delayed by 5 seconds to let Gazebo start)
    spawn = TimerAction(
        period=5.0,
        actions=[Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-topic', 'robot_description',
                '-entity', 'diff_bot',
                '-x', '-2.0', '-y', '-0.5', '-z', '0.1'
            ],
            output='screen'
        )]
    )
    
    # 4. Nav2 Bringup Stack
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(nav2_pkg, 'launch', 'bringup_launch.py')
        ]),
        launch_arguments={
            'map': map_file,
            'use_sim_time': use_sim_time,
            'params_file': nav2_params,
            'use_velocity_smoother': 'false'
        }.items()
    )
    
    # 5. RViz2
    rviz_config = os.path.join(pkg, 'config', 'nav2.rviz')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )
    
    scan_repub = RosNode(
    package='my_robot_pkg',
    executable='scan_republisher',
    name='scan_republisher',
    parameters=[{'use_sim_time': True}],
    output='screen'
    )
    return LaunchDescription([gazebo, rsp, spawn, nav2, rviz, scan_repub])