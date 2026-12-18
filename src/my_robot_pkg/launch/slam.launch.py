# Starts Gazebo + robot_state_publisher + SLAM + RViz2
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = get_package_share_directory('my_robot_pkg')
    
    # Load URDF
    urdf_path = os.path.join(pkg, 'urdf', 'diff_bot.urdf')
    with open(urdf_path, 'r') as f:
        robot_desc = f.read()
        
    # 1. Gazebo simulation
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
        ]),
        launch_arguments={
            'use_sim_time': 'true',
            # THIS LINE LOADS THE OBSTACLE WORLD INSTEAD OF AN EMPTY VOID:
            'world': os.path.join(get_package_share_directory('turtlebot3_gazebo'),
                                  'worlds', 'turtlebot3_world.world'),
            }.items()
    )
    
    # 2. robot_state_publisher publish TF for all URDF links
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output='screen'
    )
    
    # 3. Spawn the robot
    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'diff_bot',
                   '-x', '-2.0', '-y', '0.5', '-z', '0.1'],
        output='screen'
    )
    
    # 4. SLAM toolbox builds the map from /scan and /odom
    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[{
            'use_sim_time': True,
            'odom_frame': 'odom',
            'map_frame': 'map',
            'base_frame': 'base_link',
            'scan_topic': '/scan',
            'mode': 'mapping'
        }],
        output='screen'
    )
    
    # 5. RViz2
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen'
    )   
    
    return LaunchDescription([gazebo, rsp, spawn, slam, rviz])