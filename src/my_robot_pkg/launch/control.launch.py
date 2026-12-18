# File: launch/control.launch.py 
import os 
from launch import LaunchDescription 
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource 
from launch_ros.actions import Node 
from ament_index_python.packages import get_package_share_directory 
import xacro

def generate_launch_description(): 
    pkg = get_package_share_directory('my_robot_pkg') 
    
    urdf_path = os.path.join(pkg, 'urdf', 'diff_bot.urdf')
    doc = xacro.parse(open(urdf_path))
    xacro.process_doc(doc)
    robot_desc = doc.toxml()

    # 1. Gazebo 
    gazebo = IncludeLaunchDescription( 
        PythonLaunchDescriptionSource([ 
            os.path.join(get_package_share_directory('gazebo_ros'), 
                         'launch', 'gazebo.launch.py')])) 

    # 2. Robot State Publisher 
    rsp = Node( 
        package='robot_state_publisher', 
        executable='robot_state_publisher', 
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True
        }]) 

    # 3. Spawn Robot in Gazebo 
    spawn = Node( 
        package='gazebo_ros', executable='spawn_entity.py', 
        arguments=['-topic', 'robot_description', '-entity', 'diff_bot', 
                   '-x', '0', '-y', '0', '-z', '0.1'],
        output='screen') 

    # 4. Spawners
    load_jsb = Node( 
        package='controller_manager', 
        executable='spawner', 
        arguments=['joint_state_broadcaster'], 
        output='screen') 

    load_ddc = Node( 
        package='controller_manager', 
        executable='spawner', 
        arguments=['diff_drive_controller'], 
        output='screen') 

    # Delay spawners until spawn_entity finishes execution
    delay_spawners_after_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn,
            on_exit=[load_jsb, load_ddc],
        )
    )

    return LaunchDescription([gazebo, rsp, spawn, delay_spawners_after_spawn])