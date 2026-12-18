# File: launch/display_robot.launch.py

from launch import LaunchDescription
from launch_ros.actions import Node
import os

def generate_launch_description():
    # ─── THE DIRECT BYPASS FIX ───
    # This finds the absolute folder path dynamically without asking ROS 2's broken package manager
    pkg = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    
    urdf_path = os.path.join(pkg, 'urdf', 'diff_bot.urdf')
    
    with open(urdf_path, 'r') as f:
        robot_description_content = f.read()
        
    rsp = Node(
        package = 'robot_state_publisher',
        executable ='robot_state_publisher',
        parameters = [{
            'robot_description': robot_description_content,
            'use_sim_time': False
        }],
        output = 'screen'
    )
    
    jsp = Node(
        package = 'joint_state_publisher_gui',
        executable = 'joint_state_publisher_gui',
        output = 'screen'
    )
    
    # rviz2: visualize everything
    rviz2 = Node(
        package = 'rviz2',
        executable = 'rviz2',
        output = 'screen'
    )
    
    return LaunchDescription([rsp, jsp, rviz2])