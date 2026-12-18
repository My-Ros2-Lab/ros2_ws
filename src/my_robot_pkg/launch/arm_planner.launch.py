from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "panda", package_name="moveit_resources_panda_moveit_config"
    ).planning_pipelines(pipelines=["ompl"]).to_moveit_configs()

    return LaunchDescription([
        Node(
            package="my_robot_pkg",
            executable="arm_planner",
            output="screen",
            parameters=[moveit_config.to_dict()],
        )
    ])
