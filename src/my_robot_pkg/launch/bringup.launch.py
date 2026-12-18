import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg = get_package_share_directory("my_robot_pkg")
    nav2_pkg = get_package_share_directory("nav2_bringup")
    gazebo_pkg = get_package_share_directory("gazebo_ros")
    tb3_pkg = get_package_share_directory("turtlebot3_gazebo")

    urdf = os.path.join(pkg, "urdf", "diff_bot.urdf")
    map_file = os.path.join(pkg, "maps", "my_map.yaml")
    params_file = os.path.join(pkg, "config", "nav2_params.yaml")
    rviz_config = os.path.join(pkg, "config", "robot.rviz")

    with open(urdf, "r") as f:
        robot_description = f.read()

    world = os.path.join(
        tb3_pkg,
        "worlds",
        "turtlebot3_house.world"
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_pkg,
                "launch",
                "gazebo.launch.py"
            )
        ),
        launch_arguments={
            "world": world
        }.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": True,
            }
        ],
    )

    spawn_robot = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="gazebo_ros",
                executable="spawn_entity.py",
                output="screen",
                arguments=[
                    "-topic",
                    "robot_description",
                    "-entity",
                    "diff_bot",

                    "-x",
                    "-2.0",

                    "-y",
                    "0.0",

                    "-z",
                    "0.20",
                ],
            )
        ],
    )

    nav2 = TimerAction(
        period=10.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        nav2_pkg,
                        "launch",
                        "bringup_launch.py",
                    )
                ),
                launch_arguments={
                    "map": map_file,
                    "params_file": params_file,
                    "use_sim_time": "true",
                }.items(),
            )
        ],
    )

    rviz = TimerAction(
        period=12.0,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                output="screen",
                arguments=[
                    "-d",
                    rviz_config,
                ],
                parameters=[
                    {
                        "use_sim_time": True
                    }
                ],
            )
        ],
    )

    return LaunchDescription([
        gazebo,
        robot_state_publisher,
        spawn_robot,
        nav2,
        rviz,
    ])