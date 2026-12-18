# phase2_mission.launch.py  (Phase 2, Section 10)
#
# One command starts the whole autonomous mission:
#   Gazebo (mission.world) -> robot_state_publisher -> spawn diff_bot
#   then, once the robot is spawned:
#   SLAM (slam_toolbox)  OR  map_server + AMCL     <- 'slam' argument
#   Nav2 navigation servers (planner, controller, behaviours, bt_navigator...)
#   colour_detector + mission_controller (Python or C++)  <- 'impl' argument
#   RViz2 with the Nav2 view
#
# Usage:
#   ros2 launch phase2_project phase2_mission.launch.py                    # SLAM + Python
#   ros2 launch phase2_project phase2_mission.launch.py impl:=cpp          # SLAM + C++
#   ros2 launch phase2_project phase2_mission.launch.py slam:=false \
#        map:=$HOME/ros2_ws/src/phase2_project/maps/mission_map.yaml      # saved map + AMCL
#   gui:=false  runs Gazebo without its window (saves CPU)
#   target_colour:=green|blue|yellow

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, RegisterEventHandler)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('phase2_project')
    gazebo_ros_dir = get_package_share_directory('gazebo_ros')
    nav2_dir = get_package_share_directory('nav2_bringup')

    urdf_path = os.path.join(pkg, 'urdf', 'diff_bot_mission.urdf')
    with open(urdf_path, 'r') as f:
        robot_desc = f.read()

    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    slam_params = os.path.join(pkg, 'config', 'slam_params.yaml')
    rviz_config = os.path.join(nav2_dir, 'rviz', 'nav2_default_view.rviz')

    # ---------------- Launch arguments ----------------
    slam = LaunchConfiguration('slam')
    map_yaml = LaunchConfiguration('map')
    world = LaunchConfiguration('world')
    impl = LaunchConfiguration('impl')
    target_colour = LaunchConfiguration('target_colour')
    gui = LaunchConfiguration('gui')
    use_rviz = LaunchConfiguration('rviz')

    args = [
        DeclareLaunchArgument('slam', default_value='true',
                              description='true: build the map live with slam_toolbox. '
                                          'false: use a saved map with AMCL.'),
        DeclareLaunchArgument('map',
                              default_value=os.path.join(pkg, 'maps', 'mission_map.yaml'),
                              description='Saved map yaml (only used when slam:=false)'),
        DeclareLaunchArgument('world',
                              default_value=os.path.join(pkg, 'worlds', 'mission.world'),
                              description='Gazebo world file'),
        DeclareLaunchArgument('impl', default_value='python',
                              description='python or cpp version of the mission nodes'),
        DeclareLaunchArgument('target_colour', default_value='red',
                              description='red | green | blue | yellow'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Show the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Start RViz2'),
    ]

    # Python nodes live in phase2_project, C++ nodes in my_robot_cpp (same executable names)
    node_pkg = PythonExpression(
        ["'my_robot_cpp' if '", impl, "' == 'cpp' else 'phase2_project'"])

    # ---------------- 1. Gazebo ----------------
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_dir, 'launch', 'gazebo.launch.py')),
        launch_arguments={'world': world, 'gui': gui, 'verbose': 'false'}.items())

    # ---------------- 2. robot_state_publisher ----------------
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output='screen')

    # ---------------- 3. Spawn the robot ----------------
    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'diff_bot',
                   '-x', '0.0', '-y', '0.0', '-z', '0.12', '-timeout', '120'],
        output='screen')

    # ---------------- 4a. SLAM (slam:=true) ----------------
    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[slam_params, {'use_sim_time': True}],
        output='screen',
        condition=IfCondition(slam))

    # ---------------- 4b. map_server + AMCL (slam:=false) ----------------
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, 'launch', 'localization_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'use_sim_time': 'true',
            'params_file': nav2_params,
            'autostart': 'true',
        }.items(),
        condition=UnlessCondition(slam))

    # ---------------- 5. Nav2 navigation servers ----------------
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'params_file': nav2_params,
            'autostart': 'true',
        }.items())

    # ---------------- 6. Mission nodes ----------------
    detector = Node(
        package=node_pkg,
        executable='colour_detector',
        name='colour_detector',
        parameters=[{'use_sim_time': True, 'target_colour': target_colour}],
        output='screen')

    mission = Node(
        package=node_pkg,
        executable='mission_controller',
        name='mission_controller',
        parameters=[{'use_sim_time': True}],
        output='screen')

    # ---------------- 7. RViz2 ----------------
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='log',
        condition=IfCondition(use_rviz))

    # Everything that needs the robot's TF/sensors starts only after the spawn
    # succeeded - no fragile fixed delays. The mission controller additionally
    # waits until Nav2 is active and localised before sending any goal.
    def on_spawn_exit(event, context):
        if event.returncode != 0:
            return [LogInfo(msg='ERROR: robot spawn failed. Press Ctrl+C, run '
                                '"killall -9 gzserver gzclient", then launch again.')]
        return [
            LogInfo(msg='Robot spawned - starting localisation, Nav2 and mission nodes'),
            slam_node,
            localization,
            navigation,
            detector,
            mission,
        ]

    after_spawn = RegisterEventHandler(
        OnProcessExit(target_action=spawn, on_exit=on_spawn_exit))

    return LaunchDescription(args + [
        LogInfo(msg='=== Phase 2 Mission Starting ==='),
        gazebo,
        rsp,
        spawn,
        after_spawn,
        rviz,
    ])
