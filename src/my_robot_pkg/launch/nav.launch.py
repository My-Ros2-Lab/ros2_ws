import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    pkg = get_package_share_directory('my_robot_pkg')
    nav2_pkg = get_package_share_directory('nav2_bringup')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')
    tb3_gazebo_pkg = get_package_share_directory('turtlebot3_gazebo')

    # Paths
    map_file = os.path.join(pkg, 'maps', 'my_custom_robot_map.yaml')
    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    urdf_file = os.path.join(pkg, 'urdf', 'diff_bot.urdf')
    rviz_config = os.path.join(pkg, 'config', 'robot.rviz')
    world_file = os.path.join(tb3_gazebo_pkg, 'worlds', 'turtlebot3_world.world')

    # Environment fix for Gazebo meshes
    models_path = os.path.join(tb3_gazebo_pkg, 'models')
    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    new_model_path = f"{existing_model_path}:{models_path}" if existing_model_path else models_path

    set_gazebo_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=new_model_path
    )

    # Load URDF
    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    # Gazebo Instance
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')
        ]),
        launch_arguments={'world': world_file}.items()
    )

    # Robot State Publisher
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output='screen'
    )

    # Spawn Entity
    spawn = TimerAction(
        period=3.0,
        actions=[Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-topic', 'robot_description',
                '-entity', 'diff_bot',
                '-x', '-2.0',
                '-y', '-0.5',
                '-z', '0.1'
            ],
            output='screen'
        )]
    )

    # Nav2 Stack Bringup
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(nav2_pkg, 'launch', 'bringup_launch.py')
        ]),
        launch_arguments={
            'map': map_file,
            'use_sim_time': use_sim_time,
            'params_file': nav2_params,
            'autostart': 'true',
            'use_velocity_smoother': 'false'
        }.items()
    )

    # RViz2
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # Optional scan republisher node
    scan_repub = Node(
        package='my_robot_pkg',
        executable='scan_republisher',
        name='scan_republisher',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    return LaunchDescription([
        set_gazebo_model_path,
        gazebo,
        rsp,
        spawn,
        nav2,
        rviz,
        scan_repub
    ])