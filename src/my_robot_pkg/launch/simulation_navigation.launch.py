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
    
    # --------------------------------------------------------------------------
    # 1. FILE PATHS & MODEL PATH FIX
    # --------------------------------------------------------------------------
    map_file = os.path.join(pkg, 'maps', 'my_custom_robot_map.yaml')
    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    urdf_file = os.path.join(pkg, 'urdf', 'diff_bot.urdf')
    rviz_config = os.path.join(pkg, 'config', 'robot.rviz')  # Updated to match your config file

    tb3_gazebo_pkg = get_package_share_directory('turtlebot3_gazebo')
    world_file = os.path.join(tb3_gazebo_pkg, 'worlds', 'turtlebot3_world.world')

    # FIX: Export TurtleBot3 models path so Gazebo can render the world elements
    models_path = os.path.join(tb3_gazebo_pkg, 'models')
    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    if existing_model_path:
        new_model_path = f"{existing_model_path}:{models_path}"
    else:
        new_model_path = models_path

    set_gazebo_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=new_model_path
    )

    # --------------------------------------------------------------------------
    # 2. LOAD URDF
    # --------------------------------------------------------------------------
    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    # --------------------------------------------------------------------------
    # 3. GAZEBO SERVER & CLIENT
    # --------------------------------------------------------------------------
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    # Launch Server with World file explicitly passed
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world_file}.items()
    )

    # Launch GUI Client
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gzclient.launch.py')
        )
    )

    # --------------------------------------------------------------------------
    # 4. NODES & STACK
    # --------------------------------------------------------------------------
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # Robot State Publisher
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output='screen'
    )

    # Spawn diff_bot in Gazebo (Delayed 5s for Gazebo initialization)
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

    # Nav2 Bringup
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_pkg, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': map_file,
            'use_sim_time': use_sim_time,
            'params_file': nav2_params,
            'use_velocity_smoother': 'false',
            'autostart': 'true'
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

    # Scan Republisher
    scan_repub = Node(
        package='my_robot_pkg',
        executable='scan_republisher',
        name='scan_republisher',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # --------------------------------------------------------------------------
    # 5. RETURN LAUNCH DESCRIPTION
    # --------------------------------------------------------------------------
    return LaunchDescription([
        set_gazebo_model_path,
        gzserver,
        gzclient,
        rsp,
        spawn,
        nav2,
        rviz,
        scan_repub
    ])