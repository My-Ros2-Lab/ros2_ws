from launch import LaunchDescription
from launch_ros.actions import Node

from launch.actions import DeclareLaunchArgument, LogInfo, TimerAction
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    # ── Step 1: Declare arguments ─────────────────────────
    max_speed_arg = DeclareLaunchArgument(
        name='max_speed',
        default_value='1.5',
        description='Max robot speed in m/s'
    )

    use_sim_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='false',
        description='Use Gazebo simulation time'
    )

    # ── Step 2: Nodes ─────────────────────────────────────

    sensor_node = Node(
        package='my_robot_pkg',
        executable='sensor_pub',
        name='my_sensor',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
        remappings=[
            ('/sensor/distance', '/robot/sensor/distance'),
        ],
        output='screen',
    )

    subscriber_node = Node(
        package='my_robot_pkg',
        executable='sensor_sub',
        name='my_subscriber',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
        remappings=[
            ('/sensor/distance', '/robot/sensor/distance'),
        ],
        output='screen',
    )

    # Delayed node
    battery_delayed = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='my_robot_pkg',
                executable='battery_server',
                name='battery',
                output='screen',
            )
        ]
    )

    # Log message
    log = LogInfo(msg='Robot system is launching...')

    # ── Step 3: Return ────────────────────────────────────
    return LaunchDescription([
        max_speed_arg,
        use_sim_arg,
        log,
        sensor_node,
        subscriber_node,
        battery_delayed,
    ])