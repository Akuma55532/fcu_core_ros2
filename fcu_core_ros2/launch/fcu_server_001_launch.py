"""Run the 001 remote server alongside an existing FCU bridge."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('server_port', default_value='10001'),
        DeclareLaunchArgument('server_heartbeat_timeout', default_value='5.0'),
        Node(
            package='fcu_core',
            executable='fcu_server_001',
            name='fcu_server_001',
            output='screen',
            remappings=[
                ('~/command', '/fcu_command/command'),
                ('~/odom_global_001', '/odom_global_001'),
                ('~/mission_001', '/fcu_mission/mission_001'),
                ('~/goal_001', '/move_base_simple/goal'),
            ],
            parameters=[{
                'DRONE_PORT': ParameterValue(
                    LaunchConfiguration('server_port'), value_type=int),
                'HEARTBEAT_TIMEOUT': ParameterValue(
                    LaunchConfiguration('server_heartbeat_timeout'), value_type=float),
            }],
        ),
    ])
