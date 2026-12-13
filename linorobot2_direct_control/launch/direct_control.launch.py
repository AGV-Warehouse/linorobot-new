"""Standalone UNSAFE_DIRECT control launch (rosbridge :9090 + mode guard).

Mutually exclusive with `linorobot2_fleet_bridge` (`fleet.launch.py`). Stop any
fleet bridge and fleet Nav2 stack before launching direct browser teleop.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_viewer = PathJoinSubstitution(
        [FindPackageShare('linorobot2_bringup'), 'scripts', 'map_viewer.py']
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'rosbridge_port',
            default_value='9090',
            description='WebSocket port for agvapp direct.html (?ros=ws://<robot-ip>:9090)',
        ),
        DeclareLaunchArgument(
            'start_rosbridge',
            default_value='false',
            description='Set true only if agv-bringup/robot.launch.py is not already serving rosbridge :9090',
        ),
        DeclareLaunchArgument(
            'map_viewer',
            default_value='false',
            description='Optionally start legacy port-8000 HTTP map viewer',
        ),
        DeclareLaunchArgument(
            'map_viewer_path',
            default_value=default_viewer,
            description='Path to map_viewer.py when map_viewer:=true',
        ),
        Node(
            package='linorobot2_direct_control',
            executable='mode_guard',
            name='direct_control_mode_guard',
            output='screen',
        ),
        Node(
            condition=IfCondition(LaunchConfiguration('start_rosbridge')),
            package='rosbridge_server',
            executable='rosbridge_websocket',
            name='rosbridge_websocket',
            output='screen',
            parameters=[{
                'port': ParameterValue(LaunchConfiguration('rosbridge_port'), value_type=int),
                'address': '',
                'call_services_in_new_thread': True,
            }],
        ),
        Node(
            condition=IfCondition(LaunchConfiguration('start_rosbridge')),
            package='rosapi',
            executable='rosapi_node',
            name='rosapi',
            output='screen',
        ),
        ExecuteProcess(
            condition=IfCondition(LaunchConfiguration('map_viewer')),
            cmd=[
                '/bin/sh',
                '-c',
                'if [ -f "$0" ]; then exec python3 "$0"; else '
                'echo "[map_viewer] $0 not found -- skipping"; fi',
                LaunchConfiguration('map_viewer_path'),
            ],
            output='screen',
        ),
    ])
