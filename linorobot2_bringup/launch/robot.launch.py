# Copyright (c) 2021 Juan Miguel Jimeno
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http:#www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Single-terminal mapping stack (lidar + IMU SLAM, no wheel encoders).
#
# This is the launch-file version of slam_imu.sh, so the whole mapping stack
# starts (and stops, on one Ctrl-C) with a single command:
#
#     ros2 launch linorobot2_bringup robot.launch.py
#
# Keep teleop in a SECOND terminal -- teleop_keyboard.py reads raw keystrokes
# and needs its own TTY, so it cannot share this terminal:
#
#     python3 teleop_keyboard.py
#
# See the live map from your laptop's browser (no rviz, no third terminal): this
# launch also serves it on port 8000, so open  http://<robot-ip>:8000  (or tunnel
# with  ssh -L 8000:localhost:8000 <user>@<robot-ip>  and open localhost:8000).
#
# Pipeline:
#   2x RPLIDAR S2 --> /lidar_1/scan, /lidar_2/scan  (ports + mounts: lidars.yaml)
#   laser_filter x2 --remove own body--> /lidar_N/scan_filtered
#   scan_2d_merger --> /scan                        (both, from base_footprint)
#   ekf_node (robot_localization) --(odom->base_footprint)--> fuses wheel + IMU
#   rf2o_laser_odometry --> /odom_rf2o              (diagnostic only, no TF)
#   mpu6050_imu --> /imu/data                       (published, not owning TF)
#   slam_toolbox --(map->odom)--> builds the map
#   micro_ros_agent <--serial--> Teensy 4.1         (bridges /cmd_vel to motors)
#   map_viewer.py --> http://<robot-ip>:8000        (live map as a web page)
#
# The micro-ROS agent is what lets teleop actually move the robot: teleop_keyboard.py
# publishes /cmd_vel, the agent forwards it over serial to the Teensy firmware
# (controlCallback in main.cpp), which drives the AK10-9 motors. The Teensy also
# publishes real wheel odometry on odom/unfiltered as a TOPIC (not a TF).
# Set micro_ros:=false if you push the robot by hand instead.
#
# ODOMETRY OWNERSHIP (exactly ONE node may publish odom->base_footprint):
# By default (use_ekf:=true) the robot_localization EKF fuses the Teensy's
# 50 Hz wheel odometry (odom/unfiltered) with the IMU (imu/data) and owns
# odom->base_footprint, republishing the fused estimate on /odom -- the topic
# Nav2's bt_navigator and velocity_smoother expect. This replaces the old
# rf2o-owns-TF setup: rf2o's 10 Hz scan matching on the (then-cropped) FOV
# was noisy at the 0.05 m/s crawl speed and made autonomous motion jerky (the
# "no wheel encoders" rationale predates the AK10 velocity feedback decoding).
# rf2o still runs as an independent cross-check on /odom_rf2o, without TF.
#
# use_ekf:=false restores the old behavior (rf2o owns the TF). Use it if the
# Teensy still runs firmware older than the ERPM_TO_WHEEL_RADPS=0.01237 fix
# (tape test 2026-07-20): older firmware under-reports wheel speed, which
# would skew the EKF.
# After flashing, calibrate with the tape test (see firmware/include/config.h).
#
# Do NOT run this alongside the stock linorobot2 bringup -- its EKF also owns
# odom->base_footprint and the two would conflict.

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, NotSubstitution, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def load_lidars(path):
    with open(path) as f:
        lidars = yaml.safe_load(f)
    missing = [f'{name}.{key}' for name in ('lidar_1', 'lidar_2')
               for key in ('port', 'x', 'y', 'yaw') if lidars[name][key] is None]
    if missing:
        raise RuntimeError(f'{path}: not set yet: {", ".join(missing)} (see TESTING.md section 60)')
    return lidars


def lidar_nodes(name, lidar, filter_config):
    return [
        # Same settings as sllidar_ros2's sllidar_s2_launch.py; started directly
        # because that file has no way to give each unit its own namespace.
        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            namespace=name,
            output='screen',
            parameters=[{
                'channel_type': 'serial',
                'serial_port': lidar['port'],
                'serial_baudrate': 1000000,
                'frame_id': name,
                'inverted': False,
                'angle_compensate': True,
                'scan_mode': 'DenseBoost',
            }],
        ),
        Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            name=f'{name}_filter',
            output='screen',
            parameters=[filter_config],
            # Remaps, not a namespace: fleet.launch.py makes /tf relative.
            remappings=[('scan', f'{name}/scan'),
                        ('scan_filtered', f'{name}/scan_filtered')],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'base_to_{name}',
            arguments=['--x', str(lidar['x']), '--y', str(lidar['y']), '--z', '0',
                       '--yaw', str(lidar['yaw']),
                       '--frame-id', 'base_footprint', '--child-frame-id', name],
        ),
    ]


def generate_launch_description():
    bringup_config = os.path.join(get_package_share_directory('linorobot2_bringup'), 'config')
    lidars = load_lidars(os.path.join(bringup_config, 'lidars.yaml'))
    default_laser_filter_config_path = PathJoinSubstitution(
        [FindPackageShare('linorobot2_bringup'), 'config', 'footprint_laser_filter.yaml']
    )
    rviz_config_path = PathJoinSubstitution(
        [FindPackageShare('linorobot2_bringup'), 'rviz', 'slam_imu.rviz']
    )
    default_slam_params = PathJoinSubstitution(
        [FindPackageShare('linorobot2_navigation'), 'config', 'slam.yaml']
    )
    ekf_config_path = PathJoinSubstitution(
        [FindPackageShare('linorobot2_base'), 'config', 'ekf.yaml']
    )

    use_ekf = LaunchConfiguration('use_ekf')

    return LaunchDescription([
        DeclareLaunchArgument(
            name='rviz',
            default_value='false',
            description='Open rviz2 (leave false over SSH / headless)'
        ),
        DeclareLaunchArgument(
            name='laser_filter_config',
            default_value=default_laser_filter_config_path,
            description='laser_filters chain run on each lidar before merging. '
                        'Default masks only the robot body.'
        ),
        DeclareLaunchArgument(
            name='micro_ros',
            default_value='true',
            description='Start the micro-ROS agent so teleop /cmd_vel drives the motors'
        ),
        DeclareLaunchArgument(
            name='base_serial_port',
            default_value='/dev/ttyACM0',
            description='Teensy micro-ROS serial port'
        ),
        DeclareLaunchArgument(
            name='micro_ros_baudrate',
            default_value='921600',
            description='micro-ROS serial baudrate (must match the Teensy firmware)'
        ),
        DeclareLaunchArgument(
            name='map_viewer',
            default_value='true',
            description='Serve the live map as a web page on port 8000 (view from a browser)'
        ),
        DeclareLaunchArgument(
            name='map_viewer_path',
            default_value=PathJoinSubstitution(
                [FindPackageShare('linorobot2_bringup'), 'scripts', 'map_viewer.py']
            ),
            description='Path to the map_viewer.py web viewer script'
        ),
        DeclareLaunchArgument(
            name='slam',
            default_value='true',
            description='Start slam_toolbox (mapping). Set false when running '
                        'navigation, where AMCL owns map->odom localization.'
        ),
        DeclareLaunchArgument(
            name='rosbridge',
            default_value='true',
            description='Serve the ROS graph over WebSocket on port 9090 for the '
                        'AGV web app (map_viewer already owns port 8000)'
        ),
        DeclareLaunchArgument(
            name='rosbridge_port',
            default_value='9090',
            description='rosbridge WebSocket port'
        ),
        DeclareLaunchArgument(
            name='slam_params_file',
            default_value=default_slam_params,
            description="linorobot2's tuned slam_toolbox config (faster map updates "
                        'than slam_toolbox defaults). Override to use your own.'
        ),
        DeclareLaunchArgument(
            name='use_ekf',
            default_value='true',
            description='EKF fuses wheel odom + IMU and owns odom->base_footprint '
                        '(publishes /odom). Set false to let rf2o own the TF again, '
                        'e.g. with pre-ERPM-fix Teensy firmware (see header comment).'
        ),

        # micro-ROS agent: bridges the Teensy firmware to ROS 2 over serial, so
        # teleop's /cmd_vel reaches the motors (and odom/unfiltered + /imu come back).
        Node(
            condition=IfCondition(LaunchConfiguration('micro_ros')),
            package='micro_ros_agent',
            executable='micro_ros_agent',
            name='micro_ros_agent',
            output='screen',
            arguments=['serial', '--dev', LaunchConfiguration('base_serial_port'),
                       '--baudrate', LaunchConfiguration('micro_ros_baudrate')],
        ),

        *lidar_nodes('lidar_1', lidars['lidar_1'], LaunchConfiguration('laser_filter_config')),
        *lidar_nodes('lidar_2', lidars['lidar_2'], LaunchConfiguration('laser_filter_config')),
        # Only shipped as a component, hence the container.
        ComposableNodeContainer(
            package='rclcpp_components',
            executable='component_container',
            name='scan_merger_container',
            namespace='',
            output='screen',
            composable_node_descriptions=[ComposableNode(
                package='scan_2d_merger',
                plugin='util::LaserScanMerger',
                name='scan_merger',
                parameters=[os.path.join(bringup_config, 'scan_merger.yaml')],
            )],
        ),

        # IMU: publishes /imu/data only (fused by the EKF). The EKF (or rf2o
        # with use_ekf:=false) owns odom->base_footprint, so the IMU must NOT
        # publish its own odom TF (they would conflict).
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('mpu6050_imu'), 'launch', 'imu.launch.py']
            )),
            launch_arguments={'publish_odom_tf': 'false'}.items()
        ),

        # EKF: fuses the Teensy's 50 Hz wheel odometry (odom/unfiltered) with
        # the IMU and owns odom->base_footprint. Publishes the fused estimate
        # on /odom, which Nav2 (bt_navigator, velocity_smoother) subscribes to.
        Node(
            condition=IfCondition(use_ekf),
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config_path],
            remappings=[('odometry/filtered', '/odom')],
        ),

        # rf2o laser odometry: matches consecutive scans. With the
        # EKF active it is a diagnostic cross-check on /odom_rf2o only; with
        # use_ekf:=false it owns odom->base_footprint as before.
        Node(
            package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry',
            output='screen',
            parameters=[{
                'laser_scan_topic': '/scan',
                'odom_topic': '/odom_rf2o',
                'publish_tf': ParameterValue(NotSubstitution(use_ekf), value_type=bool),
                'base_frame_id': 'base_footprint',
                'odom_frame_id': 'odom',
                'init_pose_from_topic': '',
                'freq': 10.0,
            }],
        ),

        # Mounting offset (the lidars' are in lidar_nodes).
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_imu',
            arguments=['--x', '0', '--y', '0', '--z', '0',
                       '--frame-id', 'base_footprint', '--child-frame-id', 'imu_link'],
        ),

        # Give the lidar + TF a few seconds to come up before SLAM subscribes.
        # Load linorobot2's tuned slam.yaml (map_update_interval 0.5s, small travel
        # thresholds) instead of the slow slam_toolbox defaults (5s / 0.5m / 0.5rad).
        # Skipped with slam:=false (navigation mode: AMCL publishes map->odom).
        TimerAction(
            condition=IfCondition(LaunchConfiguration('slam')),
            period=3.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(PathJoinSubstitution(
                        [FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py']
                    )),
                    launch_arguments={
                        'slam_params_file': LaunchConfiguration('slam_params_file'),
                    }.items()
                ),
            ],
        ),

        # Optional visualization (headless-safe: off by default).
        Node(
            condition=IfCondition(LaunchConfiguration('rviz')),
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_path],
            output='screen',
        ),

        # Web map viewer: serves /map as an auto-refreshing page on port 8000, so
        # you can watch the map from a browser on your laptop over SSH -- no rviz,
        # no third terminal. Off with map_viewer:=false.
        #
        # The script ships with this package (scripts/map_viewer.py); still
        # degrade gracefully if the path is wrong (e.g. a stale install or a
        # map_viewer_path override): log a pointer and keep the rest of the
        # stack up instead of taking the whole launch down.
        ExecuteProcess(
            condition=IfCondition(LaunchConfiguration('map_viewer')),
            cmd=['/bin/sh', '-c',
                 'if [ -f "$0" ]; then exec python3 "$0"; else '
                 'echo "[map_viewer] $0 not found -- skipping the web map viewer. '
                 'Set map_viewer_path:=<path> or silence this with map_viewer:=false."; '
                 'fi',
                 LaunchConfiguration('map_viewer_path')],
            output='screen',
        ),

        # rosbridge: WebSocket access to the ROS graph (port 9090) for the AGV
        # fleet web app -- /amcl_pose, /map, /cmd_vel, /goal_pose and the Nav2
        # cancel service all flow through here. Off with rosbridge:=false.
        Node(
            condition=IfCondition(LaunchConfiguration('rosbridge')),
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
            condition=IfCondition(LaunchConfiguration('rosbridge')),
            package='rosapi',
            executable='rosapi_node',
            name='rosapi',
            output='screen',
        ),
    ])
