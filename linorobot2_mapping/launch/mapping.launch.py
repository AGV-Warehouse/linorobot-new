"""Modular UNSAFE_DIRECT mapping launch (SLAM + optional Nav2/Frontier + map_saver + rosbridge).

Mutually exclusive with `linorobot2_fleet_bridge` and `agv-navigation` (AMCL / map_server).
"""

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    slam_launch_path = PathJoinSubstitution(
        [FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py']
    )
    slam_config_path = PathJoinSubstitution(
        [FindPackageShare('linorobot2_navigation'), 'config', 'slam.yaml']
    )
    navigation_launch_path = PathJoinSubstitution(
        [FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py']
    )
    nav2_config_path = PathJoinSubstitution(
        [FindPackageShare('linorobot2_navigation'), 'config', 'navigation.yaml']
    )

    configured_slam_params = RewrittenYaml(
        source_file=slam_config_path,
        param_rewrites={
            'slam_toolbox.ros__parameters.resolution': LaunchConfiguration('resolution'),
        },
        convert_types=True,
    )
    configured_nav2_params = RewrittenYaml(
        source_file=nav2_config_path,
        param_rewrites={
            'global_costmap.global_costmap.ros__parameters.static_layer.map_topic': '/map',
            'controller_server.ros__parameters.FollowPath.max_vel_x': '0.15',
            # bt_navigator needs an ABSOLUTE path (navigation.yaml has the bare
            # name; navigation.launch.py fills it in the same way).
            'default_nav_to_pose_bt_xml': PathJoinSubstitution(
                [FindPackageShare('linorobot2_navigation'), 'config',
                 'navigate_to_pose_doorway_recovery.xml']),
        },
        convert_types=True,
    )

    lc = LaunchContext()
    ros_distro = EnvironmentVariable('ROS_DISTRO', default_value='jazzy')
    slam_param_name = 'params_file' if ros_distro.perform(lc) == 'foxy' else 'slam_params_file'

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument(
            'resolution',
            default_value='0.05',
            description='SLAM grid resolution in metres (0.05 recommended for large floors)',
        ),
        DeclareLaunchArgument('rosbridge_port', default_value='9090'),
        DeclareLaunchArgument(
            'start_rosbridge',
            default_value='false',
            description='Set true only if agv-bringup/robot.launch.py was started with rosbridge:=false',
        ),
        DeclareLaunchArgument('enable_nav2', default_value='true'),
        DeclareLaunchArgument('enable_explorer', default_value='true'),
        DeclareLaunchArgument('auto_start_explore', default_value='false'),
        DeclareLaunchArgument(
            'publish_mode_contract', default_value='true',
            description='false when agv_mode_manager (agv-bringup) owns /agv/control_mode'),
        DeclareLaunchArgument(
            'maps_dir',
            default_value='~/linorobot2_ws/src/linorobot-new/linorobot2_navigation/maps',
        ),
        Node(
            condition=IfCondition(LaunchConfiguration('publish_mode_contract')),
            package='linorobot2_mapping',
            executable='mode_guard',
            name='mapping_mode_guard',
            output='screen',
        ),
        Node(
            condition=UnlessCondition(LaunchConfiguration('publish_mode_contract')),
            package='linorobot2_mapping',
            executable='mode_guard',
            name='mapping_mode_guard',
            arguments=['--no-contract'],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch_path),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('sim'),
                slam_param_name: configured_slam_params,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(navigation_launch_path),
            condition=IfCondition(LaunchConfiguration('enable_nav2')),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('sim'),
                'params_file': configured_nav2_params,
            }.items(),
        ),
        Node(
            package='linorobot2_mapping',
            executable='frontier_explorer',
            name='frontier_explorer',
            condition=IfCondition(LaunchConfiguration('enable_explorer')),
            output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(LaunchConfiguration('sim'), value_type=bool),
                'auto_start': ParameterValue(LaunchConfiguration('auto_start_explore'), value_type=bool),
            }],
        ),
        Node(
            package='linorobot2_mapping',
            executable='map_saver_node',
            name='agv_map_saver',
            output='screen',
            parameters=[{
                'maps_dir': LaunchConfiguration('maps_dir'),
            }],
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
    ])
