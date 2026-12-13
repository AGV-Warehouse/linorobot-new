"""Standalone fleet launch. Requires an explicit real map; no automatic motion."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, GroupAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from nav2_common.launch import RewrittenYaml


def parameter_files(package, namespace, bridge_config, nav_config=None, use_object_boxes=True):
    """Localization applies its own root; explicit fleet nodes need one here."""
    rewrites = {'default_nav_to_pose_bt_xml': str(package / 'config/fleet_navigate.xml')}
    if not use_object_boxes:
        rewrites['map_topic'] = 'map'
    raw_params = RewrittenYaml(
        source_file=nav_config if nav_config is not None else str(package / 'config/fleet_navigation.yaml'),
        param_rewrites=rewrites,
        convert_types=True)
    params = RewrittenYaml(source_file=raw_params, root_key=namespace,
                           param_rewrites={}, convert_types=True)
    bridge_params = RewrittenYaml(source_file=bridge_config,
                                  root_key=namespace, param_rewrites={}, convert_types=True)
    return raw_params, params, bridge_params


def costmap_remaps(namespace, map_topic='map_nav'):
    """(planner, controller) remappings from the costmaps' namespaced copies of
    the relative layer topics onto the robot's own /<ns>/<map_topic> and /<ns>/scan.
    map_topic is map_nav normally, map when use_object_boxes:=false."""
    ns = f'/{namespace}' if namespace else ''
    return ([(f'{ns}/global_costmap/{map_topic}', f'{ns}/{map_topic}'),
             (f'{ns}/global_costmap/scan', f'{ns}/scan')],
            [(f'{ns}/local_costmap/scan', f'{ns}/scan')])


def start(context):
    package = Path(get_package_share_directory('linorobot2_fleet_bridge'))
    nav = Path(get_package_share_directory('nav2_bringup'))
    map_path = Path(LaunchConfiguration('map').perform(context)).expanduser()
    if not map_path.is_file():
        raise RuntimeError('map:= must point to a real map-server YAML file')
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    use_object_boxes = LaunchConfiguration('use_object_boxes', default='true').perform(context).lower() in ('true', '1')
    raw_params, params, bridge_params = parameter_files(
        package, namespace, LaunchConfiguration('bridge_config'),
        LaunchConfiguration('nav_params_file', default=str(package / 'config/fleet_navigation.yaml')),
        use_object_boxes=use_object_boxes)
    # Costmap layer topics in fleet_navigation.yaml are relative (map_nav, scan)
    # so a namespace applies -- but relative names resolve under the COSTMAP's
    # namespace (/<ns>/global_costmap/map_nav, /<ns>/local_costmap/scan), where
    # nothing publishes. Remap them onto the robot's /<ns>/map_nav and /<ns>/scan.
    # Without this the fleet planner ran with no map and no lidar (2026-12-07).
    # use_object_boxes:=false rewrites map_topic to map, so remap that instead.
    planner_remaps, controller_remaps = costmap_remaps(
        namespace, 'map_nav' if use_object_boxes else 'map')
    actions = []
    if LaunchConfiguration('start_hardware').perform(context).lower() in ('true', '1'):
        base = Path(get_package_share_directory('linorobot2_bringup'))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(base / 'launch/robot.launch.py')),
            launch_arguments={'slam': 'false', 'map_viewer': 'false'}.items()))
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav / 'launch/localization_launch.py')),
            launch_arguments={'map': str(map_path), 'params_file': raw_params,
                              'namespace': namespace,
                              'use_composition': 'False', 'use_sim_time': LaunchConfiguration('sim')}.items()),
    )
    if use_object_boxes:
        # Republishes map as map_nav with the operator app's object boxes; the
        # global costmap plans on map_nav, so without this no route can plan.
        # A plain script ignores PushRosNamespace: pass the namespace itself.
        actions.append(
            ExecuteProcess(
                cmd=['python3', str(Path(get_package_share_directory('linorobot2_navigation'))
                                    / 'scripts/object_boxes.py'),
                     '--ros-args', '-r', f'__ns:=/{namespace}',
                     '-p', ['use_sim_time:=', LaunchConfiguration('sim')]],
                name='object_boxes', output='screen'),
        )
    actions += [
        # Explicit nodes/remaps: do not run navigation_launch's direct cmd_vel_nav
        # connection between controller and smoother, or the authorization gate is bypassed.
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             remappings=planner_remaps,
             parameters=[params, {'use_sim_time': LaunchConfiguration('sim')}], output='screen'),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             parameters=[params, {'use_sim_time': LaunchConfiguration('sim')}], output='screen',
             remappings=[('cmd_vel', 'fleet/cmd_vel_requested')] + controller_remaps),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             parameters=[params, {'use_sim_time': LaunchConfiguration('sim')}], output='screen',
             remappings=[('cmd_vel', 'fleet/cmd_vel_authorized'), ('cmd_vel_smoothed', 'cmd_vel_smoothed')]),
        Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor',
             parameters=[params, {'use_sim_time': LaunchConfiguration('sim')}], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_fleet', output='screen',
             parameters=[{'autostart': True, 'use_sim_time': LaunchConfiguration('sim'),
                          'node_names': ['planner_server', 'controller_server',
                                         'velocity_smoother', 'collision_monitor']}]),
        Node(package='linorobot2_fleet_bridge', executable='fleet_bridge', output='screen',
             condition=IfCondition(LaunchConfiguration('start_bridge', default='true')),
             parameters=[bridge_params,
                         {'use_sim_time': LaunchConfiguration('sim')}]),
    ]
    return [GroupAction(actions=[PushRosNamespace(namespace),
                                 SetRemap(src='/tf', dst='tf'),
                                 SetRemap(src='/tf_static', dst='tf_static'), *actions])]


def generate_launch_description():
    package = Path(get_package_share_directory('linorobot2_fleet_bridge'))
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('map', description='Absolute path to commissioned map YAML'),
        DeclareLaunchArgument('nav_params_file', default_value=str(package / 'config/fleet_navigation.yaml'),
                              description='Nav2/localization YAML override; defaults to commissioned fleet settings'),
        DeclareLaunchArgument('bridge_config', default_value=str(package / 'config/bridge.yaml')),
        DeclareLaunchArgument('start_bridge', default_value='true',
                              description='Start Bridge; false allows an explicitly supervised independent Bridge process'),
        DeclareLaunchArgument('start_hardware', default_value='false'),
        DeclareLaunchArgument('use_object_boxes', default_value='true',
                              description='Launch object_boxes (/map_nav) for real robot; false uses /map (e.g. isolated SIM)'),
        DeclareLaunchArgument('sim', default_value='false'),
        OpaqueFunction(function=start),
    ])
