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

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch.conditions import IfCondition
from nav2_common.launch import RewrittenYaml


MAP_NAME='apartment_map_3' #change to the name of your own map here

def generate_launch_description():
    nav2_launch_path = PathJoinSubstitution(
        [FindPackageShare('nav2_bringup'), 'launch', 'bringup_launch.py']
    )

    rviz_config_path = PathJoinSubstitution(
        [FindPackageShare('linorobot2_navigation'), 'rviz', 'linorobot2_navigation.rviz']
    )

    default_map_path = PathJoinSubstitution(
        [FindPackageShare('linorobot2_navigation'), 'maps', f'{MAP_NAME}.yaml']
    )

    nav2_config_path = PathJoinSubstitution(
        [FindPackageShare('linorobot2_navigation'), 'config', 'navigation.yaml']
    )

    # bt_navigator needs an ABSOLUTE path to the custom BT; resolve it from the
    # installed package instead of hard-coding a user's home directory.
    bt_xml_path = PathJoinSubstitution(
        [FindPackageShare('linorobot2_navigation'), 'config',
         'navigate_to_pose_doorway_recovery.xml']
    )
    nav2_params = RewrittenYaml(
        source_file=nav2_config_path,
        param_rewrites={'default_nav_to_pose_bt_xml': bt_xml_path},
        convert_types=True,
    )

    pose_keeper_path = PathJoinSubstitution(
        [FindPackageShare('linorobot2_navigation'), 'scripts', 'pose_keeper.py']
    )

    object_boxes_path = PathJoinSubstitution(
        [FindPackageShare('linorobot2_navigation'), 'scripts', 'object_boxes.py']
    )

    wall_park_path = PathJoinSubstitution(
        [FindPackageShare('linorobot2_navigation'), 'scripts', 'wall_park.py']
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            name='sim', 
            default_value='false',
            description='Enable use_sime_time to true'
        ),

        DeclareLaunchArgument(
            name='rviz', 
            default_value='false',
            description='Run rviz'
        ),

       DeclareLaunchArgument(
            name='map', 
            default_value=default_map_path,
            description='Navigation map path'
        ),

        # NOTE: nav2_bringup has no initial-pose launch arguments; AMCL takes its
        # initial pose from the /initialpose topic. The pose_keeper below
        # replays the last saved AMCL pose automatically; the map viewer's
        # "set robot pose" button (or `ros2 topic pub /initialpose ...`) is
        # only needed the first time, or after the robot was moved by hand
        # while navigation was down.

        DeclareLaunchArgument(
            name='restore_pose',
            default_value='true',
            description='Auto-localize AMCL from the last saved pose on startup'
        ),

        # Saves /amcl_pose to ~/.ros/linorobot2_last_pose.json (1 Hz) and
        # republishes it to /initialpose on startup until AMCL localizes.
        ExecuteProcess(
            cmd=['python3', pose_keeper_path,
                 '--ros-args', '-p',
                 ['restore:=', LaunchConfiguration('restore_pose')]],
            name='pose_keeper',
            output='screen'
        ),

        # Republishes /map as /map_nav with the operator app's object boxes
        # stamped in; the global costmap plans on /map_nav. REQUIRED: without
        # it the global costmap has no map (see scripts/object_boxes.py).
        ExecuteProcess(
            cmd=['python3', object_boxes_path],
            name='object_boxes',
            output='screen'
        ),

        # Park next to a wall: /park_goal (PoseStamped) -> staging pose via
        # navigate_to_pose, then a slow creep on cmd_vel_nav (smoother + lidar
        # collision monitor still apply). The map page's "park here" sends it.
        ExecuteProcess(
            cmd=['python3', wall_park_path],
            name='wall_park',
            output='screen'
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch_path),
            launch_arguments={
                'map': LaunchConfiguration("map"),
                'use_sim_time': LaunchConfiguration("sim"),
                'params_file': nav2_params,
            }.items()
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config_path],
            condition=IfCondition(LaunchConfiguration("rviz")),
            parameters=[{'use_sim_time': LaunchConfiguration("sim")}]
        )
    ])
