# D435i + object detection, located in the SLAM/AMCL map.
#
#     ros2 launch linorobot2_bringup camera.launch.py
#
# Runs alongside robot.launch.py (which owns map/odom/base_footprint TF) and
# adds:
#   realsense2_camera   color + depth aligned to color, 640x480 @ 15 fps
#                       (the camera is on a USB 2 port: higher modes fail;
#                       IMU/pointcloud off -- unused, and both cost CPU)
#   base_footprint -> camera_link   static mount transform (cam_* args below)
#   object_detector.py  YOLOX-s (TensorRT GPU) -> /detections (pixels) and
#                       /detected_objects (+ /markers) in the map frame
#
# Model: ~/models/yolox_s.onnx (see TESTING.md section 26 for the download).

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (EnvironmentVariable, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    cfg = LaunchConfiguration
    cam = '/camera/camera/'
    args = [
        ('model_path', PathJoinSubstitution(
            [EnvironmentVariable('HOME'), 'models', 'yolox_s.onnx']),
         'YOLOX ONNX model (s: 25 ms/frame TensorRT FP16; nano on CPU: ~130 ms)'),
        ('rate_hz', '8.0', 'Inference rate cap'),
        ('threads', '4', 'CPU threads for inference (Jetson has 6 cores)'),
        ('map_frame', 'map', 'Frame objects are tracked in (base_footprint to test without SLAM/AMCL)'),
        ('debug_image', 'true', 'Publish /detections/image with boxes drawn (only '
                                'built while subscribed, e.g. the :8000 camera view)'),
        # Camera mount on the robot (base_footprint -> camera_link), metres /
        # radians. camera_link is the D435i body: x forward, z up.
        # Remounted 2026-12-09; height and tilt measured by fitting the floor
        # plane in the depth image (579 points, 1.2 cm residual): 0.21 m high,
        # 7.1 deg down. x kept from the 2026-12-06 hand measurement (0.20 m
        # behind the front edge; front edge = 0.275 m ahead of the centre).
        ('cam_x', '0.075', 'Camera forward of the rotation centre'),
        ('cam_y', '0.0', 'Camera left of the centre line'),
        ('cam_z', '0.21', 'Camera height above the floor'),
        ('cam_yaw', '0.0', 'Camera yaw (0 = facing forward)'),
        ('cam_pitch', '0.124', 'Camera pitch, rad (positive = tilted DOWN; 7.1 deg)'),
    ]
    return LaunchDescription([
        *[DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in args],

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])),
            launch_arguments={
                'rgb_camera.color_profile': '640,480,15',
                'depth_module.depth_profile': '640,480,15',
                'align_depth.enable': 'true',
                'enable_gyro': 'false',
                'enable_accel': 'false',
                'pointcloud.enable': 'false',
                'initial_reset': 'true',
            }.items(),
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_camera',
            arguments=['--x', cfg('cam_x'), '--y', cfg('cam_y'), '--z', cfg('cam_z'),
                       '--yaw', cfg('cam_yaw'), '--pitch', cfg('cam_pitch'),
                       '--frame-id', 'base_footprint', '--child-frame-id', 'camera_link'],
        ),

        Node(
            package='linorobot2_bringup',
            executable='object_detector.py',
            name='object_detector',
            output='screen',
            parameters=[{
                'model_path': cfg('model_path'),
                'rate_hz': ParameterValue(cfg('rate_hz'), value_type=float),
                'threads': ParameterValue(cfg('threads'), value_type=int),
                'map_frame': cfg('map_frame'),
                'publish_debug_image': ParameterValue(cfg('debug_image'), value_type=bool),
            }],
            remappings=[
                ('color', cam + 'color/image_raw'),
                ('depth', cam + 'aligned_depth_to_color/image_raw'),
                ('camera_info', cam + 'color/camera_info'),
            ],
        ),
    ])
