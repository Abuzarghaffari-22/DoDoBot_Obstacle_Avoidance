#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PythonExpression


def generate_launch_description():
    pkg_share = FindPackageShare('obstacle_avoidance')

    default_model_path = PathJoinSubstitution([pkg_share, 'models', 'best.pt'])
    default_calibration_path = PathJoinSubstitution([pkg_share, 'config', 'depth_calibration.yaml'])
    default_object_heights_path = PathJoinSubstitution([pkg_share, 'config', 'object_heights.yaml'])

    args = [
        # --- camera ---
        DeclareLaunchArgument('camera_source', default_value='webcam',
                               description="'webcam' or 'droidcam'"),
        DeclareLaunchArgument('webcam_index', default_value='0',
                               description='webcam device index (integer)'),
        DeclareLaunchArgument('droidcam_url', default_value='http://192.168.1.23:4747/video'),
        DeclareLaunchArgument('frame_width', default_value='1280'),
        DeclareLaunchArgument('frame_height', default_value='720'),
        DeclareLaunchArgument('fps', default_value='15.0'),

        # --- YOLO ---
        DeclareLaunchArgument('model_path', default_value=default_model_path),
        DeclareLaunchArgument('confidence_threshold', default_value='0.25'),
        DeclareLaunchArgument('device', default_value='cpu'),

        # --- depth estimation ---
        DeclareLaunchArgument('depth_model_id', default_value='depth-anything/Depth-Anything-V2-Small-hf'),
        DeclareLaunchArgument('use_gpu', default_value='false'),
        DeclareLaunchArgument('process_every_n_frames', default_value='2'),

        # --- distance fusion ---
        DeclareLaunchArgument('calibration_path', default_value=default_calibration_path),
        DeclareLaunchArgument('object_heights_path', default_value=default_object_heights_path),
        DeclareLaunchArgument('focal_length_px', default_value='1108.0'),
        DeclareLaunchArgument('distance_method', default_value='bbox_area'),

        # --- safety / control ---
        DeclareLaunchArgument('safety_threshold_m', default_value='2.00'),
        DeclareLaunchArgument('linear_speed', default_value='0.15'),
        DeclareLaunchArgument('angular_speed', default_value='0.5'),

        # --- visualization ---
        DeclareLaunchArgument('show_window', default_value='true'),
    ]

    camera_node = Node(
        package='obstacle_avoidance',
        executable='camera_node',
        name='camera_node',
        output='screen',
        parameters=[{
            'camera_source': LaunchConfiguration('camera_source'),
            'webcam_index': PythonExpression(['int("', LaunchConfiguration('webcam_index'), '")']),
            'droidcam_url': LaunchConfiguration('droidcam_url'),
            'frame_width': PythonExpression(['int("', LaunchConfiguration('frame_width'), '")']),
            'frame_height': PythonExpression(['int("', LaunchConfiguration('frame_height'), '")']),
            'fps': PythonExpression(['float("', LaunchConfiguration('fps'), '")']),
        }],
    )

    yolo_node = Node(
        package='obstacle_avoidance',
        executable='yolo_node',
        name='yolo_node',
        output='screen',
        parameters=[{
            'model_path': LaunchConfiguration('model_path'),
            'confidence_threshold': LaunchConfiguration('confidence_threshold'),
            'device': LaunchConfiguration('device'),
        }],
    )

    depth_node = Node(
        package='obstacle_avoidance',
        executable='depth_estimation_node',
        name='depth_estimation_node',
        output='screen',
        parameters=[{
            'model_id': LaunchConfiguration('depth_model_id'),
            'use_gpu': LaunchConfiguration('use_gpu'),
            'process_every_n_frames': LaunchConfiguration('process_every_n_frames'),
        }],
    )

    distance_node = Node(
        package='obstacle_avoidance',
        executable='distance_node',
        name='distance_node',
        output='screen',
        parameters=[{
            'calibration_path': LaunchConfiguration('calibration_path'),
            'distance_method': LaunchConfiguration('distance_method'),
            'safety_threshold_m': LaunchConfiguration('safety_threshold_m'),
            'frame_width': PythonExpression(['int("', LaunchConfiguration('frame_width'), '")']),
            'frame_height': PythonExpression(['int("', LaunchConfiguration('frame_height'), '")']),
        }],
    )

    safety_zone_node = Node(
        package='obstacle_avoidance',
        executable='safety_zone_node',
        name='safety_zone_node',
        output='screen',
        parameters=[{
            'safety_threshold_m': LaunchConfiguration('safety_threshold_m'),
            'frame_width': LaunchConfiguration('frame_width'),
        }],
    )

    robot_controller_node = Node(
        package='obstacle_avoidance',
        executable='robot_controller_node',
        name='robot_controller_node',
        output='screen',
        parameters=[{
            'linear_speed': LaunchConfiguration('linear_speed'),
            'angular_speed': LaunchConfiguration('angular_speed'),
        }],
    )

    visualization_node = Node(
        package='obstacle_avoidance',
        executable='visualization_node',
        name='visualization_node',
        output='screen',
        parameters=[{
            'show_window': LaunchConfiguration('show_window'),
            'safety_threshold_m': LaunchConfiguration('safety_threshold_m'),
        }],
    )

    nodes = [
        camera_node,
        yolo_node,
        depth_node,
        distance_node,
        safety_zone_node,
        robot_controller_node,
        visualization_node,
    ]

    return LaunchDescription(args + nodes)
