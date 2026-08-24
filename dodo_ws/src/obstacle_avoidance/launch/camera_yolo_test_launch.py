#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('obstacle_avoidance')
    default_model_path = PathJoinSubstitution([pkg_share, 'models', 'best.pt'])

    args = [
        DeclareLaunchArgument('camera_source', default_value='droidcam'),
        DeclareLaunchArgument('webcam_index', default_value='0'),
        DeclareLaunchArgument('droidcam_url', default_value='http://192.168.1.23:4747/video'),
        DeclareLaunchArgument('model_path', default_value=default_model_path),
        DeclareLaunchArgument('confidence_threshold', default_value='0.25'),
    ]

    camera_node = Node(
        package='obstacle_avoidance', executable='camera_node', name='camera_node',
        output='screen',
        parameters=[{
            'camera_source': LaunchConfiguration('camera_source'),
            'webcam_index': PythonExpression(['int("', LaunchConfiguration('webcam_index'), '")']),
            'droidcam_url': LaunchConfiguration('droidcam_url'),
        }],
    )

    yolo_node = Node(
        package='obstacle_avoidance', executable='yolo_node', name='yolo_node',
        output='screen',
        parameters=[{
            'model_path': LaunchConfiguration('model_path'),
            'confidence_threshold': LaunchConfiguration('confidence_threshold'),
        }],
    )

    return LaunchDescription(args + [camera_node, yolo_node])
