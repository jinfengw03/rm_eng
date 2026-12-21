from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'image_topic', default_value='/camera1/image_raw',
            description='Input camera image topic'
        ),
        DeclareLaunchArgument(
            'payload_topic', default_value='/payload_state',
            description='Output PayloadState topic'
        ),
        DeclareLaunchArgument(
            'mine_side_length_m', default_value='0.224',
            description='Cube mine side length in meters'
        ),
        DeclareLaunchArgument(
            'show_debug_windows', default_value='false',
            description='Enable OpenCV debug display windows'
        ),
        DeclareLaunchArgument(
            'model_path', default_value='',
            description='Optional override path to ONNX model (defaults to package share)'
        ),
        DeclareLaunchArgument(
            'camera_config_path', default_value='',
            description='Optional override path to camera calibration YAML'
        ),
        Node(
            name='mine_detector_node',
            package='mine_detector',
            executable='mine_detector_node',
            output='screen',
            parameters=[{
                'image_topic': LaunchConfiguration('image_topic'),
                'payload_topic': LaunchConfiguration('payload_topic'),
                'mine_side_length_m': LaunchConfiguration('mine_side_length_m'),
                'show_debug_windows': LaunchConfiguration('show_debug_windows'),
                'model_path': LaunchConfiguration('model_path'),
                'camera_config_path': LaunchConfiguration('camera_config_path'),
            }],
        ),
    ])
