from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'red_threshold', default_value='100',
            description='Threshold value for red color detection'
        ),
        DeclareLaunchArgument(
            'blue_threshold', default_value='80',
            description='Threshold value for blue color detection'
        ),
        DeclareLaunchArgument(
            'min_area', default_value='1000.0',
            description='Minimum area for contour detection'
        ),
        DeclareLaunchArgument(
            'max_area', default_value='10000.0',
            description='Maximum area for contour detection'
        ),
        DeclareLaunchArgument(
            'min_small_square_area', default_value='300.0',
            description='Minimum area for small square detection'
        ),
        DeclareLaunchArgument(
            'max_small_square_area', default_value='1000.0',
            description='Maximum area for small square detection'
        ),
        DeclareLaunchArgument(
            'detect_blue_color', default_value='false',
            description='Detect blue color instead of red'
        ),
        DeclareLaunchArgument(
            'camera_to_reference_pitch', default_value='0.0',
            description='Camera to reference pitch (PENDING: unit/convention verification)'
        ),
        DeclareLaunchArgument(
            'camera_to_reference_yaw', default_value='0.0',
            description='Camera to reference yaw (PENDING: unit/convention verification)'
        ),
        DeclareLaunchArgument(
            'camera_to_reference_roll', default_value='0.0',
            description='Camera to reference roll (PENDING: unit/convention verification)'
        ),
        DeclareLaunchArgument(
            'image_topic', default_value='/camera1/image_raw',
            description='Input image topic'
        ),
        DeclareLaunchArgument(
            'show_debug_windows', default_value='false',
            description='Enable OpenCV imshow debug windows'
        ),
        DeclareLaunchArgument(
            'camera_config_path', default_value='',
            description='Optional override path for camera calibration YAML (defaults to package share)'
        ),
        Node(
            name='front_sign_detector_node',
            package='front_sign_detector',
            executable='front_sign_detector_node',
            output='screen',
            parameters=[{
                'red_threshold': LaunchConfiguration('red_threshold'),
                'blue_threshold': LaunchConfiguration('blue_threshold'),
                'min_area': LaunchConfiguration('min_area'),
                'max_area': LaunchConfiguration('max_area'),
                'min_small_square_area': LaunchConfiguration('min_small_square_area'),
                'max_small_square_area': LaunchConfiguration('max_small_square_area'),
                'detect_blue_color': LaunchConfiguration('detect_blue_color'),
                'camera_to_reference_pitch': LaunchConfiguration('camera_to_reference_pitch'),
                'camera_to_reference_yaw': LaunchConfiguration('camera_to_reference_yaw'),
                'camera_to_reference_roll': LaunchConfiguration('camera_to_reference_roll'),
                'image_topic': LaunchConfiguration('image_topic'),
                'show_debug_windows': LaunchConfiguration('show_debug_windows'),
                'camera_config_path': LaunchConfiguration('camera_config_path'),
            }]
        ),
    ])
