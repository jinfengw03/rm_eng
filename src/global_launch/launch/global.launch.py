from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_hik_camera_arg = DeclareLaunchArgument(
        'use_hik_camera',
        default_value='false',
        description='Launch third-party hik_camera driver (requires MVS SDK and removed COLCON_IGNORE)'
    )
    use_serial_port_arg = DeclareLaunchArgument(
        'use_serial_port',
        default_value='false',
        description='Launch serial_port hardware bridge node'
    )
    use_front_sign_detector_arg = DeclareLaunchArgument(
        'use_front_sign_detector',
        default_value='false',
        description='Launch front_sign_detector perception node'
    )
    use_mine_detector_arg = DeclareLaunchArgument(
        'use_mine_detector',
        default_value='true',
        description='Launch mine_detector node to publish /payload_state for 224 mm mine cubes'
    )
    mine_side_length_m_arg = DeclareLaunchArgument(
        'mine_side_length_m',
        default_value='0.224',
        description='Cube mine side length in meters'
    )
    update_urdf_on_payload_change_arg = DeclareLaunchArgument(
        'update_urdf_on_payload_change',
        default_value='true',
        description='Update mine_joint origin and republish robot_description on /payload_state updates'
    )
    auto_replan_on_payload_change_arg = DeclareLaunchArgument(
        'auto_replan_on_payload_change',
        default_value='true',
        description='Trigger MoveIt2 replanning when payload attachment or offset changes'
    )
    execute_trajectory_arg = DeclareLaunchArgument(
        'execute_trajectory',
        default_value='false',
        description='Allow rm_eng_auto_control to execute planned MoveIt2 trajectories'
    )
    publish_default_slot_arg = DeclareLaunchArgument(
        'publish_default_slot',
        default_value='false',
        description='Publish a hardcoded test slot obstacle on rm_eng_auto_control startup'
    )
    publish_simulated_joint_states_arg = DeclareLaunchArgument(
        'publish_simulated_joint_states',
        default_value='true',
        description='Publish /joint_states from rm_eng_action_server (set false when serial_port is active)'
    )
    image_topic_arg = DeclareLaunchArgument(
        'image_topic',
        default_value='/camera1/image_raw',
        description='Input image topic for vision detectors'
    )
    show_debug_windows_arg = DeclareLaunchArgument(
        'show_debug_windows',
        default_value='false',
        description='Enable OpenCV imshow debug windows'
    )

    hik_camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('hik_camera'), 'launch', 'hik_camera.launch.py'
            ])
        ),
        condition=IfCondition(LaunchConfiguration('use_hik_camera'))
    )

    moveit_demo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('robotic_arm_moveit_config'), 'launch', 'demo.launch.py'
            ])
        )
    )

    serial_port_node = Node(
        name='serial_port_node',
        package='serial_port',
        executable='serial_port_node',
        output='both',
        condition=IfCondition(LaunchConfiguration('use_serial_port'))
    )

    rm_eng_action_server_node = Node(
        name='rm_eng_action_server_node',
        package='rm_eng_action_server',
        executable='rm_eng_action_server_node',
        output='screen',
        parameters=[{
            'publish_simulated_joint_states': LaunchConfiguration('publish_simulated_joint_states'),
        }],
    )

    rm_eng_auto_control_node = Node(
        name='rm_eng_auto_control_node',
        package='rm_eng_auto_control',
        executable='rm_eng_auto_control_node',
        output='screen',
        parameters=[{
            'execute_trajectory': LaunchConfiguration('execute_trajectory'),
            'publish_default_slot': LaunchConfiguration('publish_default_slot'),
            'update_urdf_on_payload_change': LaunchConfiguration('update_urdf_on_payload_change'),
            'auto_replan_on_payload_change': LaunchConfiguration('auto_replan_on_payload_change'),
            'urdf_path': PathJoinSubstitution([
                FindPackageShare('robotic_arm'), 'urdf', 'robotic_arm.urdf'
            ]),
        }],
    )

    mine_detector_node = Node(
        name='mine_detector_node',
        package='mine_detector',
        executable='mine_detector_node',
        output='screen',
        parameters=[{
            'image_topic': LaunchConfiguration('image_topic'),
            'mine_side_length_m': LaunchConfiguration('mine_side_length_m'),
            'show_debug_windows': LaunchConfiguration('show_debug_windows'),
        }],
        condition=IfCondition(LaunchConfiguration('use_mine_detector'))
    )

    front_sign_detector_node = Node(
        name='front_sign_detector_node',
        package='front_sign_detector',
        executable='front_sign_detector_node',
        output='screen',
        parameters=[{
            'image_topic': LaunchConfiguration('image_topic'),
            'show_debug_windows': LaunchConfiguration('show_debug_windows'),
        }],
        condition=IfCondition(LaunchConfiguration('use_front_sign_detector'))
    )

    goal_state_publisher_node = Node(
        name='goal_state_publisher_node',
        package='goal_state_publisher',
        executable='goal_state_publisher_node',
        output='screen',
    )

    return LaunchDescription([
        use_hik_camera_arg,
        use_serial_port_arg,
        use_front_sign_detector_arg,
        use_mine_detector_arg,
        mine_side_length_m_arg,
        update_urdf_on_payload_change_arg,
        auto_replan_on_payload_change_arg,
        execute_trajectory_arg,
        publish_default_slot_arg,
        publish_simulated_joint_states_arg,
        image_topic_arg,
        show_debug_windows_arg,
        hik_camera_launch,
        moveit_demo_launch,
        serial_port_node,
        rm_eng_action_server_node,
        rm_eng_auto_control_node,
        mine_detector_node,
        front_sign_detector_node,
        goal_state_publisher_node,
    ])
