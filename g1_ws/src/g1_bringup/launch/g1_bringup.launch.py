from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('network_interface', default_value='eth0'),
        DeclareLaunchArgument('gestures_root', default_value='/home/unitree/g1_motions_validated'),
        DeclareLaunchArgument('mains_dir', default_value='/home/unitree/g1_motions_validated/mains'),
        DeclareLaunchArgument('python_bin', default_value='python3.8'),
        DeclareLaunchArgument('model_path', default_value='/home/unitree/yolo26n.engine'),

        # ── Couche materielle (bras, jambes, mains, telemetrie) ──────────
        Node(
            package='g1_driver', executable='driver_node', name='g1_driver_node',
            output='screen',
            parameters=[{
                'network_interface': LaunchConfiguration('network_interface'),
                'gestures_root': LaunchConfiguration('gestures_root'),
                'python_bin': LaunchConfiguration('python_bin'),
            }],
        ),
        Node(
            package='g1_telemetry', executable='telemetry_node', name='g1_telemetry_node',
            output='screen',
            parameters=[{'network_interface': LaunchConfiguration('network_interface')}],
        ),
        Node(
            package='g1_hands', executable='hands_node', name='g1_hands_node',
            output='screen',
            parameters=[{'mains_dir': LaunchConfiguration('mains_dir')}],
        ),

        # ── Pont app tablette (Flutter) ───────────────────────────────────
        Node(
            package='g1_bridge', executable='bridge_node', name='g1_bridge_node',
            output='screen',
        ),

        # ── Couche vision (partagee entre les deux apps) ──────────────────
        Node(package='g1_camera', executable='ugreen_frame_bridge_node',
             name='ugreen_frame_bridge_node', output='screen'),
        Node(package='g1_camera', executable='realsense_camera_node',
             name='realsense_camera_node', output='screen'),
        Node(package='g1_vision', executable='yolo_ugreen_node',
             name='yolo_ugreen_node', output='screen',
             parameters=[{'model_path': LaunchConfiguration('model_path')}]),
        Node(package='g1_vision', executable='merge_node',
             name='vision_merge_node', output='screen'),
        Node(package='g1_vision', executable='vision_http_bridge_node',
             name='vision_http_bridge_node', output='screen'),
    ])
