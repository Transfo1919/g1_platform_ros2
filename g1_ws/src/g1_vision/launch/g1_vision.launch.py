from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model_path', default_value='/home/unitree/yolo26n.engine'),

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
