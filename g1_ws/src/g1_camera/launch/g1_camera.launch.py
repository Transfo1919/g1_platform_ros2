from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='g1_camera', executable='ugreen_frame_bridge_node',
             name='ugreen_frame_bridge_node', output='screen'),
        Node(package='g1_camera', executable='realsense_camera_node',
             name='realsense_camera_node', output='screen'),
    ])
