from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('network_interface', default_value='eth0'),
        DeclareLaunchArgument('max_vx', default_value='0.3'),
        DeclareLaunchArgument('max_vy', default_value='0.2'),
        DeclareLaunchArgument('max_vyaw', default_value='0.3'),
        DeclareLaunchArgument('python_bin', default_value='python3.8'),
        DeclareLaunchArgument('gestures_root', default_value='/home/unitree/g1_motions_validated'),

        Node(
            package='g1_driver',
            executable='driver_node',
            name='g1_driver_node',
            output='screen',
            parameters=[{
                'network_interface': LaunchConfiguration('network_interface'),
                'max_vx': LaunchConfiguration('max_vx'),
                'max_vy': LaunchConfiguration('max_vy'),
                'max_vyaw': LaunchConfiguration('max_vyaw'),
                'python_bin': LaunchConfiguration('python_bin'),
                'gestures_root': LaunchConfiguration('gestures_root'),
            }],
        ),
    ])
