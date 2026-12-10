"""Start the serial-only bench node when this launch is explicitly selected."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyS7'),
        Node(
            package='sentinel_serial', executable='serial_bridge',
            name='wemos_serial_bridge', output='screen',
            parameters=[
                PathJoinSubstitution([FindPackageShare('sentinel_serial'),
                                      'config', 'serial.yaml']),
                {'port': LaunchConfiguration('port')},
            ],
        ),
    ])
