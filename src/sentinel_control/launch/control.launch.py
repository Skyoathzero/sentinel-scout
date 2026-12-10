from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('base_port', description='Serial device of the ESP32 motor controller, by path.'),
        DeclareLaunchArgument('base_config', default_value=PathJoinSubstitution([
            FindPackageShare('sentinel_control'), 'config', 'base.yaml'])),
        Node(
            package='sentinel_serial', executable='serial_bridge', name='base_serial_bridge', output='screen',
            parameters=[{
                'port': LaunchConfiguration('base_port'), 'baudrate': 115200,
                'command_topic': '/base/command', 'reply_topic': '/base/reply', 'log_lines': False,
                'hold_in_reset_until_listened_to': True,
            }],
        ),
        Node(
            package='sentinel_control', executable='base_driver', name='sentinel_base_driver', output='screen',
            parameters=[LaunchConfiguration('base_config')],
        ),
    ])
