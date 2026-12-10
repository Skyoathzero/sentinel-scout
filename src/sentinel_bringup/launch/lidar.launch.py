from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from sentinel_bringup.ports import load_ports


def generate_launch_description():
    ports = load_ports()
    return LaunchDescription([
        DeclareLaunchArgument('lidar_port', default_value=ports['lidar_port'],
                              description='Serial device of the RPLIDAR A1 adapter, by path.'),
        Node(
            package='sllidar_ros2', executable='sllidar_node', name='sllidar_node', output='screen',
            parameters=[{
                'channel_type': 'serial',
                'serial_port': LaunchConfiguration('lidar_port'),
                'serial_baudrate': ParameterValue(ports['lidar_baudrate'], value_type=int),
                'frame_id': 'laser',
                'inverted': False,
                'angle_compensate': True,
            }],
        ),
    ])
