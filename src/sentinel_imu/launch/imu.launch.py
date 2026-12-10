from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='sentinel_imu', executable='imu_node', name='sentinel_imu', output='screen',
            parameters=[PathJoinSubstitution([FindPackageShare('sentinel_imu'), 'config', 'imu.yaml'])],
        ),
    ])
