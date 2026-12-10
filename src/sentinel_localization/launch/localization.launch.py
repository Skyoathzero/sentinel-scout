from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ekf_config', default_value=PathJoinSubstitution([
            FindPackageShare('sentinel_localization'), 'config', 'ekf.yaml']),
            description='robot_localization EKF parameters.'),
        Node(
            package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
            parameters=[LaunchConfiguration('ekf_config'), {'use_sim_time': False}],
        ),
    ])
