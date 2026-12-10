from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('enable_serial', default_value='false',
                              description='Open the Wemos UART port.'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyS7'),
        DeclareLaunchArgument('enable_description', default_value='false',
                              description='Publish the robot model.'),
        LogInfo(msg='Bench layout loaded. Components start only when enabled.'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('sentinel_serial'), 'launch', 'serial.launch.py'])),
            condition=IfCondition(LaunchConfiguration('enable_serial')),
            launch_arguments={'port': LaunchConfiguration('serial_port')}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('sentinel_description'), 'launch', 'description.launch.py'])),
            condition=IfCondition(LaunchConfiguration('enable_description')),
        ),
    ])
