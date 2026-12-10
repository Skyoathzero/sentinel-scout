import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from sentinel_navigation.launch_support import packaged_config, parameter_file


def mapping_nodes(context):
    params = parameter_file(context, 'slam_params_file')
    launch_file = os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_file), launch_arguments={
        'slam_params_file': params, 'use_sim_time': 'false',
        'autostart': LaunchConfiguration('slam_autostart')}.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('slam_params_file', default_value=packaged_config('slam.yaml'),
                              description='SLAM Toolbox parameters.'),
        DeclareLaunchArgument('slam_autostart', default_value='true',
                              description='Configure and activate SLAM at start. Mapping does not move the robot.'),
        OpaqueFunction(function=mapping_nodes),
    ])
