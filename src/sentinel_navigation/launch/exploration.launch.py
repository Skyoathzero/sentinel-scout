from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

from sentinel_navigation.launch_support import packaged_config, parameter_file


def exploration_nodes(context):
    return [Node(package='explore_lite', executable='explore', name='explore_node', output='screen',
                 parameters=[parameter_file(context, 'explorer_params_file'), {'use_sim_time': False}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('explorer_params_file', default_value=packaged_config('explore.yaml'),
                              description='Frontier explorer parameters.'),
        OpaqueFunction(function=exploration_nodes),
    ])
