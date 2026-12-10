from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue

from sentinel_navigation.launch_support import packaged_config, parameter_file

SERVERS = [
    ('nav2_controller', 'controller_server'),
    ('nav2_planner', 'planner_server'),
    ('nav2_behaviors', 'behavior_server'),
    ('nav2_bt_navigator', 'bt_navigator'),
]


def navigation_nodes(context):
    params = [ParameterFile(parameter_file(context, 'nav2_params_file'), allow_substs=True)]
    if LaunchConfiguration('tether_planner').perform(context).strip().lower() == 'true':
        params.append(ParameterFile(parameter_file(context, 'tether_planner_params_file'), allow_substs=True))
    nodes = [Node(
        package=package, executable=name, name=name, output='screen',
        parameters=params + [{'use_sim_time': False, 'enable_stamped_cmd_vel': True}],
        remappings=[('cmd_vel', LaunchConfiguration('cmd_vel_topic'))],
    ) for package, name in SERVERS]
    nodes.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': ParameterValue(LaunchConfiguration('nav2_autostart'), value_type=bool),
            'node_names': [name for _, name in SERVERS],
        }],
    ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('nav2_params_file', default_value=packaged_config('nav2.yaml'),
                              description='Nav2 parameters.'),
        DeclareLaunchArgument('tether_planner', default_value='false',
                              description='Plan with the tether-aware planner instead of plain NavFn.'),
        DeclareLaunchArgument('tether_planner_params_file', default_value=packaged_config('tether_planner.yaml'),
                              description='Tether-aware planner parameters, applied on top of the Nav2 parameters.'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel',
                              description='TwistStamped velocity commands for the base driver.'),
        DeclareLaunchArgument('nav2_autostart', default_value='false',
                              description='Activate Nav2 at start. Off by default: an active Nav2 can command motion.'),
        OpaqueFunction(function=navigation_nodes),
    ])
