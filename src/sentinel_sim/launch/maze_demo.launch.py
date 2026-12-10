import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from sentinel_bringup.ports import load_ports

MAZE_SLAM_OVERRIDES = {'do_loop_closing': False}
MAZE_CONTROLLER_OVERRIDES = {
    'PathHandler': {'prune_distance': 0.5},
    'general_goal_checker': {'xy_goal_tolerance': 0.2, 'yaw_goal_tolerance': 3.14},
    'FollowPath': {'xy_goal_tolerance': 0.2},
}
MAZE_EXPLORER_OVERRIDES = {'visualize': True, 'planner_frequency': 1.0}
ROBOT_IMU_TOPIC = '/robot/imu'


def adjusted_copy(file_name, adjust):
    packaged = Path(get_package_share_directory('sentinel_navigation')) / 'config' / file_name
    parameters = yaml.safe_load(packaged.read_text())
    adjust(parameters)
    adjusted = Path(tempfile.gettempdir()) / ('sentinel_maze_' + file_name)
    adjusted.write_text(yaml.safe_dump(parameters))
    return str(adjusted)


def maze_slam_parameters():
    return adjusted_copy('slam.yaml', lambda parameters: parameters['slam_toolbox']['ros__parameters'].update(
        MAZE_SLAM_OVERRIDES))


def adjust_controller(parameters):
    controller = parameters['controller_server']['ros__parameters']
    for section, overrides in MAZE_CONTROLLER_OVERRIDES.items():
        controller[section].update(overrides)


def maze_nav2_parameters():
    return adjusted_copy('nav2.yaml', adjust_controller)


def maze_explorer_parameters():
    return adjusted_copy('explore.yaml', lambda parameters: parameters['explore_node']['ros__parameters'].update(
        MAZE_EXPLORER_OVERRIDES))


def include(package, launch_file, arguments=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])),
        launch_arguments=(arguments or {}).items(),
    )


def enabled(context, name):
    value = LaunchConfiguration(name).perform(context).strip().lower()
    if value not in ('true', 'false'):
        raise RuntimeError('%s must be true or false, got %r' % (name, value))
    return value == 'true'


def layers(context):
    parameters = LaunchConfiguration('sim_params_file')
    actions = [
        LogInfo(msg='Sentinel Scout maze run: the LiDAR, IMU and wheel odometry come from the simulator. '
                    'The real LiDAR, IMU and base driver are not started.'),
        include('sentinel_description', 'description.launch.py'),
        include('sentinel_localization', 'localization.launch.py'),
        LogInfo(msg='Maze run SLAM overrides (identical maze cells cause false loop closures): %s' % MAZE_SLAM_OVERRIDES),
        include('sentinel_navigation', 'mapping.launch.py', {'slam_params_file': maze_slam_parameters()}),
        LogInfo(msg='Maze run controller overrides (a goal just behind a wall stalls DWB with the long look-ahead; '
                    'turning to a heading at each frontier and waiting 5 s for the next one made the run stop and go): %s, %s'
                    % (MAZE_CONTROLLER_OVERRIDES, MAZE_EXPLORER_OVERRIDES)),
        include('sentinel_navigation', 'navigation.launch.py', {
            'nav2_autostart': 'true', 'nav2_params_file': maze_nav2_parameters()}),
        include('sentinel_navigation', 'exploration.launch.py', {'explorer_params_file': maze_explorer_parameters()}),
        Node(package='sentinel_sim', executable='sim_node', name='sentinel_maze_sim', output='screen',
             parameters=[parameters, {'seed': ParameterValue(LaunchConfiguration('seed'), value_type=int)}]),
        Node(package='sentinel_sim', executable='viewer_node', name='sentinel_maze_viewer', output='screen',
             parameters=[parameters, {'mirror_enabled': enabled(context, 'mirror')}]),
    ]
    if enabled(context, 'robot_imu'):
        actions.append(LogInfo(msg='The real BNO08x is read for the viewer only, on %s. Navigation uses the simulated IMU.'
                               % ROBOT_IMU_TOPIC))
        actions.append(Node(
            package='sentinel_imu', executable='imu_node', name='sentinel_imu', output='screen',
            parameters=[PathJoinSubstitution([FindPackageShare('sentinel_imu'), 'config', 'imu.yaml'])],
            remappings=[('/imu/data', ROBOT_IMU_TOPIC)]))
    if enabled(context, 'mirror'):
        actions.append(LogInfo(msg='Motor mirror on: the real wheels turn once /mirror/arm is called. Keep them off the ground.'))
        actions.append(Node(package='sentinel_sim', executable='mirror_node', name='sentinel_motor_mirror', output='screen',
                            parameters=[parameters, {'port': LaunchConfiguration('base_port')}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim_params_file', default_value=PathJoinSubstitution([
            FindPackageShare('sentinel_sim'), 'config', 'sim.yaml']), description='Simulator, mirror and viewer parameters.'),
        DeclareLaunchArgument('seed', default_value='7', description='Maze and sensor-noise seed.'),
        DeclareLaunchArgument('mirror', default_value='false',
                              description='Mirror the simulated wheel speeds to the real motors through the ESP32.'),
        DeclareLaunchArgument('robot_imu', default_value='true',
                              description='Read the real IMU for the viewer (tilt and vibration). Navigation does not use it.'),
        DeclareLaunchArgument('base_port', default_value=load_ports()['base_port'],
                              description='Serial device of the ESP32 motor controller, by path.'),
        OpaqueFunction(function=layers),
    ])
