from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from sentinel_bringup.ports import load_ports
from sentinel_description.mounts import load_mounts, mounts_block_autonomous_driving, unconfirmed_mounts

LAYERS = (
    ('lidar', 'true', 'Start the RPLIDAR driver (the LiDAR spins).'),
    ('slam', 'true', 'Start SLAM Toolbox mapping. Needs the LiDAR.'),
    ('navigation', 'false', 'Start the Nav2 servers, left unconfigured unless navigation_autostart is true.'),
    ('navigation_autostart', 'false', 'Activate Nav2 at start. An active Nav2 can command motion once the base is armed.'),
    ('tether_planner', 'false', 'Plan with the tether-aware planner instead of plain NavFn.'),
    ('exploration', 'false', 'Start the frontier explorer. It sends goals as soon as Nav2 is active.'),
    ('mission', 'false', 'Start the mission, gas and tether nodes. The mission holds the explorer paused until it explores.'),
)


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
    use = {name: enabled(context, name) for name, _, _ in LAYERS}
    mounts = load_mounts()
    if (use['navigation_autostart'] or use['exploration']) and mounts_block_autonomous_driving(mounts):
        raise RuntimeError(
            'Refusing to activate navigation: ' + '; '.join(unconfirmed_mounts(mounts)) + ' not confirmed on the '
            'robot. Confirm them in sentinel_description/config/mounts.yaml (base-day runbook, steps 10 and 11).')
    if use['slam'] and not use['lidar']:
        raise RuntimeError('slam:=true needs lidar:=true')
    if use['exploration'] and not use['navigation']:
        raise RuntimeError('exploration:=true needs navigation:=true')
    if use['exploration'] and not use['mission']:
        raise RuntimeError('exploration:=true needs mission:=true: without the mission the explorer starts driving by itself')

    actions = [
        LogInfo(msg='Sentinel Scout: the base stays disarmed until /base/arm is called. Nothing here arms it.'),
        include('sentinel_description', 'description.launch.py'),
        include('sentinel_control', 'control.launch.py', {'base_port': LaunchConfiguration('base_port')}),
        include('sentinel_imu', 'imu.launch.py'),
        include('sentinel_localization', 'localization.launch.py'),
    ]
    if use['lidar']:
        actions.append(include('sentinel_bringup', 'lidar.launch.py', {'lidar_port': LaunchConfiguration('lidar_port')}))
    if use['slam']:
        actions.append(include('sentinel_navigation', 'mapping.launch.py'))
    if use['navigation']:
        actions.append(include('sentinel_navigation', 'navigation.launch.py', {
            'nav2_autostart': 'true' if use['navigation_autostart'] else 'false',
            'tether_planner': 'true' if use['tether_planner'] else 'false'}))
    if use['exploration']:
        actions.append(include('sentinel_navigation', 'exploration.launch.py'))
    if use['mission']:
        actions.append(include('sentinel_gas', 'gas.launch.py'))
        actions.append(include('sentinel_tether', 'tether.launch.py'))
        actions.append(include('sentinel_mission', 'mission.launch.py'))
    return actions


def generate_launch_description():
    ports = load_ports()
    return LaunchDescription([
        DeclareLaunchArgument('base_port', default_value=ports['base_port'],
                              description='Serial device of the ESP32 motor controller, by path.'),
        DeclareLaunchArgument('lidar_port', default_value=ports['lidar_port'],
                              description='Serial device of the RPLIDAR A1 adapter, by path.'),
        *[DeclareLaunchArgument(name, default_value=default, description=description)
          for name, default, description in LAYERS],
        OpaqueFunction(function=layers),
    ])
