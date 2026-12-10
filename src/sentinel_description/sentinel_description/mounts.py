from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml


def load_mounts():
    path = Path(get_package_share_directory('sentinel_description')) / 'config' / 'mounts.yaml'
    with path.open() as stream:
        return yaml.safe_load(stream)


def unconfirmed_mounts(mounts):
    unconfirmed = []
    if not mounts['laser']['yaw_confirmed_on_robot']:
        unconfirmed.append('laser yaw (which way the LiDAR points on the robot)')
    if not mounts['imu']['z_axis_up_confirmed_on_robot']:
        unconfirmed.append('IMU Z axis up')
    if not mounts['imu']['yaw_confirmed_on_robot']:
        unconfirmed.append('IMU yaw (not used by the planar filter)')
    return unconfirmed


def mounts_block_autonomous_driving(mounts):
    return not mounts['laser']['yaw_confirmed_on_robot'] or not mounts['imu']['z_axis_up_confirmed_on_robot']
