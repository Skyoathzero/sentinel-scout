from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
import yaml


def parameter_file(context, argument):
    path = Path(LaunchConfiguration(argument).perform(context)).expanduser()
    if not path.is_file():
        raise RuntimeError(f'{argument} must name an existing parameter file: {path}')
    with path.open() as stream:
        parameters = yaml.safe_load(stream)
    if not isinstance(parameters, dict) or not parameters:
        raise RuntimeError(f'{argument} must contain a nonempty ROS parameter mapping: {path}')
    return str(path.resolve())


def packaged_config(file_name):
    return str(Path(get_package_share_directory('sentinel_navigation')) / 'config' / file_name)
