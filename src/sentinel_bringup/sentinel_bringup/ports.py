from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml


def load_ports():
    path = Path(get_package_share_directory('sentinel_bringup')) / 'config' / 'ports.yaml'
    with path.open() as stream:
        return yaml.safe_load(stream)
