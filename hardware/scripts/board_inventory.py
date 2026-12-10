"""Read device inventory without opening serial ports or touching GPIO."""

import argparse
import glob
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--require-no-simulation", action="store_true")
args = parser.parse_args()


def read(path):
    try:
        return Path(path).read_text().strip().strip("\0")
    except OSError:
        return None


os_info = {}
for line in (read("/etc/os-release") or "").splitlines():
    key, _, value = line.partition("=")
    os_info[key] = value.strip('"')

usb = []
for device in sorted(Path("/sys/bus/usb/devices").glob("*")):
    vendor = read(device / "idVendor")
    product = read(device / "idProduct")
    if vendor and product:
        usb.append({"id": f"{vendor}:{product}", "product": read(device / "product")})

packages = subprocess.run(
    ["dpkg-query", "-W", "-f=${binary:Package}\t${Version}\t${db:Status-Abbrev}\n"],
    check=True, text=True, capture_output=True,
).stdout.splitlines()
installed = {}
simulation = []
visualization = []
for row in packages:
    name, version, status = row.split("\t")
    if not status.startswith("ii"):
        continue
    if name.startswith(("ros-", "python3-colcon", "python3-rosdep")) or name in {
        "git", "rsync", "cmake", "build-essential", "python3", "ros2-apt-source"
    }:
        installed[name] = version
    if name.startswith("ros-") and "-rviz" in name:
        visualization.append(name)
    if name.startswith(("gazebo", "libgazebo", "gz-", "libgz-", "ignition-", "libignition-")) or (
        name.startswith("ros-") and any(part in name for part in (
            "-ros-gz", "-gz-ros2", "-gazebo", "-gz-sim", "-gz-sensors",
            "-gz-rendering", "-gz-physics", "-gz-gui", "-gz-transport", "-gz-msgs",
        ))
    ):
        simulation.append(name)

root = Path("/home/orangepi/sentinel-scout-hardware")
usage = shutil.disk_usage("/")
print(json.dumps({
    "hostname": platform.node(),
    "os": os_info.get("PRETTY_NAME"),
    "os_version": os_info.get("VERSION_ID"),
    "architecture": platform.machine(),
    "device_tree_model": read("/proc/device-tree/model"),
    "free_disk_gib": round(usage.free / 1024**3, 2),
    "serial_by_id": sorted(glob.glob("/dev/serial/by-id/*")),
    "serial_devices": sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")),
    "usb": usb,
    "tools": {name: shutil.which(name) for name in ("git", "rsync", "cmake", "colcon", "rosdep")},
    "ros_distros": sorted(glob.glob("/opt/ros/*")),
    "managed_revision": os.path.basename(os.path.realpath(root / "current")) if (root / "current").exists() else None,
    "built_revision": read(root / "BUILT_REVISION"),
    "simulation_packages": simulation,
    "visualization_packages": visualization,
    "installed_ros_package_count": sum(name.startswith("ros-") for name in installed),
    "development_packages": {name: version for name, version in installed.items() if not name.startswith("ros-")},
}, indent=2))
if args.require_no_simulation and simulation:
    print("Unexpected simulation packages installed.", file=sys.stderr)
    sys.exit(1)
