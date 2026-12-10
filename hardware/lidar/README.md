# RPLIDAR A1M8

Use the [official SLAMTEC driver](https://github.com/Slamtec/sllidar_ros2),
pinned at `34300099fadfc772965962dec837bf436706188f` in `src/sllidar_ros2`.
The [Lyrical patch](../patches/sllidar-lyrical.patch) only replaces two removed
`ament_target_dependencies` calls with standard CMake target links.
The vendor's sensor code and launch files are unchanged.

An optional [bench correction](#provisional-bench-range-correction) publishes
`/scan_calibrated` without changing the vendor's raw `/scan` topic.

## Prepare source on the Mac

From the repository root:

```sh
git submodule update --init src/sllidar_ros2
lidar_source=$(mktemp -d)
git -C src/sllidar_ros2 archive HEAD | tar -xf - -C "$lidar_source"
git -C "$lidar_source" apply "$PWD/hardware/patches/sllidar-lyrical.patch"
ssh orangepi4pro 'mkdir -p /home/orangepi/sllidar_ws/src/sllidar_ros2'
rsync -a "$lidar_source/" orangepi4pro:/home/orangepi/sllidar_ws/src/sllidar_ros2/
```

Keep edits on the Mac. The Pi directory is a build copy of this pinned source,
separate from the existing navigation workspace.

## Build on the Pi

```sh
source /opt/ros/lyrical/setup.bash
cd /home/orangepi/sllidar_ws
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --packages-select sllidar_ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=20
```

The existing ROS installation supplies the build dependencies. No additional
driver package, custom launch wrapper or serial-permission change was needed.

## Run the scanner

Place the LiDAR upright with its rotating head clear. Its included adapter
connects to the Pi through a USB-A to micro-USB data cable. In a Pi terminal:

```sh
source /opt/ros/lyrical/setup.bash
source /home/orangepi/sllidar_ws/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch sllidar_ros2 sllidar_a1_launch.py \
  serial_port:=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
```

Ctrl-C stops scanning. Use the same ROS environment in other Pi terminals.
Domain 42 and localhost discovery isolate this bench session. The launch file
selects 115200 baud and the `laser` frame. No robot-base transform is assumed.

## Check and record real scans

```sh
ros2 topic echo /scan sensor_msgs/msg/LaserScan --once --no-arr
ros2 topic hz /scan
ros2 bag record -o a1m8-scan --topics /scan
```

Stop recording with Ctrl-C. `ros2 bag info a1m8-scan` reports its contents.
For playback without mixing live data, use another terminal with
`ROS_DOMAIN_ID=43`, run `ros2 bag play a1m8-scan`, and inspect `/scan` in that
same domain. Keep recordings on the Mac rather than committing room scans.

For the live scan display, follow [the working headless RViz setup](../DESKTOP.md).
The Pi has standard RViz and Xvfb installed. The [scan configuration](scan.rviz)
keeps the vendor's `/scan` and `laser` settings, with a top-down camera.
This shows scans; it does not build a SLAM map.

See [the measured bench results](../../docs/validation/rplidar-a1m8-2026-09-17.md)
and [desktop access](../DESKTOP.md).

## Provisional bench range correction

The 2026-09-22 [bench profile](bench-calibration.yaml) subtracts 10.69 mm from
valid ranges using [range_offset.py](range_offset.py). It was fitted from
30 cm and 51 cm tape references, then checked on an independent 20 cm capture
without refitting. Corrected fitted-surface distances were 30.313, 50.686 and
19.728 cm respectively. Tape uncertainty and wider-range performance remain
unverified; this is a software correction for this bench unit, not factory
calibration or a manufacturer accuracy certification. See the
[evidence](../../docs/validation/rplidar-a1m8-2026-09-22.md#independent-20-cm-check-and-software-correction).

From the Mac repository root:

```sh
rsync -a hardware/lidar/range_offset.py hardware/lidar/bench-calibration.yaml \
  orangepi4pro:/home/orangepi/sllidar_ws/calibration/
```

In a Pi terminal, with the raw scanner already running:

```sh
systemd-run --user --unit=sentinel-lidar-calibration --collect \
  --setenv=ROS_DOMAIN_ID=42 --setenv=ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  /bin/bash -c 'source /opt/ros/lyrical/setup.bash && exec python3 /home/orangepi/sllidar_ws/calibration/range_offset.py --ros-args --params-file /home/orangepi/sllidar_ws/calibration/bench-calibration.yaml'
```

The service is transient and not enabled at boot. Without the explicit profile,
the node defaults to zero offset. The offset is read-only while running;
restart the service after changing its profile. The node preserves scan
metadata and existing invalid returns. Corrected returns outside the input's
advertised range limits become infinity. Source scans remain available at
`/scan`; consumers must explicitly choose `/scan_calibrated` to use correction.

The live viewer was switched to `/scan_calibrated` on 2026-09-22. To reproduce
that view, set the RViz LaserScan Topic to `/scan_calibrated`, or replace
`Value: /scan` with `Value: /scan_calibrated` in the copied Pi `scan.rviz` before
starting the viewer. The canonical `scan.rviz` in this repository remains raw.
To undo the correction, use `/scan` in RViz and stop the optional service:

```sh
systemctl --user stop sentinel-lidar-calibration
```
