# sentinel_bringup

Launch composition: which parts start together and with which configuration. No drivers or
controllers live here.

```sh
source ~/sentinel-scout-hardware/hardware/scripts/ros-env.sh
ros2 launch sentinel_bringup robot.launch.py
```

| Layer | Switch (default) | Package |
|---|---|---|
| Robot model and fixed sensor frames | always | `sentinel_description` |
| Base driver and serial bridge to the ESP32 | always | `sentinel_control`, `sentinel_serial` |
| IMU | always | `sentinel_imu` |
| Wheel and IMU fusion, `odom -> base_link` | always | `sentinel_localization` (`robot_localization`) |
| LiDAR | `lidar:=true` | `sllidar_ros2` |
| Mapping, `map -> odom` | `slam:=true` | `sentinel_navigation` (SLAM Toolbox) |
| Nav2 servers, started but not activated | `navigation:=false` | `sentinel_navigation` (Nav2) |
| Activate Nav2 at start | `navigation_autostart:=false` | |
| Frontier exploration | `exploration:=false` | `sentinel_navigation` (`explore_lite`) |

Safety rules built into the launch:

- Nothing arms the base. It stays disarmed until someone calls `/base/arm`.
- `navigation_autostart:=true` and `exploration:=true` are refused while the LiDAR direction
  in `sentinel_description/config/mounts.yaml` is not confirmed on the robot.

Checked on the robot on 2026-12-03, at rest and disarmed: see
[the base-day runbook](../../hardware/BASE_DAY.md). Driving has not been tried.

`lidar.launch.py` starts only the LiDAR driver. `bench.launch.py` is the older serial bench
entry point: it starts nothing unless a switch is given.
