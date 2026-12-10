# sentinel_localization

Fuses wheel odometry and the IMU with `robot_localization` and publishes
`odom -> base_link` and `/odometry/filtered`.

```sh
ros2 launch sentinel_localization localization.launch.py
```

Needs `/odom` from `sentinel_control` and `/imu/data` from `sentinel_imu`; the `imu_link`
frame comes from `sentinel_description`. Settings and their reasons are in
[`config/README.md`](config/README.md). `map -> odom` belongs to SLAM
(`sentinel_navigation`).

Dependency: `robot_localization` (`ros-lyrical-robot-localization`), the standard ROS 2
state estimator, used instead of writing a filter.

Checked on the robot at rest only (2026-12-03). Not checked while driving.
