# sentinel_description

The robot model: `base_link`, the chassis box, four wheels (fixed, for display), the `laser`
frame and the `imu_link` frame. All sizes and mounts come from
[`config/mounts.yaml`](config/mounts.yaml); see [`config/README.md`](config/README.md) for
where each number comes from and which are confirmed on the robot.

```sh
ros2 launch sentinel_description description.launch.py
```

This starts `robot_state_publisher`, which publishes the fixed transforms
`base_link -> laser` and `base_link -> imu_link`. It opens no hardware. This package does not
own `map -> odom` (SLAM) or `odom -> base_link` (`sentinel_localization`).
