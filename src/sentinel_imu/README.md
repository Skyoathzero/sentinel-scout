# sentinel_imu

Reads the GY-BNO080 on the Pi's 40-pin I2C0 bus and publishes `sensor_msgs/msg/Imu` on
`/imu/data` (best-effort sensor QoS), 50 messages a second by default.

```sh
ros2 launch sentinel_imu imu.launch.py
```

| Message field | Source report | Unit |
|---|---|---|
| `orientation` | game rotation vector `0x08` (gyroscope + accelerometer, no magnetometer) | quaternion |
| `angular_velocity` | calibrated gyroscope `0x02` | rad/s |
| `linear_acceleration` | accelerometer `0x01`, gravity included | m/s² |

One message is published per orientation report, carrying the latest turn rate and
acceleration. A turn rate or acceleration older than 200 ms is left at zero with the first
covariance element set to `-1`, the ROS convention for "no estimate".

- `sentinel_imu/bno08x_core.py`: the hardware-free protocol core. Its laws and checks are in
  [hardware/imu/LAWS.md](../../hardware/imu/LAWS.md) and
  [VERIFICATION.md](../../hardware/imu/VERIFICATION.md).
- `sentinel_imu/bno08x_i2c.py`: raw `/dev/i2c-N` access with the standard library. It finds
  the bus by its SoC address and takes an exclusive lock, so a second reader fails at start
  instead of corrupting the stream.
- `sentinel_imu/imu_node.py`: the node.
- `config/imu.yaml`: frame name, rate and covariance diagonals.

## What is not established

- **Covariances are provisional.** Measured at rest on the robot on 2026-12-03 (60 s, 2997
  messages): turn-rate variance 2.6e-6, 2.9e-6 and 6.0e-7 (rad/s)² on X, Y, Z; heading variance
  1.2e-7 rad²; acceleration variance about 1e-3 (m/s²)². `config/imu.yaml` uses 100 times the
  at-rest turn-rate variance, 10 times the at-rest acceleration variance, and for orientation
  (1°)² for roll and pitch and (2.5°)² for heading. Those orientation figures are chosen, not
  measured. Nothing was measured while the robot moved.
- **`imu_link`** is published by `sentinel_description`. The chip lies Z up (gravity reads
  +9.55 m/s² on Z, measured 2026-12-03). Which way its X axis points on the robot is not
  confirmed; the planar filter in `sentinel_localization` does not need it.
- Orientation is relative to the pose at sensor start and drifts in yaw.
- Measured at rest on 2026-11-25 and again on 2026-12-03: 49.9 messages a second, turn rate 0.0, acceleration length
  9.49 m/s² against about 9.8 expected, so the uncalibrated accelerometer reads about 3 % low.
  Nothing was measured while turning.

The bus must be enabled first: `sudo bash hardware/scripts/provision-i2c-imu.sh`.
