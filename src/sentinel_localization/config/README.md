# Fusion settings

`ekf.yaml` configures one `robot_localization` EKF in planar mode. It fuses:

| Input | Topic | What is used | Why |
|---|---|---|---|
| Wheel odometry | `/odom` (`sentinel_control`) | forward speed, sideways speed (always 0), turn rate | Distance comes from the wheels. The wheel turn rate carries a large variance (0.09 rad²/s², set in `base.yaml`) because a skid-steer base slips when it turns. |
| IMU | `/imu/data` (`sentinel_imu`) | heading relative to its first reading, turn rate | Heading comes from the BNO080, which does not slip. |

Not used: wheel-odometry position and heading (they would be counted twice), IMU roll and
pitch (planar mode), IMU acceleration (uncalibrated, reads about 3 % low).

The filter is the only publisher of `odom -> base_link`; the base driver publishes none. It
publishes the fused estimate on `/odometry/filtered`, which Nav2 reads.

Process noise and the initial covariance are the package defaults. None of this has been
tuned on a moving robot: after base-day step 8 (spin on the spot) compare the heading of
`/odometry/filtered` with the IMU and the wheels and adjust the variances in `base.yaml`
and `imu.yaml`, not here.
