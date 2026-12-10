# Sensor mounts and chassis sizes

`mounts.yaml` is the one place for where things sit on the robot. The URDF reads it, and the
launch files read its `*_confirmed_on_robot` switches.

| Value | Source | Confirmed on the robot |
|---|---|---|
| Chassis plate 200 × 130 mm, wheelbase 137.6 mm, wheel radius 32.5 mm, heights | chassis v2 CAD | no (design values) |
| Track width 164 mm | chassis v2 CAD; the effective skid-steer width is measured on base day | no |
| LiDAR at x = +63.8 mm | chassis v2 CAD | no |
| LiDAR scan plane 45 mm above the deck | estimate; only matters for height filters | no |
| LiDAR yaw 0 | **guess** | no: `yaw_confirmed_on_robot: false` |
| IMU at x = −10.5 mm | chassis v2 CAD (it sits on foam tape) | no |
| IMU Z axis up | measured 2026-12-03: gravity reads +9.55 m/s² on Z at rest | yes |
| IMU yaw 0 | guess; the planar filter does not use it | no |

`base_link` is the point on the floor under the centre of the four wheels, x forward, y left.

While `laser.yaw_confirmed_on_robot` is `false`, `sentinel_bringup` refuses to activate
navigation: a LiDAR that points the wrong way makes the map turn against the robot. To
confirm it, follow step 10 of [the base-day runbook](../../../hardware/BASE_DAY.md), write
the angle into `yaw_rad` and set the switch to `true`.
