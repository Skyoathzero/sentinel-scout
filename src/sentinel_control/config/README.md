# Base driver configuration

`base.yaml` is the one place for numbers measured on the assembled base.

| Value | Now | How it gets measured |
|---|---|---|
| `counts_per_turn` | 937, firmware default | one hand turn of a wheel, read with `E` |
| `wheel_circumference_mm` | 204.2, nominal 65 mm wheel | roll the robot a taped distance, compare with counts |
| `track_width_m` | 0.164, from the CAD | spin on the spot and compare `/odom` with the IMU |
| `measured.wheel_directions` | false | all four wheels count up and turn forward on a forward command |

Each step is in [the base-day runbook](../../../hardware/BASE_DAY.md). Set a `measured`
switch to `true` only after its step passed. `max_speed_m_s` may not exceed 0.6, the
firmware's own limit.
