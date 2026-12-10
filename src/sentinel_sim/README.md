# sentinel_sim

A seeded 2D maze that stands in for the LiDAR, the IMU and the wheel base, so the navigation
stack on the Orange Pi (EKF, SLAM Toolbox, Nav2, explore_lite) explores without the robot moving.

| Node | Does |
|---|---|
| `sim_node` | Carves the maze from the seed, moves a robot with the dimensions in `mounts.yaml` and `base.yaml`, and publishes `/scan`, `/odom` and `/imu/data` as the real drivers do. |
| `mirror_node` | Optional. Sends the simulated left and right wheel speeds to the real motors through the ESP32 as open-loop duty. Wheels off the ground. |
| `viewer_node` | Web console on port 8766: the maze, the robot's own map, costmap, frontiers and plan, the wheel speeds, the serial link and the real IMU. It switches between autonomous and W A S D driving, arms the motors, sets the wheel speed factor and builds a new maze. |

Run it from the Mac with `hardware/sim/maze_demo.sh`.

The mirror sets the firmware gains to `K 0 0 1000` (feed-forward only) so that `V <l> <r>` is a
duty out of 1023 with the firmware's own ramp, watchdog and soft start, and
it refuses to arm unless the controller reads those gains back. Duty never exceeds `max_duty`
(512 of 1023, the hard ceiling is 563 = 55 %). It starts disarmed and never re-arms by itself.
The real wheels turn `speed_gain` times faster than the simulated ones (1 to 3, default 2).

Duty for a wheel speed comes from a bench run on 2026-12-11 (all four wheels in the air, 8 to
50 % power): speed = 9.5 mm/s per percent minus 21 mm/s, so duty = 23 + 1.08 x mm/s.

The page is three files in `web/`: `system.css` holds the design tokens and the reusable parts
(pane, button, segmented switch, slider, meter, readout, log, keycap), `viewer.css` the layout
of this page and `viewer.js` the drawing and the controls.
