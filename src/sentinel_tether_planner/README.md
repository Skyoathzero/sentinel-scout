# sentinel_tether_planner

A Nav2 global planner plugin, `sentinel_tether_planner::TetherAwarePlanner`. It plans with
NavFn and then checks the path against the tether:

- the way home (a path that ends no farther from the tether anchor than it starts) is always allowed;
- a goal farther from the anchor than the tether reaches is refused;
- any other outward path is allowed only while the paid-out estimate
  (`/tether/paid_out_estimate_m`) plus the path length fits in the usable tether length.

A refused plan fails like "no valid path", so the explorer drops that frontier.

**Off by default.** `ros2 launch sentinel_bringup robot.launch.py navigation:=true
tether_planner:=true` selects it; its parameters are in
`sentinel_navigation/config/tether_planner.yaml`, where `tether_installed: false` makes it
pass every NavFn path on unchanged.

Status on 2026-12-03: the rule (`include/sentinel_tether_planner/tether_rule.hpp`) holds its
four laws ([LAWS.md](LAWS.md); `sh verification/run.sh`: 3,000,000 seeded random paths and 7
boundary cases, 8 planted bugs each rejected by its own law; label: reproduced on the real
code, bounded). The plugin compiles on the Pi against Nav2 1.5.1. **It has not been loaded by
the planner server or used to plan anything yet**, and it has no tension cost layer: it only
accepts or refuses NavFn's path.

Needs the build helper `ros-lyrical-nav2-common` on the Pi (installed 2026-12-03).
