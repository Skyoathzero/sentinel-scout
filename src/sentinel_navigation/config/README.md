# Navigation parameters

| File | For | Based on |
|---|---|---|
| `slam.yaml` | SLAM Toolbox, online asynchronous mapping | the defaults of the SLAM Toolbox build on the Pi |
| `nav2.yaml` | Nav2 controller (DWB), planner (NavFn), behaviours, behaviour tree navigator, both costmaps | the Nav2 1.5.1 reference parameters |
| `explore.yaml` | `explore_lite` frontier exploration | the defaults of the explorer build on the Pi |

Values set for this robot:

- **Frames:** `map`, `odom`, `base_link`; scans on `/scan`; fused odometry on `/odometry/filtered`.
- **Footprint:** 220 × 200 mm rectangle (wheels included, 10 mm margin), inflation 0.30 m.
- **Speed:** 0.15 m/s and 1.0 rad/s at most, 0.5 m/s² and 2.0 rad/s². 0.15 m/s is the limit the
  base driver enforces while `base.yaml` still has unmeasured values; raise both together.
- **LiDAR:** RPLIDAR A1, 0.15 m to 12 m. Obstacles are marked up to 2.5 m.
- **Map:** 5 cm cells.
- **Controller rate:** 10 Hz. The base driver stops if no command arrives for 0.5 s.
- **Explorer:** searches the SLAM map (`/map`), not the inflated global costmap.
- **Navigators:** `navigate_to_pose` (exploration goals) and `navigate_through_poses` (the way
  home along the breadcrumb trail), each with its stock replanning-and-recovery tree.

None of these has been tuned on a moving robot. Every launcher uses wall time. Nav2 is not
activated unless asked (`nav2_autostart:=true`), and nothing here arms the base.

Another file can be passed with `slam_params_file:=`, `nav2_params_file:=` or
`explorer_params_file:=` and an absolute path. The argument names differ on purpose: launch
arguments are shared between included launch files, and when mapping and navigation both
used `params_file`, Nav2 was handed the SLAM file and ran on its defaults (found on the
robot on 2026-12-03).
