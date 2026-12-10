# sentinel_mission

The mission from the proposal: self-check, explore, confirm a gas reading, return home along
the breadcrumb trail, and log everything locally.

```sh
ros2 launch sentinel_bringup robot.launch.py navigation:=true navigation_autostart:=true exploration:=true mission:=true
ros2 service call /base/arm std_srvs/srv/Trigger       # you arm the base, the mission never does
ros2 service call /mission/start std_srvs/srv/Trigger
```

| State | What happens | Leaves when |
|---|---|---|
| IDLE | holds still | `/mission/start` |
| SELF_CHECK | checks base, battery, LiDAR, IMU, odometry, pose, Nav2, sensor mounts | all pass (to EXPLORE), or 10 s (back to IDLE with the failed checks in `/mission/status`) |
| EXPLORE | lets `explore_lite` drive; drops a breadcrumb every 0.25 m | gas at or above the threshold (CONFIRM), or a reason to go home (RETURN) |
| CONFIRM | holds still and keeps reading the gas sensor for 5 s | reading stays high (record it, RETURN) or drops (EXPLORE) |
| RETURN | drives back through the breadcrumbs in reverse, 12 at a time | home reached (DONE) |
| DONE | holds still, map saved | `/mission/reset` |
| FAULT | holds still, map saved | `/mission/reset`, or `/mission/return_home` when driving is safe again |

Reasons to go home: tether estimate at 9 m or unknown, battery below 10.5 V or unknown, gas
reading lost, nothing left to explore, trail full, or `/mission/return_home`. A fault is
anything that makes driving unsafe: base not ready, disarmed or faulted, stale LiDAR, IMU,
odometry or pose, Nav2 not active. `/mission/abort` stops at once.

While the mission node runs and is not in EXPLORE or RETURN it cancels every Nav2 goal once a
second, including goals you send by hand. For manual goals (a first test drive), launch
without `mission:=true`.

The explorer is told to resume once, when EXPLORE begins, and again only if it reports itself
paused. Repeating the resume message every second would switch off its own check for goals
it cannot reach.

Services (`std_srvs/Trigger`): `/mission/start`, `abort`, `reset`, `return_home`, `save_map`,
`manual_log_start`, `manual_log_stop`. Status: `/mission/status`. Trail: `/mission/trail`.

## The log

Each mission writes a folder `~/sentinel-sessions/<UTC time>/`:

| File | Content |
|---|---|
| `session.sqlite3` | tables `readings`, `detections`, `events` |
| `readings.csv` | `timestamp_utc, x_m, y_m, gas_ppm, tether_status, tether_out_estimate_m, battery_mv, mission_state`, one row a second |
| `detections.csv` | confirmed gas detections: time, place, peak ppm, number of readings |
| `map.pgm`, `map.yaml` | the map, saved through SLAM Toolbox when the mission ends |

`gas_ppm` is empty and `tether_status` is `not_installed` while those parts are missing. Nothing
is filled in. `manual_log_start` / `manual_log_stop` write the same rows (state `manual`) while
no mission runs, for mapping by hand.

## How it is built

- `mission_core.py`: every decision, no ROS. Its 13 laws are in [LAWS.md](LAWS.md), the checks
  and their limits in [VERIFICATION.md](VERIFICATION.md). Run them: `sh verification/run.sh`.
- `mission_node.py`: fills in the core's inputs from topics and carries out its outputs.
- `session_log.py`: SQLite and CSV with the Python standard library.
- `config/mission.yaml`: every limit.

**No mission has run on the robot.** On 2026-12-03 the node was run at rest: the self-check
refused to start (as it must), and a manual log wrote real rows and a map.
