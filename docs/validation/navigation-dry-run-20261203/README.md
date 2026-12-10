# Navigation dry run on the robot, 2026-12-03

Purpose: run the whole autonomous chain on the real sensors with no way for the robot to move.
The base was never armed and the battery was off (the sense pin read 0.79 V). Wheels were off
and the robot sat on a book on a desk.

Launch: `ros2 launch sentinel_bringup robot.launch.py navigation:=true`, then Nav2 was
activated through its lifecycle manager (this bypasses the launch gate for the unconfirmed
LiDAR direction on purpose: nothing could drive).

| Check | Result |
|---|---|
| Nav2 servers | controller, planner, behaviours and navigator all active |
| Planner (NavFn) | path to a free cell 1.2 m away: 210 poses, 5.30 m around the clutter |
| `navigate_to_pose` for 45 s | accepted; 436 velocity commands, forward at most 0.150 m/s, turn at most 0.895 rad/s |
| Robot not moving | controller reported "Failed to make progress" 3 times, 3 recoveries ran |
| Lines sent to the ESP32 during the goal | `E` 876, `S` 45, `PING` 4. No `V`, no `ARM` |
| Base state before and after | `drive=disarmed` |
| Explorer on `/map` for 40 s | found a frontier, sent 1 goal, Nav2 followed it: 358 velocity commands, at most 0.150 m/s; lines to the ESP32: `E` 796, `S` 40 |
| The way home: `navigate_through_poses` with 5 poses 0.25 m apart, built as the mission node builds them, for 25 s | accepted ("Begin navigating from current location through 5 poses"); 252 velocity commands, at most 0.136 m/s; lines to the ESP32: `E` 496, `S` 26, `PING` 2 |
| Explorer with a resume message every second (what the mission node did before the fix) | 20 "Exploration resuming" in 25 s: every message restarts the explorer's planning and skips its stuck-goal check. The node now resumes once |
| Mission `hold` (first run, by accident) | a mission node left running in IDLE cancelled the goal within about a second |

Seen and not yet resolved:

- Twice the navigator rejected a new explorer goal ("another navigator is processing").
- One planning failure from the start cell, which sits in inflated cost on this cluttered desk.
- The explorer found no frontier on the inflated global costmap here; it now uses the SLAM map.
- `Planner loop missed its desired rate`, `is_path_valid` timeouts and NavFn `max_cycles`
  warnings in the first run led to the parameter changes in commit "Tune Nav2 for the Pi".
- ROS node CPU on the Pi: IMU node, serial bridge and base driver each use 35 to 55 % of a core.

What this does not show: that the robot drives, that odometry is right, that the map holds
while moving, or that the LiDAR points the way the model says. Raw output is in this folder.
