# Verification report: mission core

Date: 2026-12-03. Code: `sentinel_mission/mission_core.py`. Laws: `LAWS.md`. Run it yourself:
`sh verification/run.sh` (about 5 minutes on the Mac, Python 3 only).

## Result

All 13 laws hold in every check, and each of the 49 planted bugs was rejected by the law it
targets.

| Law | Label | Planted bugs the law rejected |
|---|---|---|
| M1 Starts idle | reproduced on the real code (bounded) | a new core starts in the self-check; good inputs start the mission without `start` |
| M2 The self-check gates exploring | reproduced on the real code (bounded) | battery range not checked; missing battery reading passes; unconfirmed mounts pass; the self-check never times out |
| M3 The explorer runs only while exploring | reproduced on the real code (bounded) | the explorer keeps running while a reading is confirmed |
| M4 Hold everywhere else | reproduced on the real code (bounded) | goals not cancelled while confirming; a route still handed out after home is reached |
| M5 Gas is never invented | reproduced on the real code (bounded) | a gas number used with no sensor installed; any reading starts a confirmation; the log writes 0 ppm for no reading |
| M6 Confirm before recording | reproduced on the real code (bounded) | no dwell; too few readings; a low reading keeps confirming; last reading reported as peak; detection placed at the wrong pose |
| M7 The way home is the way out | reproduced on the real code (bounded) | breadcrumbs dropped on the way home; one at every tick; every other breadcrumb skipped; return starts at home; a resumed return starts over; done after the first stretch; reset keeps the trail |
| M8 Reasons to go home always win | reproduced on the real code (bounded) | tether limit ignored; tether allowed past the limit; missing tether estimate ignored; low battery ignored; lost gas reading ignored; explorer finishing ignored; full trail ignored; `return_home` refused while confirming |
| M9 A fault stops the mission | reproduced on the real code (bounded) | faults ignored on the way home; a disarmed base tolerated; a fault clears by itself; `return_home` leaves a fault while unsafe; or with no trail |
| M10 Abort | reproduced on the real code (bounded) | abort ignored on the way home; abort turns a finished mission into a fault (rejected by M11, which also covers it) |
| M11 The way home ends | reproduced on the real code (bounded) | unlimited retries; failures counted across reached stretches; a finished mission restarted without reset; map not saved at home; a result for an old route counts (rejected by M7, which also covers it) |
| M12 The log tells what was measured | reproduced on the real code (bounded) | a row at every tick; a tether length logged with no tether; position rounded to whole metres |
| M13 The mission cannot arm the base | reproduced on the real code (source scan of the node) | the node gets a client for the arm service; the node gets a publisher on the base command topic |

"Reproduced on the real code" = the checks import the same `mission_core.py` that the node
runs. "Bounded" = the laws were checked after every step of:

- every sequence of 4 events from a 34-event alphabet (5 commands, 29 kinds of tick: time
  steps of 0.1 s, 0.6 s, 3 s and 6 s, moves, each failed input, gas high / low / missing / with
  no sensor, tether short / at the limit / missing / with no tether, route results), from 6
  starting situations (power-on, exploring, confirming, on the way home with a long trail,
  faulted on the way home, on the way home after two failed tries): 8,018,016 sequences. These
  ran with a trail limit of 6 and routes of 3 points, so that the trail fills and the way home
  takes several stretches;
- 1,000,103 random events (seeds 20261203 and 20261204), half with the shipped limits.

87 s on the Mac. This is exhaustive testing inside those bounds, not a proof for all runs.

## On the robot, at rest (2026-12-03)

Base disarmed, battery off, Nav2 configured but not activated. Evidence:
`docs/validation/session-20261203T124750Z/`.

- `/mission/start` went to SELF_CHECK and after 10 s back to IDLE with: base not armed;
  navigation not active; battery reads 787 mV, allowed 9900 to 12900; sensor mounts not confirmed.
- `/gas/status` and `/tether/status` said `installed=false`. In 6 s no `/gas/ppm` message was
  published while the floating pin reported 215 mV; no tether length was published.
- The node published `/explore/resume false`. Its only service clients were the navigator's
  state and SLAM Toolbox's map saver; its only publishers the explorer switch, its status and
  its trail.
- A manual log wrote 12 rows a second apart (x 0.0, y 0.0, gas empty, tether `not_installed`,
  battery 787 mV) into SQLite and CSV, and the map was saved as `map.pgm` / `map.yaml`.

## Open holes (not covered by any law)

1. **No mission has run.** EXPLORE, CONFIRM, RETURN and DONE have never happened on the robot.
   The "at least 80 % success" and "five sessions" goals of the proposal are not met.
2. **The node is not law-checked**, only scanned for the arm service (M13). Its freshness
   limits, its parsing of `/base/status`, and its handling of Nav2 goals are untested beyond the
   at-rest run above.
3. **What Nav2 and `explore_lite` do with the outputs is outside the laws.** `hold` cancels
   goals through the action cancel services: in a dry run on 2026-12-03 an idle mission node
   cancelled a running `navigate_to_pose` goal within about a second. How far the robot rolls
   in that second has not been measured. The explorer starts driving as soon as Nav2 is active, so
   the mission pauses it once a second; for up to a second after Nav2 activates with an armed
   base, the explorer may send a goal. Start order to avoid this: mission first, arm last.
4. **The way home leans on Nav2 following the breadcrumbs closely.** Routes go through every
   breadcrumb (0.25 m apart), but between two breadcrumbs the planner is free, and nothing
   checks the tether against obstacles.
5. **The mounts gate is in two places only** (`robot.launch.py` and the self-check).
   `navigation.launch.py nav2_autostart:=true` on its own activates Nav2 without it.
6. **Depth.** A bug that needs more than 4 specific events in a row from the six starting
   situations, outside what the random runs hit, is not excluded.
7. **Gas threshold and dwell are placeholders** (1000 ppm, 5 s) until a sensor is fitted.

## Assumptions left outside the laws

- The clock given to the core does not go backwards.
- `/base/status` keeps its `key=value` format (`link`, `drive`, `firmware_identified`, `fault`).
- A pose from SLAM is where the robot is; a jump from a loop closure moves breadcrumbs with it.
- The tether lies where the robot drove.
