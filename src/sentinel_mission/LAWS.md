# Laws for the Sentinel Scout mission (Explore, Confirm, Return)

Written on 2026-12-03, before the code. Each law is a property of
`sentinel_mission/mission_core.py`, the hardware-free core that decides what the mission does.
The ROS node around it only fills in its inputs and carries out its outputs. An accepted law is
never weakened to make a check pass; if a check fails, the code changes.

## Words

- **Step:** one call of `tick(inputs)` or `command(name, inputs)`. Each returns the outputs
  that hold until the next step.
- **States:** IDLE, SELF_CHECK, EXPLORE, CONFIRM, RETURN, DONE, FAULT.
- **Inputs of a step:** the time; whether the base is ready, armed, faulted; the battery
  reading (or none); whether scans, the IMU and odometry are fresh; the pose on the map (or
  none); whether Nav2 is active; whether the sensor mounts are confirmed; whether a gas sensor
  is installed and its reading in ppm (or none); whether a tether is installed and the estimate
  of the length paid out (or none); whether the explorer reports that nothing is left to
  explore; the result of the route that was last handed out (or none).
- **Outputs of a step:** `explore` (let the explorer run), `hold` (cancel every navigation
  goal), `route` (trail points to drive through, or none), `row` (one log row, or none),
  `detection` (one confirmed gas detection, or none), `save_map`.
- **Drive-safety inputs:** base ready, base armed, no base fault, scans fresh, IMU fresh,
  odometry fresh, pose known, Nav2 active.
- **Trail:** the list of poses the core has recorded. Its first point is home.

## Laws

| # | Law |
|---|-----|
| M1 | **Starts idle.** A new core is in IDLE with an empty trail. IDLE is left only by the command `start`, and only to SELF_CHECK. |
| M2 | **The self-check gates exploring.** SELF_CHECK is left to EXPLORE only at a tick whose inputs pass every check: all drive-safety inputs, the battery reading present and inside `[BATTERY_MIN_MV, BATTERY_MAX_MV]`, and the sensor mounts confirmed. If that has not happened `SELF_CHECK_TIMEOUT_MS` after `start`, the state is IDLE and the failed checks are listed. EXPLORE is entered only from SELF_CHECK (this way) or from CONFIRM (M6). |
| M3 | **The explorer runs only while exploring.** After every step, `explore` is true exactly when the state is EXPLORE. |
| M4 | **Hold everywhere else.** After every step, `hold` is true exactly when the state is IDLE, SELF_CHECK, CONFIRM, DONE or FAULT, and a `route` is given exactly when the state is RETURN. |
| M5 | **Gas is never invented.** CONFIRM is entered only at a tick whose inputs say a gas sensor is installed and give a reading at or above `GAS_THRESHOLD_PPM`. Every `row` carries exactly the gas reading of its tick, and none if no sensor is installed. If no input ever says a gas sensor is installed, the core never enters CONFIRM and never outputs a `detection`. |
| M6 | **Confirm before recording.** A `detection` is output only at a tick in CONFIRM, after at least `CONFIRM_DWELL_MS` in CONFIRM and at least `CONFIRM_MIN_SAMPLES` readings (the one that started CONFIRM and one per tick since), every one of them at or above the threshold. Its peak is the largest of those readings, its sample count is their number, and its place is the pose at which CONFIRM was entered. A tick in CONFIRM whose reading is missing or below the threshold outputs no detection and ends CONFIRM: the state is EXPLORE, or RETURN where M8 applies. After a `detection` the state is RETURN. |
| M7 | **The way home is the way out.** (a) The trail changes only by gaining the pose of a tick that began in EXPLORE or entered it from SELF_CHECK, and only if it is the first point or at least `CRUMB_SPACING_M` from the last one; `reset` empties it. It is empty in IDLE and SELF_CHECK and never holds more than `MAX_CRUMBS` points. (b) Every `route` is a run of trail points with consecutive, falling indices, at most `ROUTE_CHUNK` long, starting at the core's present return index. (c) The return index never rises during a RETURN. The first route of a RETURN starts at the last trail point, or, when a RETURN that a fault interrupted is resumed, at the index that RETURN had reached. (d) DONE is entered only at a tick that reports the present route as reached, and only if that route ended at trail point 0. |
| M8 | **Reasons to go home always win.** At a tick in EXPLORE or CONFIRM whose drive-safety inputs all pass, the state after the tick is RETURN if any of these holds: a tether is installed and its estimate is missing or at least `TETHER_RETURN_M`; the battery reading is missing or below `BATTERY_RETURN_MV`; a gas sensor is installed and its reading is missing; the explorer reports nothing left to explore; the trail is full. The command `return_home` in EXPLORE or CONFIRM also gives RETURN. |
| M9 | **A fault stops the mission and it stays stopped.** At a tick in EXPLORE, CONFIRM or RETURN where a drive-safety input fails, the state after the tick is FAULT. FAULT is left only by the command `reset` (to IDLE) or by `return_home` given with all drive-safety inputs passing and a trail that is not empty (to RETURN, trail kept). |
| M10 | **Abort.** The command `abort` in SELF_CHECK, EXPLORE, CONFIRM or RETURN gives FAULT. In IDLE, DONE and FAULT it changes nothing. |
| M11 | **The way home ends.** In RETURN, a result for a route other than the present one changes nothing. `failed` more than `ROUTE_RETRIES` times in a row gives FAULT. DONE is left only by `reset`. The step that enters DONE, and the step that enters FAULT from EXPLORE, CONFIRM or RETURN, asks for the map to be saved; no other step does. |
| M12 | **The log tells what was measured.** A `row` is output only in EXPLORE, CONFIRM and RETURN, at most once per `LOG_PERIOD_MS`. Its time, pose, battery, gas reading and tether estimate are the inputs of its tick; the tether status is `not_installed`, `unknown`, `ok` or `limit` as those inputs say. Nothing is filled in. |
| M13 | **The mission cannot arm the base.** The outputs contain nothing that arms. The node's source names neither the arm service nor the base command topic. |

## How each law is checked

`verification/check_laws.py` drives the real core through every sequence of events up to a
fixed length from a fixed alphabet, from several starting situations, and through long random
sequences. After every step it checks M1 to M12 against records it keeps for itself (its own
copy of the trail, its own confirm timer, its own retry count). M13 is checked by reading the
node's source. `verification/mutants.py` then plants bugs in the core and in the node, and
each must be rejected by the law it targets. Results, limits and what is not covered are in
`VERIFICATION.md`.
