# Laws for the base driver core

Written before the code. Each law is a property of `sentinel_control/base_core.py`, the
hardware-free core that decides which text lines the Pi sends to the ESP32 motor controller
and how its replies become odometry. The ROS node `base_driver.py` only carries messages for
it. An accepted law is never weakened to make a check pass; if a check fails, the code changes.

The line grammar is the one in
[`hardware/motor-control/README.md`](../../hardware/motor-control/README.md): the core sends
`PING`, `ARM`, `STOP`, `E`, `S` and `V <left> <right>`; it reads `READY sentinel_motor <n> ...`,
`PONG`, `OK ARM`, `OK STOP`, `OK`, `E <m1> <m2> <m3> <m4>`,
`S mode=<m> vbat_mv=<b> mq_mv=<g>`, `EVT ...` and `ERR ...`.

Terms:

- **Operator arm**: a call to `request_arm()` that returns accepted.
- **Armed**: `OK ARM` was received in answer to an `ARM` the core sent, and nothing in L2 has
  happened since.
- **Outstanding line**: the last line sent that expects a reply and has neither been answered
  nor waited for longer than `REPLY_TIMEOUT_MS`.
- **Fresh command**: the latest `set_velocity()` call is younger than `CMD_VEL_TIMEOUT_MS`.

| # | Law |
|---|-----|
| L1 | **Nothing moves without an operator arm.** The core sends `ARM` only after an operator arm, and at most once per operator arm. It sends a `V` line only while armed. An operator arm is accepted only if the controller's banner named `sentinel_motor` version 2, the link is answering, and no stop is waiting to be sent. |
| L2 | **Any sign of trouble disarms.** After an `EVT` line, an `ERR` line, a `READY` banner, a reply timeout or `request_stop()`, the core is disarmed and forgets any operator arm: it sends no `V` and no `ARM` until a new operator arm. After `request_stop()`, an `ERR` line, or a reply timeout while armed or arming, the next line sent is `STOP`. |
| L3 | **Only six kinds of line are sent.** Every line is `PING`, `ARM`, `STOP`, `E`, `S` or `V <left> <right>` with whole numbers no larger in size than the speed limit, which itself never exceeds 600 mm/s. Every line is at most 32 printable ASCII characters. |
| L4 | **An old command means stand still.** A `V` line carries a nonzero speed only for a fresh command. With no fresh command the core keeps sending `V 0 0` while armed, so the robot holds still but stays armed. A command that is not a finite number counts as zero. |
| L5 | **Speeds follow the drive geometry.** For forward speed `v` and turn rate `w`, left = `v − w × track / 2` and right = `v + w × track / 2`. If either exceeds the speed limit, both are scaled by the same factor, so the turn keeps its shape. While any configuration value is still unmeasured, the speed limit is `CALIBRATION_SPEED_MM_S`. |
| L6 | **Odometry comes only from encoder counts.** The pose changes only when an `E` line with four whole numbers arrives, by exactly what the count changes imply for the configured wheel size and track. Sending commands never moves the pose. The first counts after start or after a `READY` banner only set the starting point. If any wheel's count jumps by more than `MAX_COUNT_JUMP`, the sample moves nothing and becomes the new starting point. |
| L7 | **One question at a time.** While a line is outstanding the core sends nothing except `STOP`. `PING` is sent at most once per `PING_PERIOD_MS`, `V` at most once per `V_PERIOD_MS`, `E` at most once per `E_PERIOD_MS` and `S` at most once per `S_PERIOD_MS`. `S` is sent only when neither a `V` nor an `E` is due, so asking for the battery never delays a speed command or an odometry sample. |
| L8 | **A status reply is only a reading.** An `S mode=<m> vbat_mv=<b> mq_mv=<g>` line with three whole numbers answers an outstanding `S` and replaces the stored reading and its time. It changes nothing else: not the pose, the armed state, the operator arm, the link state or a pending stop. Any other line starting with `S` changes nothing at all. The core offers a reading only while it is younger than `STATUS_STALE_MS`, and a `READY` banner discards it, so an old battery or gas value is never passed on as current. |

## Changes to accepted laws

L1–L7 were accepted on 2026-11-26. Changes since, each a change of requirement and not a
weakening to make a check pass:

| Date | Law | Old wording | New wording | Reason |
|---|---|---|---|---|
| 2026-12-03 | L1 | "...the controller's banner named `sentinel_motor` version 1..." | "...version 2..." | Firmware version 2 adds the soft start. A controller without it must not be armed, so version 1 is now refused. |
| 2026-12-03 | L3 | "Only five kinds of line are sent. Every line is `PING`, `ARM`, `STOP`, `E` or `V <left> <right>`..." | "Only six kinds of line are sent. Every line is `PING`, `ARM`, `STOP`, `E`, `S` or `V <left> <right>`..." | The battery voltage and the gas sensor pin are read by the ESP32, and the mission log needs them. `S` is a read-only firmware command. |
| 2026-12-03 | L7 | "...`V` at most once per `V_PERIOD_MS` and `E` at most once per `E_PERIOD_MS`." | adds "...and `S` at most once per `S_PERIOD_MS`. `S` is sent only when neither a `V` nor an `E` is due..." | Same reason as L3; the added clause keeps the new line from delaying the old ones. |
| 2026-12-03 | L8 | (new) | see the table | States what an `S` reply may and may not do. |

## How each law is checked

`verification/check_laws.py` imports the same `base_core.py` the node uses and checks L1–L8
after every step of every event sequence up to a fixed depth from a fixed event alphabet, from
three start states, and of long seeded random event sequences. Expected outcomes come from a
reference written from the laws. `verification/mutants.py` plants bugs and requires the
checker to reject each one. Results and remaining holes are in `VERIFICATION.md`.
