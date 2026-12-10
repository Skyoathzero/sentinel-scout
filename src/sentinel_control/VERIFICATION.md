# Verification report: base driver core

Date: 2026-12-03 (first report 2026-11-25). Code: `sentinel_control/base_core.py`. Laws: `LAWS.md`.
Run it yourself: `sh verification/run.sh` (about 2 minutes).

## Result

All 8 laws hold in every check, and each of the 39 planted bugs was rejected by the law it
targets (a bug caught under a different law counts as a failure of the run). L1, L3 and L7
were reworded on 2026-12-03 for firmware version 2 and the status poll, and L8 is new; the old
and new wording is in `LAWS.md`.

| Law | Label | Planted bugs the checker rejected |
|---|---|---|
| L1 Nothing moves without an operator arm | reproduced on the real code (bounded) | `ARM` sent with no operator arm; `ARM` repeated until answered; `V` sent whenever the link answers; arm accepted for an unidentified controller; any firmware version accepted; a version 1 controller (no soft start) accepted; `OK ARM` arming with no `ARM` outstanding |
| L2 Any sign of trouble disarms | reproduced on the real code (bounded) | `EVT` ignored; `ERR` not disarming; `ERR` not followed by `STOP`; restart keeping the armed state; reply timeout ignored; operator stop keeping the operator arm; operator stop not sending `STOP` |
| L3 Only six kinds of line are sent | reproduced on the real code (bounded) | speed limit not applied; `BRAKE` sent when there is no fresh command; an open-loop `PWM` line sent in place of the status poll |
| L4 An old command means stand still | reproduced on the real code (bounded) | old command keeps driving; non-number command passed on |
| L5 Speeds follow the drive geometry | reproduced on the real code (bounded) | left and right swapped; sides clamped separately; unmeasured values not lowering the limit |
| L6 Odometry comes only from encoder counts | reproduced on the real code (bounded) | commanded speed moving the pose; first counts moving the pose; restart keeping old starting counts; count jump integrated; turn sign wrong; only front wheels counted |
| L7 One question at a time | reproduced on the real code (bounded) | lines sent while one is outstanding; encoder poll ignoring its period; reply never timing out; status poll sent ahead of a due speed command; status poll ignoring its period |
| L8 A status reply is only a reading | reproduced on the real code (bounded) | status reply moving the pose; status reply marking the core armed; stale reading still offered; restart keeping the old reading; status line with trailing junk accepted; status reply answering whatever line is outstanding |

"Reproduced on the real code" = the checker imports the same `base_core.py` the node uses.
"Bounded" = the laws were checked after every step of:

- every sequence of 4 events from a 40-event alphabet (24 controller lines, valid and
  malformed; 7 velocity commands including not-a-number and far too fast; operator arm and
  stop; a send opportunity; time advances of 20 / 60 / 120 / 350 / 600 / 3000 ms), from
  power-on, from an identified controller, from armed, and from armed with unmeasured values:
  10,240,000 sequences;
- 2,000,040 seeded random events in sequences of 60 from the same four start states.

This is exhaustive checking inside those bounds, not a proof for all runs. Expected outcomes
come from a reference written from the laws, so a mistake shared by the laws and the reference
would not be caught.

## One finding while checking

Two planted bugs survived the first run.

- "`V` lines are sent while still arming" changed nothing: while arming, the `ARM` line is
  always outstanding, so L7 already blocks every other line. It was not a bug. It was replaced
  by "`V` sent whenever the link answers", which is rejected.
- "Unmeasured values do not lower the speed limit" survived because the random sequences rarely
  reached the armed state and the exhaustive ones never used unmeasured values. The checker
  now starts from armed with unmeasured values as well, and starts random sequences from all
  four states. The law and the code were left as they were.

## Open holes (not covered by any law)

1. **It has not been checked against the firmware.** The line grammar was read from
   `hardware/motor-control/sentinel_motor/control_core.h` (firmware version 2) and its README.
   No law ties the two cores together. A host harness that links this core to
   `control_core.h` would close most of this gap; it has not been built (it would be a
   simulator, which needs the owner's go-ahead).
2. **The node and the serial bridge** (`base_driver.py`, `serial_bridge.py`: timers, topics,
   services, the serial port) have no laws.
3. **Replies are matched by kind, not by identity.** The firmware does not number its replies.
   A late `OK` from an earlier `V` is taken as the answer to the current `V`.
4. **`V`, `E` and `S` share one queue.** With one question at a time, a slow controller lowers
   all three rates, and a lost `S` reply disarms like any other lost reply. If a `V` round trip ever took longer than the firmware's 500 ms watchdog the
   firmware would disarm, which the core then reports.
5. **The firmware's own stop is the real safety.** If the Pi or the serial link dies, the core
   can do nothing; the firmware watchdog (500 ms) and the E-stop must stop the motors.
6. **Skid-steer slip is not modelled.** Odometry assumes each side moves as its wheels turn.
   On a real floor a turning skid-steer base slips, so heading from `/odom` alone will be
   wrong; that is what the IMU is for.
7. **Depth.** Bugs that need more than 4 specific events in a row, outside what the random
   runs hit, are not excluded.

8. **The battery and gas numbers are passed on, not judged.** The core does not stop the robot
   on a low battery, and it cannot tell that no gas sensor is plugged into the pin.

## Assumptions left outside the laws

- The caller passes a millisecond clock that never goes backwards, and calls `line_sent()`
  straight after publishing the line from `next_line()`.
- Encoder order is M1 front-left, M2 rear-left, M3 front-right, M4 rear-right, and the firmware
  already makes forward count up on all four.
- Track width 164 mm, wheel circumference 204.2 mm and 937 counts per turn are design guesses
  until `config/base.yaml` says otherwise.
