# Laws for the Sentinel Scout motor controller (ESP32)

Written before the code. Each law is a property of `sentinel_motor/control_core.h`, the
hardware-free control core that the ESP32 sketch calls. An accepted law is never weakened to
make a check pass; if a check fails, the code changes.

"Observable point" = the moment after any call to `handle_line()` or `tick()`.

L1–L8 were accepted on 2026-11-12. They are unchanged except that L5 now also names the two
new motion commands (`M`, `BRAKE`) among those rejected while disarmed. L9–L12 were added on
2026-12-03, before firmware version 2 was written, for the soft start the hardware builder
asked for and for the commands the staged bench test needs. L13 was added on 2026-12-03,
after version 2 first ran on the ESP32 and before the code for it was written. It is the one
law about the sketch (`sentinel_motor.ino`) instead of the core, so it is checked on the real
chip, not on the host.

| # | Law |
|---|-----|
| L1 | **Disarmed is safe.** At every observable point, if the mode is DISARMED then STBY is low, all four duties are 0 and both direction outputs are 0. |
| L2 | **Boots disarmed; only `ARM` arms.** After `init()` the mode is DISARMED. The mode leaves DISARMED only in a `handle_line()` call whose line is exactly `ARM`. |
| L3 | **Bounded authority (watchdog).** While armed, `0 < deadline - now <= MAX_RUN_MS` at every observable point. So after any `tick()` at or past the deadline the mode is DISARMED, and no command can keep the motors powered longer than `MAX_RUN_MS` (10 s) without a new command; a `V` command buys only `CMD_TIMEOUT_MS` (500 ms). |
| L4 | **Output bounds.** Always `duty[i] <= PWM_MAX` and `dir in {-1, 0, +1}`. A duty is nonzero only if the mode is VELOCITY or OPEN_LOOP, STBY is high and that wheel's side has a nonzero direction. |
| L5 | **Rejected lines change nothing.** Both entry points first apply the time check `expire(now)` (L3). If `handle_line()` answers `ERR ...`, the whole core state is bit-for-bit the state that `expire(now)` alone produces: a rejected line has no effect beyond the passage of time. Motion commands (`V`, `RUN`, `PWM`, `M`, `BRAKE`) are rejected while DISARMED, and any out-of-range number is rejected, not clamped. Accepted side speeds satisfy `abs(v) <= MAX_SPEED_MM_S`. |
| L6 | **Ramp.** While the mode stays VELOCITY, each side's ramped speed stays within `MAX_SPEED_MM_S` and changes by at most `ACCEL_MM_S2 * dt` per tick. The direction output always equals the sign of the ramped speed, and when it flips the ramped speed is within one ramp step of zero on both sides of the flip. |
| L7 | **Stall / runaway guard.** A wheel never spends more than `STALL_MS` continuously with `duty >= STALL_DUTY` while its measured speed in the commanded direction is below `STALL_MIN_MM_S`: the core disarms first. This also catches a missing or reversed encoder. |
| L8 | **Quadrature decoder.** For all 16 (previous, current) AB pairs, `quad_step` is +1 or -1 for the eight valid single-bit transitions, and 0 for no change or a two-bit jump. A full forward cycle sums to +4, its reverse to -4. |
| L9 | **Soft start: power is applied in steps, never at once.** (a) *Settle.* For `ARM_SETTLE_MS` (250 ms) after the `ARM` that armed the core, all four duties are 0: the drivers are first enabled with no output. A motion command sent in that window is accepted and takes effect when the window ends. (b) *Only a tick raises a duty, and only by a step.* After `handle_line()` no duty is higher than before the call. After `tick()` each duty is at most its previous value plus `DUTY_RISE_PER_S * min(dt, 50 ms)` (plus 1 for rounding), so going from 0 to full duty takes at least 0.5 s and a late tick cannot make up for lost time with a bigger step. A duty may fall by any amount at any time: stopping is never delayed. (c) *Reversal starts from zero.* At an observable point where a side's direction output has changed sign, both duties of that side are 0. |
| L10 | **Encoder phase accounting.** For all 16 (previous, current) AB pairs, `quad_changed` reports phase A as changed exactly when the A bit differs and phase B exactly when the B bit differs. `quad_step` is nonzero exactly when one of the two is reported. So the per-phase edge counters behind `Q` show which phase of which encoder is alive. |
| L11 | **Brake.** The brake output is 1 only in mode BRAKING and is 1 throughout it. While it is 1, STBY is high, all four duties are 0 and both direction outputs are 0. BRAKING is entered only by `BRAKE` while armed, lasts at most `BRAKE_HOLD_MS` (500 ms) and ends disarmed. |
| L12 | **One wheel means one wheel, and never more than was asked.** During an open-loop run started by `M <n> ...`, the duty of every wheel other than `n` is 0. During an open-loop run started by `PWM ...`, the two wheels of a side always have the same duty. In both, no wheel's duty is ever above the asked percentage of full duty (`abs(pct) * PWM_MAX / 100`). |
| L13 | **A stopped loop cannot keep the drivers on.** If the main loop stops running, the watchdog interrupt drives the STBY pad low `LOOP_WATCHDOG_MS` (1 s) later, before the restart begins. The controller then restarts by itself and boots disarmed (L1, L2) with STBY low and all PWM at 0. The whole restart is over within `LOOP_WATCHDOG_MS` + 1.5 s of the moment the loop stopped. |

## What L9 means on the robot

Boot → `ARM` → first motion is three steps, each of them visible in the outputs:

1. **Boot.** STBY low, all four PWM channels at 0, both direction pairs low (L1, L2).
2. **`ARM`.** STBY goes high with all duties still 0, and stays that way for 250 ms (L9a).
3. **Motion.** Duty climbs from 0 at no more than 100 % per 0.5 s (L9b). An open-loop
   `PWM 100 100 ...` therefore reaches full power 0.5 s after the settle window, and a
   `PWM 30 30 ...` reaches 30 % after 0.15 s. In closed loop the speed setpoint ramp (L6) is
   applied on top.

## How each law is checked

`test/test_core.cpp` compiles the same `control_core.h` on the host with the shipped constants
and checks L1–L7, L9, L11 and L12 after every step of (a) every event sequence up to a fixed
depth from a fixed event alphabet and (b) long random event sequences. L8 and L10 are checked
for all 16 cases. L5 is also fuzzed with random byte lines. The settle window, the brake hold
and the single-wheel rule are checked against timers and flags the checker keeps for itself,
not against the core's own bookkeeping. `test/run.sh` then plants bugs (`test/mutants.py`) and
requires the checker to reject each one. Results and remaining holes are in `VERIFICATION.md`.

L13 is checked on the ESP32 itself by `test/loop_hang_check.py`, against a test build
(`SENTINEL_LOOP_HANG_TEST`) that can stop its own loop on command. The test never arms the
controller: a spare pad (GPIO2, the on-board LED) is raised and stands in for STBY, and the
watchdog interrupt clears it with the same register write that clears STBY. Two bugs are
planted on the chip and the check must reject both: the interrupt leaves the pad high, and
the loop is not watched at all.
