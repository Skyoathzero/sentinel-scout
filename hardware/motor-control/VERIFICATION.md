# Verification report: motor controller, firmware version 2

Date: 2026-12-03. Code: `sentinel_motor/control_core.h` (L1–L12) and `sentinel_motor.ino` (L13).
Laws: `LAWS.md`. Run it yourself: `sh test/run.sh` on the Mac (about 30 s) for L1–L12, and
`test/loop_hang_check.py` on the computer the ESP32 is plugged into for L13.

Version 2 is on the robot's ESP32 since 2026-12-03 and passed Stage 1 of the staged test there
(`reports/staged-test-20261203T115839Z.md`). No motor has been powered by it yet.

## Result

All 13 laws hold in every check. Each of the 30 bugs planted in the core, and both bugs planted
on the chip for L13, was rejected by the law it targets (a bug caught by a different law counts
as a failure of the run).

| Law | Label | How it was checked | Planted bugs the law rejected |
|---|---|---|---|
| L1 Disarmed is safe | reproduced on the real code (bounded) | invariant after every step | `disarm()` leaves STBY high |
| L2 Boots disarmed, only `ARM` arms | reproduced on the real code (bounded) | invariant after every line + named scenario | a `V` command arms a disarmed core; `BRAKE` accepted while disarmed |
| L3 Bounded authority / watchdog | reproduced on the real code (bounded) | invariant after every step + scenarios (V timeout at 500 ms, ARM grace, RUN end, 32-bit time wrap) | watchdog never fires; `RUN` accepts any duration |
| L4 Output bounds | reproduced on the real code (bounded) | invariant after every step | open loop drives with no direction set; both duty clamps missing |
| L5 Rejected lines change nothing | reproduced on the real code (bounded) | byte comparison of the whole state for every `ERR` reply, incl. 300,000 fuzzed lines | out-of-range speed accepted; rejected `PWM` edits the state; rejected `Q` edits the state |
| L6 Ramp | reproduced on the real code (bounded) | per-tick step bound and sign rule + reversal scenario | ramp limiter bypassed |
| L7 Stall / runaway guard | reproduced on the real code (bounded) | shadow timer after every step + frozen-encoder and reversed-encoder scenarios | stall guard never trips |
| L8 Quadrature decoder | reproduced on the real code (exhaustive: all 16 cases) | full table check | one table entry wrong |
| L9 Soft start | reproduced on the real code (bounded) | the checker's own arm timer and previous-duty record after every step + scenario timing 0 → full duty | no settle window; settle 100 ms instead of 250 ms; open-loop duty jumps (the version 1 behaviour); closed-loop duty not rise-limited; rise twice as fast; a late tick takes a bigger step; a `V` line raises a duty by itself; a reversal keeps driving |
| L10 Encoder phase accounting | reproduced on the real code (exhaustive: all 16 cases) | full table check | phase B edges not reported; the two phases swapped |
| L11 Brake | reproduced on the real code (bounded) | invariant after every step + the checker's own brake timer | brake stays on after disarming; brake holds 10 s; `BRAKE` does not set the output; `BRAKE` leaves a direction set |
| L12 One wheel, never more than asked | reproduced on the real code (bounded) | the checker parses each accepted `M` / `PWM` line itself and compares every duty with it | `M` also drives the partner wheel; `PWM` drives a side unevenly; wrong open-loop scale |
| L13 A stopped loop cannot keep the drivers on | reproduced on the real code (on the ESP32, test build, one run of each case) | `test/loop_hang_check.py` stops the loop on the chip: restart 1.36 s later (limit 2.5 s), reset reason 6 (task watchdog), four boot steps with STBY low and PWM 0, the stand-in pad read low inside the watchdog interrupt | the interrupt leaves the pad high (pad read high, and it was still high after the restart); the loop is not watched (no restart in 4.5 s) |
| Speed loop settles at 300 mm/s within 10 % | **model-only** | one scenario on an invented motor model (first order, 80 ms, 950 mm/s free speed) | — |

"Reproduced on the real code" = the checks ran the same header the ESP32 compiles, built for the
host with the shipped constants. "Bounded" = the laws were checked after every step of:

- every sequence of up to 5 events from a 30-event alphabet (23 command lines, valid and invalid;
  time advances of 20 / 300 / 600 / 5000 ms in 20 ms ticks; encoders normal / frozen / reversed),
  from two start times (normal, and just before the 32-bit millisecond counter wraps):
  48,600,000 sequences;
- 3,000,000 random events including ticks of irregular length (1–150 ms);
- 300,000 random or damaged command lines.

15,618,720,629 individual checks in total. This is exhaustive testing inside those bounds, not a
mathematical proof for all possible runs.

L13 is different: it was checked on the robot's own ESP32 (battery off, never armed) with the
`SENTINEL_LOOP_HANG_TEST` build, which differs from the shipped build only by the lines inside
that flag. Evidence: `reports/loop-hang-20261203T115800Z.json`. A spare pad (GPIO2) stood in for
STBY (GPIO4); both are cleared by one write to the same register. The shipped build was flashed
back afterwards and passed Stage 1 again.

## What the soft start measures out to

From the scenario in the checker, with the shipped constants and 20 ms ticks:

| Moment | Outputs |
|---|---|
| Boot | STBY low, four duties 0, both direction pairs low |
| `ARM` | STBY high, four duties still 0 for 250 ms |
| `PWM 100 100 ...` sent at once | first duty above 0 at the first tick after the settle window; full duty 500 ms after the last zero-duty tick (at most +42 duty counts of 1023 per 20 ms tick) |
| Tick 80 ms late | the step is that of a 50 ms tick, not 80 ms |
| Direction change | both duties of that side are 0 at the flip |

## Findings while checking

- 2026-11-12: the first run reported an L7 violation (620 ms). Cause: the test's shadow timer
  sampled the duty only at ticks. The law and the code were left as they were; the test now
  samples after every line as well.
- 2026-12-03: the soft-start scenario reported "full power already 740 ms after ARM". Cause: the
  scenario counted from `ARM` instead of from the last zero-duty tick. The law and the code were
  left as they were; the scenario now measures zero-to-full and requires 500 ms to 520 ms.

- 2026-12-03, first run on the ESP32: the boot log carried the line
  `E (159) task_wdt: esp_task_wdt_reset(707): task not found` on every boot. Cause: the sketch
  told the task watchdog to stop watching the idle task of core 0, which the ESP32 Arduino core
  watches by default, while that task was still feeding it. The sketch now leaves the idle task
  watched; the line is gone (checked by `loop_hang_check.py`).
- 2026-12-03, L13 planted bug: **output pads keep their level through a watchdog restart.** With
  the interrupt hook not clearing it, the stand-in pad was still high when the restarted firmware
  first looked. Without the hook, STBY would stay high from the moment the loop stops until the
  first line of `setup()` of the next boot (about 1.4 s). With the hook it goes low at 1 s.
- 2026-12-03: the ESP32 boot ROM answers `read_flash` only below 2 MB unless it is told the flash
  size, and the Orange Pi's esptool 4.7 does not tell it for `read_flash`. Writing is not
  affected (`write_flash --flash_size 4MB` sets it).

- 2026-12-03: the board is not wired as the rev 5 schematic says. STBY is on D14, not D4, with
  no E-stop in the wire, so every earlier run enabled a pin that goes nowhere and no driver
  ever left standby. The earlier "all 20 signals agree" check compared the firmware with the
  schematic, not with the board. The pin table now follows the builder's wiring list. L13's
  run on the chip was made with the D4 mask; the statement that clears the pad is unchanged.
- 2026-12-07: the perfboard is replaced by one 4-channel TB6612FNG board and its wiring list puts
  STBY back on D4. The source follows it (`PIN_STBY = 4`), so the mask matches L13's run on the
  chip again. L1 to L12 were rerun on the host (pass, 30 of 30 planted bugs rejected). No law
  changed. The D4 build was flashed the same day (app image sha256 starts `8e3a6e57066a2735`)
  and the Stage 1 checks were repeated by hand: four `BOOT` lines with `stby_pad=0`, `PONG`,
  `in_pads=0000 pwm=0 0 0 0`, and `ERR DISARMED` for `M`, `PWM`, `V` and `BRAKE`. First motor
  motion followed (Motor A only, open loop, 20 to 55 %). L13 was not rerun on this build.

## Open holes (not covered by any law)

1. **The sketch itself** (`sentinel_motor.ino`: interrupts, pin writes, PWM setup, ADC, serial
   line reader, pad readback) has run on the ESP32 only as far as Stage 1 goes: boot, serial,
   STBY low, PWM 0, motion refused while disarmed. It has never driven a motor or counted an
   encoder edge. Stages 2 to 5 of `STAGED_TEST.md` close this.
2. **Laws are about the core's outputs, not the pins.** The sketch writes direction pins and PWM
   duties a few microseconds apart, and the PWM hardware takes a new duty at its next 50 µs
   period. So L9c (reversal from zero) can be late on the pins by one PWM period.
3. **Soft start limits duty, not current.** A wheel that is blocked still draws stall current as
   the duty climbs. Fuses F2 / F3, the stall guard (L7) and the TB6612 thermal cut-off are the backstop.
4. **Releasing the E-stop while armed applies the present duty at once.** The E-stop opens the
   STBY wire and the firmware cannot see it. In closed loop the stall guard disarms about 0.6 s
   after the press. In an open-loop run below 59 % duty the stall guard does not trip, so releasing
   the E-stop before that run ends (at most 5 s) starts the wheels at that duty without a ramp.
   Rule on the bench: after pressing the E-stop, send `STOP` before releasing it.
5. **The stall guard restarts after `STOP` + `ARM`.** A sender that keeps re-arming can keep
   pushing a stalled wheel in 0.6 s bursts.
6. **What L13 does not cover.** For up to 1 s after the loop stops, the outputs stay as they
   were, so a wheel keeps its duty for that second. The check used a stand-in pad and never
   armed, so STBY itself falling at the driver was not observed. It ran once per case. If the
   whole chip locks up with interrupts off, the watchdog interrupt cannot run; the ESP32's
   300 ms interrupt watchdog then restarts the chip and STBY stays high until the next boot's
   first line (about 0.3 s more). That path was not tested.
7. **`I` reports the ESP32 pad, not the driver pin.** `stby_pad` is read at GPIO4, before the
   E-stop button. Only a meter on the TB6612 STBY pin shows what the driver sees.
8. **`Q` and `I` values are produced by the sketch.** The core only formats them (L10 covers the
   edge classification, not the counting in the interrupt).
9. **Depth.** Bugs that need more than 5 specific events in a row, outside what the random runs hit, are not excluded.

## Assumptions left outside the laws

- Encoder counts per turn (937), direction signs, gains and the 950 mm/s free speed are estimates
  until the staged test is done.
- `millis()` is monotonic and `tick()` is called about every 20 ms.
- Float arithmetic on the ESP32 behaves like on the host for the bounds checked here (the laws
  are inequalities with margins, not exact values).
- Wiring matches the rev 5 schematic (checked pin by pin against
  `sentinel-scout-eng.kicad_sch` on 2026-12-03: all 20 signals agree); all 8 encoder lines have
  their 10k pull-ups; R2 pulls STBY low while GPIO4 is not driven.
- TB6612FNG truth table as in the Toshiba datasheet: IN1 = IN2 = low is off (high impedance),
  IN1 = IN2 = high is short brake, STBY low is standby.
