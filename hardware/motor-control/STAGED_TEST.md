# Staged bench test for the motor controller

Five stages, in order. Do not start a stage until the one before it passes. Each stage can be
run two ways: with `staged_test.py`, which sends the commands, checks the answers and writes a
report, or by hand in a serial monitor with the commands listed under each stage.

Needs firmware `sentinel_motor` version 2 on the ESP32 (see `README.md` to flash it).

## Before you start

- Robot on a stand, so that all four wheels or bare hubs turn freely and nothing can catch.
- A hand on the battery rocker switch: this board has no E-stop, the switch is the only
  physical stop. Battery charged (11.1 V to 12.6 V, by meter: the board has no battery sense).
- A multimeter, a strip of tape for a mark on each wheel or hub, and a thermometer or a finger
  for the two TB6612 drivers. A tachometer or a phone with slow-motion video helps in Stage 4.
- Nothing else talking to the ESP32: stop the ROS base driver first.

**Stop at once** (rocker switch off, then `STOP`) if you smell or see anything burning, a
driver is too hot to keep a finger on, a wheel is blocked, the battery reads below 9.9 V, or the
ESP32 restarts by itself (new `BOOT` lines appear).

**After switching the battery off, send `STOP` before switching it back on.** The firmware
cannot see the switch, so a run that is still active would continue when the power returns.

## Run it with the script

The script needs only Python 3 on the computer the ESP32 is plugged into (the Orange Pi or a laptop).

```sh
python3 staged_test.py --port /dev/ttyUSB0 --stages 1
python3 staged_test.py --port /dev/ttyUSB0 --stages 2
python3 staged_test.py --port /dev/ttyUSB0 --stages 3,4
python3 staged_test.py --port /dev/ttyUSB0 --stages 5
python3 staged_test.py --port /dev/ttyUSB0 --stages all
```

- Find the port with `ls -l /dev/serial/by-path/` on the Orange Pi or `ls /dev/cu.*` on a Mac.
  The ESP32 and the LiDAR adapter are both CP2102 chips with the same serial number, so the
  script resets the board and refuses any port that does not answer
  `READY sentinel_motor 2 (disarmed)`.
- Every run begins with Stage 1 (without the meter step unless Stage 1 was asked for), so a
  motor is never powered on a controller that did not boot clean.
- Each powered stage first asks you to type `YES` and checks the battery reading.
- **Pressing Enter while a motor runs stops it at once.** Ctrl-C does the same.
- What the script will not do: more than 50 % duty (the firmware stall guard starts at 59 %), a
  run longer than 5 s, closed-loop commands, or a motor run that is not timed by the firmware.
  If the script, the SSH session or the Wi-Fi dies, the run in progress ends by itself within 5 s.
- The report goes to `staged-test-reports/staged-test-<UTC time>.md` with the full serial
  transcript in the `.json` next to it. Copy both into `hardware/motor-control/reports/` on the
  Mac and commit them: that is the evidence for the checklist.

Options: `--duty 25` (the low PWM used), `--max-duty 45` (how far it steps up if a wheel does not
start), `--rpm-duties 20,30,40`, `--combined-runs 4`, `--skip-meter`, and the battery and
temperature limits (`--help` lists them).

## Stage 1: boot validation

No motor power needed. USB is enough; the battery may be off.

| Check | By hand | Pass |
|---|---|---|
| ESP32 boots | Press EN (or open the serial monitor at 115200 baud, line ending Newline) | Four `BOOT` lines, then `READY sentinel_motor 2 (disarmed)` |
| Serial monitor works | `PING` | `PONG` |
| STBY remains low | Read the `BOOT` lines, then `I` | `stby_pad=0` in every `BOOT` line and in `I` |
| All PWM channels start at zero | Read the `BOOT` lines, then `I` | `pwm=0 0 0 0` and `in_pads=0000` in each |
| Nothing moves without `ARM` | `V 100 100`, `PWM 20 20 500`, `M 1 20 500`, `BRAKE` | `ERR DISARMED` for each |
| STBY low at the driver | Multimeter between a TB6612 STBY pin and GND, press EN three times | Never above 0.8 V (the TB6612 logic-low limit) |

If `stby_pad=1` shows at boot, or the meter shows STBY high: stop. Do not connect the battery.
Check the wire from D4 to the STBY pin of the driver board.

## Stage 2: driver validation

One motor at a time at low PWM. `M <n> <percent> <ms>` drives only wheel n: 1 front left,
2 rear left, 3 front right, 4 rear right. After `ARM` the drivers are enabled with zero output for
0.25 s and the duty then climbs at no more than 100 % per 0.5 s.

For each n from 1 to 4:

| Check | By hand | Pass |
|---|---|---|
| Forward at low PWM | `ARM`, `M n 25 1200` | Only wheel n turns, forward, about 1 s, then `EVT DONE` |
| Reverse at low PWM | `ARM`, `M n -25 1200` | Only wheel n turns, backward |
| Only its channel is driven | `I` in the middle of a run | `stby_pad=1`, one direction pad of that side high, PWM above 0 only for wheel n |
| Stop (coast) | `ARM`, `M n 35 5000`, then `STOP` while it turns, then `I` | Wheel runs out freely; `stby_pad=0`, `pwm=0 0 0 0` |
| Brake | `ARM`, `M n 35 5000`, then `BRAKE`, then `I` at once | Wheel stops sharper; `brake=1 in_pads=1111 pwm=0 0 0 0`; then `EVT DONE` and `stby_pad=0` |

If a wheel does not start at 25 %, go up in steps of 5 to at most 45. The script does this by
itself and records the lowest duty that turned the wheel. It measures the stop and brake
distances in encoder counts, three times each.

| What you see | Fix |
|---|---|
| Wheel does not turn at all | Motor plug, then the driver: its inputs and its output with a meter (see "Is the signal getting through?" in `README.md`) |
| Wheel turns the wrong way, its partner on the same side is right | Swap M+ and M− of that motor |
| Both wheels of a side turn the wrong way | Flip that side in `SIDE_FWD_IN1_HIGH` in `sentinel_motor.ino` |
| A different wheel turns | The PWM wires of two motors are swapped (see the pin table in `README.md`) |

## Stage 3: encoder validation

Each motor is rotated on its own. `E` gives the four counts (forward counts up). `Q n` shows what
encoder n saw: edges on phase A, edges on phase B, invalid double steps, and the present levels.

For each n from 1 to 4:

| Check | By hand | Pass |
|---|---|---|
| Counts increase | `Z`, `ARM`, `M n 25 1500`, wait for `EVT DONE`, `E` | Number n is well above 0; the other three stay within 20 |
| Phase A and phase B | `Q n` | `a` and `b` both above 30 and within 2 % of each other |
| A and B are in quadrature | Compare `E` with `Q n` | Count = `a` + `b` within 2 %, `bad=0` |
| Direction detection | `Z`, `ARM`, `M n -25 1500`, `E` | Number n is negative |
| All four channels | Repeat for 1 to 4 | All of the above for every wheel |

Without motor power (battery off) the same check works by hand: `Z`, turn the wheel forward about
one turn, `E`, `Q n`.

| What you see | Cause |
|---|---|
| `a` counts, `b` stays 0 (or the other way round), count stays near 0 | That phase is dead: its wire or its 10k pull-up |
| `a` and `b` both 0 | Encoder has no power (3V3, GND), or the motor did not turn |
| Count has the wrong sign but the wheel turned the right way | Flip `ENC_SIGN` for that wheel in `sentinel_motor.ino` |
| `bad` keeps growing | A and B are shorted together, or heavy electrical noise on the encoder wires |
| Another wheel's count moves | Two encoder plugs are swapped |

## Stage 4: RPM validation

Put a tape mark on each wheel or hub and a fixed pointer next to it.

**Counts per output-shaft turn.** `Z`, `ARM`, `M n 25 5000`, count the turns of the mark including
the last fraction, then `E`. Counts per turn = count ÷ turns. Do it for all four wheels. For a
JGA25-370 the answer should be close to 44 × the gearbox ratio printed on the motor (11 magnet
pulses per motor turn, 4 edges per pulse); the firmware starts from 937, which is 44 × 21.3.

**RPM at controlled PWM.** For 20 %, 30 % and 40 %: `Z`, `ARM`, `M n <percent> 5000`. Send `E` about
1.5 s and 4.5 s into the run. Encoder RPM = (second count − first count) ÷ counts per turn ÷
seconds between them × 60. Compare with a physical measurement: a tachometer, slow-motion video,
or the turns of the mark over the whole run against count ÷ counts per turn.

| Check | Pass |
|---|---|
| Counts per turn, each wheel | Within a few percent of each other and of 44 × gear ratio |
| Encoder RPM against physical RPM, each wheel and duty | Within 5 % |

Document every discrepancy: the script writes each pair of numbers and the difference in percent
into the report. Then make the calibrated value permanent: `k.cpr` in `control_core.h` (or `C <n>`
after each boot) and `counts_per_turn` in `src/sentinel_control/config/base.yaml`, and set
`measured.counts_per_turn: true` there.

## Stage 5: combined testing

All four motors at low PWM, in 5 s runs: `T 1`, then `ARM`, `PWM 25 25 5000` (forward) and
`ARM`, `PWM -25 -25 5000` (reverse), a few times each. `T` lines arrive ten times a second:
`T <ms> <speed of M1 M2 M3 M4 in mm/s> <duty of M1 M2 M3 M4>`. `S` gives the battery in mV.

| Monitor | Pass | Stop at once if |
|---|---|---|
| Encoder readings | All four counts advance (`E`) | A count stands still while its wheel turns |
| RPM | Four speeds in the commanded direction, none below half the mean | A wheel is much slower than the rest or stalls |
| Driver temperature | Touch or measure both TB6612 between runs: cool or warm | Too hot to keep a finger on, or 70 °C and above |
| Power stability | Battery stays above 9.9 V and within 1.5 V of its idle reading | It drops further, or the ESP32 restarts |
| Events | Only `EVT DONE` | `EVT STALL`, `EVT WATCHDOG` or any `ERR` |

The script checks the battery twice a second while the motors run and sends `STOP` by itself
when a limit is crossed. It asks for the driver temperature before the first run and after every
run. Finish with `T 0`.

## After the five stages

Carry on with closed-loop tuning in `README.md`, then the base-day runbook in
`hardware/BASE_DAY.md`.
