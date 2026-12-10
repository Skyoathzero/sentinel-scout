# Motor control: ESP32 closed-loop wheel speed (rev 5 wiring)

Firmware for the ESP32 DOIT DevKit V1 of the Sentinel Scout: 4 JGA25-370 motors with Hall
encoders through one 4-channel TB6612FNG driver board (two TB6612FNG chips; it replaced the
perfboard with two separate driver boards on 2026-12-07). It can be tested with only the ESP32 side of the robot
(no Orange Pi, no ROS): plug the ESP32 into a laptop and type commands in a serial monitor.

Status on 2026-12-11: firmware **version 2** runs on the robot's ESP32. Its control logic is
checked on the host against 12 safety laws and a 13th on the chip itself (`LAWS.md`,
`VERIFICATION.md`). Stage 1 of the staged bench test passed, and all four motors and all four
encoders run together in open loop. **Not finished:** closed-loop speed control has not been
validated on the robot (the encoder signs in `ENC_SIGN` do not match the wiring yet), and
stages 2 to 5 of the staged test are still to do. The dated bench record is in
[BENCH_LOG.md](BENCH_LOG.md).

## Test it yourself: `motor_cli.py`

Plug the ESP32 into the laptop (or run it on the Pi), wheels off the ground, board power on.
Every command restarts the ESP32 first and stops the motors when it ends or on Ctrl-C.
Power is capped at 55 %.

```sh
cd hardware/motor-control
./motor_cli.py status            # ESP32 answers? motors off
./motor_cli.py check             # every motor 3x forward + 1x back, says OK / DEAD / INTERMITTENT
./motor_cli.py spin A 30         # one motor (A, B, C, D, A,C or all), forward then backward
./motor_cli.py all 35 30         # all four together, 35 % for 30 s
./motor_cli.py hold A 50 60       # keep motor A running 60 s so you can measure (see below)
./motor_cli.py hand A 20         # motors off, read wheel A's encoder while you turn it by hand
./motor_cli.py shell             # type firmware commands yourself (ARM is sent for you)
```

### Is the signal getting through? Measure along the path

Run `./motor_cli.py hold A 50 60` (motor A held at 50 % forward for 60 s; use `--direction backward`
to flip) and follow the signal from the ESP32 to the motor with a multimeter on DC volts,
**black probe on GND**. The first point where the reading is missing is where it breaks.
Measure the same points on a motor that works (`hold D 50 60`) to see what "good" reads on
this board. PWM reads as an average on a meter: 50 % of 3.3 V is about 1.6 V.

| # | Where | Motor A at 50 % forward should read | If wrong |
|---|---|---|---|
| 1 | Battery screw terminal on the board (VM) | battery voltage, about 11-12.6 V | battery, switch or power wire |
| 2 | Board 3V3 / 5V header pins | 3.3 V / 5 V | board regulator or slide switch |
| 3 | ESP32 D4 and board STBY | 3.3 V on both | 3.3 V at D4 but not STBY: STBY jumper |
| 4 | ESP32 D25 and board PWMA | about 1.6 V on both | same idea: PWMA jumper |
| 5 | ESP32 D27 and board AIN1 | 3.3 V on both (0 V backward) | AIN1 jumper (shared with B) |
| 6 | ESP32 D26 and board AIN2 | 0 V on both (3.3 V backward) | AIN2 jumper (shared with B) |
| 7 | The two motor pins of the Motor A connector | about half the battery, about 6 V; sign flips backward | driver chip or connector on the board |
| 8 | Same two wires at the motor end, plug in | about 6 V | motor cable or plug |
| 9 | Encoder VCC pin in the Motor A connector | 3.3 or 5 V | encoder supply |
| 10 | E1A at D34, E1B at D35 while the wheel turns | about half of the encoder VCC, changing | encoder wire or divider |

Steps 1-6 good but 7 at 0 V: the driver output is dead. Step 7 good but the wheel does not turn:
cable, plug or motor. With the battery off, step 8 can also be done in ohms: each motor reads a
few ohms between its two motor wires (compare with motor D); open circuit means a broken wire.

Verdicts: `OK` clean counts on both encoder wires; `DEAD` no pulses at all (wheel not
turning, or plug loose); `HALF` one encoder wire silent; `NOISY` out-of-order pulses (loose or
noisy encoder wire); `WEAK` barely turning. `--port /dev/...` picks the port by hand. Gains, encoder counts per
turn and direction signs are first guesses; `STAGED_TEST.md` sets them.

| File | What it is |
|---|---|
| `sentinel_motor/sentinel_motor.ino` | Pins, encoder interrupts, PWM, serial, loop watchdog. Open this in the Arduino IDE. |
| `sentinel_motor/control_core.h` | All the decisions: command parser, watchdog, soft start, ramp, PI speed loop, stall guard, brake. No hardware code. |
| `LAWS.md` | The 13 safety laws (written before the code): 12 for the core, one for the loop watchdog. |
| `test/run.sh` | Checks L1–L12 on the host and plants 30 bugs to prove the checks bite. |
| `test/loop_hang_check.py` | Checks L13 on the ESP32 itself with a test build that stops its own loop. |
| `reports/` | Reports of staged-test and loop-hang runs on the robot's ESP32. |
| `motor_cli.py` | Bench CLI for testing the motors without help: `status`, `spin`, `check`, `all`, `hand`, `shell`. Python 3 only, no installs. Power capped at 55 %. |
| `serial_noise_probe.py` | Polls the controller (`E`, `S`, `PING` only) and counts lost or corrupted replies. Run it with the ROS launch stopped, once with the LiDAR idle and once with it spinning, to judge a wiring or power fix. |
| `VERIFICATION.md` | What was checked, with which limits, and what was not. |
| `STAGED_TEST.md`, `staged_test.py` | The five-stage bench procedure (boot, drivers, encoders, RPM, combined) and the script that runs it and writes the report. |

## Power is applied in steps (soft start)

Turning the motor controller on never puts full power on the motors at once. Law L9 in `LAWS.md`
states it and the checker enforces it:

1. **Boot.** STBY low (drivers in standby), four PWM channels at 0, both direction pairs low.
   The boot log shows each step with the levels read back from the pins.
2. **`ARM`.** STBY goes high with all duties still 0 and stays that way for 250 ms.
3. **Motion.** Duty climbs from 0 at no more than 100 % per 0.5 s. `PWM 30 30 2000` reaches 30 %
   after 0.15 s; full power is reached no sooner than 0.5 s after the settle window. Closed-loop
   commands also ramp the speed setpoint at 1500 mm/s².
4. **Reversal.** A side's direction pins only change while both its duties are 0.
5. **Stopping is never delayed.** `STOP`, the watchdog, the stall guard and the E-stop cut power at once.

## Flash it

1. Arduino IDE → Boards Manager → install **esp32 by Espressif** (3.x).
2. Open `sentinel_motor/sentinel_motor.ino`. Board: **DOIT ESP32 DEVKIT V1**. Pick the port.
3. Upload. Open the Serial Monitor at **115200 baud**, line ending **Newline**.
4. You should see four `BOOT` lines and then `READY sentinel_motor 2 (disarmed)`. Type `PING` → `PONG`.

With the ESP32 plugged into the Mac by USB and the battery off, one command compiles, uploads and
checks that the controller answers and starts disarmed: `./flash_usb.sh` (pass the port if more
than one USB serial adapter is plugged in).

Command line:

```sh
arduino-cli compile --fqbn esp32:esp32:esp32doit-devkit-v1 sentinel_motor
arduino-cli upload --fqbn esp32:esp32:esp32doit-devkit-v1 --port <port> sentinel_motor
```

Flash with the battery off.

From the Orange Pi (this is how the robot's ESP32 was flashed). Compile on the Mac with
`--build-path <dir>`, copy the four `.bin` files to the Pi, then:

```sh
esptool --no-stub --chip esp32 --port /dev/serial/by-path/<esp32> --baud 230400 \
  write_flash --flash_mode dio --flash_freq 80m --flash_size 4MB \
  0x1000 sentinel_motor.ino.bootloader.bin 0x8000 sentinel_motor.ino.partitions.bin \
  0xe000 boot_app0.bin 0x10000 sentinel_motor.ino.bin
```

`--no-stub` is needed because Ubuntu's `esptool` package ships without the ESP32 flasher stub.
Each region must end with `Hash of data verified.` The USB serial link on the robot drops
bytes now and then at this speed; if a write fails, run it again (or use `--baud 115200`).

## Boot log

```
BOOT 1 drivers_off stby_pad=0 in_pads=0000 pwm=0 0 0 0
BOOT 2 pwm_zero stby_pad=0 in_pads=0000 pwm=0 0 0 0
BOOT 3 encoders_on stby_pad=0 in_pads=0000 pwm=0 0 0 0
BOOT 4 loop_watchdog_on stby_pad=0 in_pads=0000 pwm=0 0 0 0
READY sentinel_motor 2 (disarmed)
```

`stby_pad` and `in_pads` (left IN1, left IN2, right IN1, right IN2) are the levels read back from
the ESP32 pins; `pwm` is what the PWM hardware reports for M1 M2 M3 M4. Step 4 arms a 1 s loop
watchdog (law L13): if the main loop ever stops, the watchdog interrupt pulls STBY low 1 s later
and the chip restarts disarmed. Measured on the robot's ESP32: back at `READY` 1.36 s after the
loop stopped.

## Commands

One command per line, at most 32 characters, UPPER CASE, single spaces. Speeds are for the
left and right side in mm/s (forward positive). The robot always starts **disarmed**.

| Command | Does | Reply |
|---|---|---|
| `PING` | Link check | `PONG` |
| `ARM` | Enables the drivers with zero output. You have 3 s to send a motion command. | `OK ARM` |
| `STOP` | Stops and disarms, always. The motors coast (drivers in standby). | `OK STOP` |
| `BRAKE` | Shorts the motor windings for 0.5 s (both direction pins high, PWM 0), then disarms. Only while armed. | `OK BRAKE`, later `EVT DONE` |
| `RUN <l> <r> <ms>` | Closed loop at l / r mm/s (±600) for ms (1–10000), then stops and disarms. | `OK RUN`, later `EVT DONE` |
| `V <l> <r>` | Closed loop, but must be repeated at least every 500 ms (this is what ROS sends). | `OK`, or `EVT WATCHDOG` if you stop sending |
| `PWM <l> <r> <ms>` | Open loop: l / r percent duty (±100) for ms (1–5000). Only right after `ARM`. | `OK PWM`, later `EVT DONE` |
| `M <n> <pct> <ms>` | Open loop on **one** wheel n (1–4) at pct percent duty (±100) for ms (1–5000); the other three stay at 0. Only right after `ARM`. | `OK M`, later `EVT DONE` |
| `E` | Encoder counts of M1 M2 M3 M4 (forward = up). Works while disarmed. | `E 0 0 0 0` |
| `Q <n>` | Encoder n in detail: edges seen on phase A, on phase B, invalid double steps, present A/B levels. | `Q 1 a=468 b=469 bad=0 ab=2` |
| `Z` | Zero the encoder counts and the `Q` edge counters. | `OK Z` |
| `I` | Outputs as commanded and as read back from the pins. | `I stby=0 stby_pad=0 brake=0 in_pads=0000 pwm=0 0 0 0` |
| `S` | Mode, battery mV, MQ-4 output mV. | `S mode=0 vbat_mv=11820 mq_mv=640` |
| `T 1` / `T 0` | Telemetry on / off: 10 lines per second while armed. | `T <ms> <speed x4> <duty x4>` |
| `K <kp> <ki> <kff>` | Gains in thousandths (default `K 1000 6000 1080`). Only while disarmed. | `OK K` |
| `C <n>` | Encoder counts per wheel turn (default 937). Only while disarmed. | `OK C` |
| `G` | Show gains and counts per turn. | `G kp=1000 ki=6000 kff=1080 cpr=937` |

Modes in `S`: 0 disarmed, 1 armed and idle, 2 closed loop, 3 open loop, 4 braking.

Errors: `ERR LINE` (bad characters / spacing), `ERR LONG`, `ERR CMD`, `ERR RANGE`, `ERR DISARMED`
(send `ARM` first), `ERR ARMED`, `ERR BUSY`. A rejected command changes nothing.

Events: `EVT DONE` (a RUN / PWM / M / BRAKE finished), `EVT WATCHDOG` (no command in time),
`EVT STALL M<n>` (wheel n was driven above 59 % duty for 0.6 s without its encoder showing motion
in the commanded direction: stalled wheel, unplugged or reversed encoder, or E-stop pressed).
After any event the robot is disarmed.

Stop and brake are different on a TB6612FNG. `STOP` puts the drivers in standby: the outputs are
high impedance and the wheel coasts. `BRAKE` holds both direction pins high with the drivers
enabled: the winding is shorted and the wheel is held back. An open-loop or closed-loop run that
ends by itself coasts.

## Bench test

Follow `STAGED_TEST.md`. It covers boot, each driver channel, each encoder phase, RPM and counts
per turn, and all four motors together, and it writes a report.

**After pressing the E-stop, send `STOP` before releasing it** (see hole 4 in `VERIFICATION.md`).

## Closed-loop tuning, after the staged test

**Wheels off the ground, E-stop within reach.**

1. **Feed-forward.** `T 1`, `ARM`, `PWM 60 60 3000`. Read the steady speed `v` from the `T` lines.
   Set kff = 614 / v (in thousandths: 614000 / v). Example: v = 560 → `K 1000 6000 1096`.
2. **Closed loop.** `ARM`, `RUN 200 200 5000`. All four speeds should settle near 200 within about
   a second and stay there if you slow a wheel lightly with a finger (the duty of that wheel goes up).
   Then try `RUN 400 400 5000` and a spin: `RUN 200 -200 3000`.
   - Speeds hunt up and down → lower kp and ki (`K 600 3000 <kff>`).
   - Slow to reach the speed → raise ki.
3. **Watchdog.** `ARM`, `V 200 200` once. The wheels run for half a second, then `EVT WATCHDOG`.
4. **E-stop.** `ARM`, `RUN 200 200 8000`, press the E-stop: the wheels stop at once (the drivers lose STBY);
   about a second later the ESP32 reports `EVT STALL` and disarms. Send `STOP`, then release the E-stop: nothing moves until `ARM`.

Write the values that worked (`ENC_SIGN`, `SIDE_FWD_IN1_HIGH`, cpr, gains) into the source so they survive a reset.

## Wiring this firmware expects (4-channel TB6612FNG board, 2026-12-07)

The driver is one green module sold as "TB6612 TB6612FNG DC 4-Channel Modul Driver Motor":
two TB6612FNG chips, its own 5 V and 3.3 V regulators, a slide switch, a screw terminal for
the battery and four 6-pin motor-plus-encoder connectors (Motor A to D). The builder's wiring
list of 2026-12-07 is the table below. Compared with the old perfboard only STBY moved, from
D14 back to **D4** (as in the rev 5 schematic). There is still no E-stop, no battery sense
divider and no MQ-4; the firmware reports `vbat_mv=-1` and `mq_mv=-1` for the two missing
readings (`BATTERY_SENSE_FITTED`, `MQ4_FITTED` in the sketch).

| Board pin | ESP32 pin | Firmware name |
|---|---|---|
| GND (3x4 power header, one wire) | GND | common ground |
| 3V3 and 5V (3x4 power header, left header row 1) | not connected | the board's own outputs |
| STBY (left header) | D4 | `PIN_STBY` |
| PWMA / PWMB (left header) | D25 / D13 | M1 front left / M2 rear left |
| AIN1 + BIN1 joined, AIN2 + BIN2 joined | D27, D26 | left IN1, IN2 |
| PWMC / PWMD (right header) | D21 / D5 | M3 front right / M4 rear right |
| CIN1 + DIN1 joined, CIN2 + DIN2 joined | D18, D19 | right IN1, IN2 |
| E1A / E1B, E2A / E2B (left header) | D34 / D35, D32 / D33 | encoder A / B of M1, M2 |
| E3A / E3B, E4A / E4B (right header, not in the builder's list) | D23 / D22, TX2(17) / RX2(16) | encoder A / B of M3, M4 |
| Battery sense, MQ-4 (neither fitted) | VP (36), VN (39) | reserved |

Motor A = front left, B = rear left, C = front right, D = rear right.

**Encoder signals are 5 V on this board and the ESP32 takes 3.3 V at most.** Every encoder
wire needs a divider (for example 10 kΩ from the board pin to the ESP32 pin, 20 kΩ from the
ESP32 pin to GND) or it must stay unplugged. Whether the dividers are fitted, and whether the
one STBY pin enables both chips, is not confirmed yet (only Motor A has been driven).

## Driver limits to keep in mind (Toshiba TB6612FNG datasheet)

- Motor supply VM: 13.5 V maximum operating, 15 V absolute. A full 3S LiPo is 12.6 V.
- 1.2 A average and 3.2 A peak per channel. Thermal shutdown at 175 °C junction.
- The firmware has no current or temperature sensor: fuses F2 / F3, the stall guard and the
  operator's hand on the drivers during Stage 5 are the checks.
