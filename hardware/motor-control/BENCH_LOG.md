# Bench log

Dated record of the bench work on the motor controller, newest entries last.

Status: firmware **version 2** is on the robot's ESP32 since 2026-12-03 (`arduino-cli` 1.5.1,
esp32 core 3.3.10, DOIT ESP32 DEVKIT V1, 311 kB) and passed Stage 1 of the staged test there:
it boots, answers, keeps STBY low and all PWM at 0, and refuses motion while disarmed
(`reports/`). Its control logic is checked on the host (see `LAWS.md`, `VERIFICATION.md`).
**Since 2026-12-07 the ESP32 runs the D4 build for the new driver board** (STBY moved from D14
to D4; flashed from the Mac, Stage 1 repeated by hand and passed).
**First motion, 2026-12-07:** the one motor fitted (Motor A, front left) turns forward and
backward with `M 1`, and its speed follows the power from 20 to 55 %. Encoder line A of that
motor counts; line B does not give a clean signal yet, so the position count stays near zero and
closed-loop speed control cannot work until that wire is fixed.
**Motors C and D, 2026-12-08:** someone had flashed other firmware (it printed an ESP-AT style
`module_name:WROOM-32` banner), so the same D4 build was flashed again from the Mac. With
motors C (front right) and D (rear right) fitted, `M 3` and `M 4` each turned at 25 % and ran
forward and backward at 40 % for 2.5 s. Both encoders count cleanly on both phases (`bad=0`),
so the right encoders (D23/D22, D17/D16) are wired. Motor C counts down when driven forward
(−3957 forward, +3928 backward); motor D counts up (+3154 forward, −3522 backward). Motor C's
encoder sign or its A/B wires must be fixed before closed loop, and until then its stall guard
trips above 59 % forward.
**All four motors, 2026-12-08:** with A to D fitted, each was pulsed alone with `M n` at 25 %
(35 and 45 % only when its encoder showed nothing). The user saw all four wheels turn. The
right encoders counted on both runs (C −799 / −1159, D +992 / +1012). The left encoders were
intermittent: on the first run A counted (−994) and B showed nothing up to 45 %; after a
restart B counted (−1066) and A showed nothing up to 45 %. The motors work; a left-side
encoder connection is loose. A and C count down when driven forward, D counts up, B down.
Final test the same day: all four together with `PWM 35 35 5000`, sent 11 times back to back
(about 55 s). The user saw all four wheels turn the whole time. B, C and D counted about 1 300
counts/s each (−72937, −74244, +69721 at the end). A's encoder stayed near zero (−763) and
wandered both ways, so its connection is the one to fix.
On 2026-12-09, with the board powered, `M 1 ±30` left wheel A still (user) with 0 encoder
counts, while `M 4 ±30` turned D with clean counts (+2906 / −2958). Motor A loses both power
and encoder together, which points to its 6-pin plug, cable or socket. Turning wheel A by hand
gave only 18 / 12 edges with 5 invalid steps. A sequential check right after (`M n ±30`, 1.5 s,
each motor three times forward and once backward) gave B, C and D steady, clean counts every
time (B +1519..+1576, C −1387..−1471, D +1578..+1599, `bad=0`, no cross-talk to other wheels)
and A 0 every time. Shortly after, `motor_cli.py check` found A **and B** dead (0 pulses on
both wires, forward and backward) while C and D stayed OK: the whole left side (shared
D27/D26 direction wires, left driver chip) dropped out. Stages 2 to 5 are still to do.

On 2026-12-10 `motor_cli.py all 35 30` ran all four together for 30 s and **all four encoders
counted** about 1 100-1 150 counts/s each (A −34001, B +34541, C −31922, D +34630): motor A's
connection is fixed. Count signs when driven forward: A and C down, B and D up.
