# IMU bring-up: BNO080 on the Orange Pi 40-pin I2C0

The BNO080 (GY-BNO080 breakout) is the robot's IMU. It wires to the Orange Pi 4 Pro
40-pin header on the **I2C0** bus and is fused with wheel odometry so Nav2 can trust
heading on the skid-steer base.

![BNO080 to Orange Pi wiring](imu-wiring.png)

Source diagram: [imu-wiring.svg](imu-wiring.svg).

## Status

| Stage | State |
|---|---|
| 1. I2C0 bus enabled on the Pi | **done** — reproducible via `provision-i2c-imu.sh` |
| 2. BNO080 wired and detected on the bus | **done** 2026-11-22 — answers at `0x4b` on `i2c-0` in 5 of 5 scans; a 4-byte read returns `0x14 0x81 0x00 0x01`, the SHTP header of the 276-byte advertisement on channel 0 |
| 3a. Orientation read from the sensor | **done** 2026-11-25 — the reader core in [`sentinel_imu`](../../src/sentinel_imu/README.md) read the game rotation vector at 20 readings per second; shown live by the [sensor viewer](../viewer/README.md). Laws and checks: [LAWS.md](LAWS.md), [VERIFICATION.md](VERIFICATION.md) |
| 3b. ROS driver publishing `sensor_msgs/Imu` on `/imu/data` | **done** 2026-11-25 — [`sentinel_imu`](../../src/sentinel_imu/README.md) publishes orientation, turn rate and acceleration at 50 messages a second. Covariances are unset and `imu_link` has no transform to the robot yet |
| 4. `robot_localization` EKF fusing wheel odom + IMU yaw | not started |
| 5. On-robot drift/heading validation | not started |

Readings are in the sensor's own axes and are not calibrated or compared with a reference
angle or a known turn.

## Wiring (power the Pi OFF first)

Four wires, matched by the breakout's **label**, not pad position (pad order varies by seller):

| BNO080 pad | Orange Pi header pin | Manual |
|---|---|---|
| VIN / 3V3 | **pin 1** (3.3V) | §3.15, printed p.115 |
| SDA | **pin 3** (TWI0-SDA) | §3.17.4, printed p.122 |
| SCL | **pin 5** (TWI0-SCK) | §3.17.4, printed p.122 |
| GND | **pin 9** (GND) | §3.15, printed p.115 |

- **Pins 2 and 4 are 5V.** They sit directly across from pins 1 and 3. A 5V line into
  the BNO080's 3.3V logic can damage it. Keep IMU wires off pins 2 and 4.
- Find **pin 1** from the silkscreen "1"; it is at the header end away from the USB ports.
- Leave the breakout's other pins unconnected. **PS0 and PS1 must be LOW for I2C mode**
  (the stock GY-BNO080 default). On a BNO080 the I2C address is **0x4a**, or **0x4b** if
  the ADR pad is tied high.
- The pin functions above match what the live board reports for pins 3 and 5
  (`gpio readall`: `TWI0-SDA`, `TWI0-SCK`).

## Deployment: enable the bus (reproducible across reflashes)

`hardware/scripts/provision-i2c-imu.sh` makes the I2C0 bus available and is safe to
re-run. On a fresh image, after the base bootstrap, run it on the Pi:

```sh
sudo bash hardware/scripts/provision-i2c-imu.sh
```

It is idempotent. It:

- adds `i2c0` to the `overlays=` line in `/boot/orangepiEnv.txt` (one timestamped
  backup per change), which binds the TWI controller at SoC address `2510000` to the
  40-pin SDA/SCL pins;
- adds the invoking user to the `i2c` group so the bus is readable without `sudo`;
- installs `i2c-tools`;
- resolves the 40-pin bus by its SoC address (do not assume `i2c-0`; the number can
  shift) and scans for the BNO080.

Enabling the overlay and the group change need a reboot or re-login to take effect; the
script says so and `--reboot` will reboot when a change requires it. After the reboot:

```sh
bash hardware/scripts/provision-i2c-imu.sh --detect
```

A detected IMU prints `BNO08x detected at 0x4a` (or `0x4b`) and shows it on the scan.

## What is left to reach the complete system

- **Mounting transform**: `imu_link` relative to `base_link`, once the mounting direction
  is confirmed on the assembled robot.
- **EKF fusion** in `src/sentinel_localization`: add the `/imu/data` input to the
  `robot_localization` configuration alongside wheel odometry, fusing yaw and yaw rate.
- **Validation** on the robot: measured heading drift during a driven path, not bench or
  simulated values.
