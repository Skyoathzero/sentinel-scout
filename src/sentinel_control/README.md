# sentinel_control

Owns what the Pi asks the motor controller to do.

## Base driver

`base_driver` talks to the ESP32 firmware in
[`hardware/motor-control`](../../hardware/motor-control/README.md) through a `sentinel_serial`
bridge. Its decisions are checked on the host: see [LAWS.md](LAWS.md) and
[VERIFICATION.md](VERIFICATION.md). It needs firmware `sentinel_motor` version 2.

```sh
ros2 launch sentinel_control control.launch.py base_port:=/dev/serial/by-path/<esp32>
```

| Interface | Type | Meaning |
|---|---|---|
| `cmd_vel` (in) | `geometry_msgs/TwistStamped` | forward speed and turn rate; `stamped_cmd_vel: false` selects plain `Twist` |
| `/odom` (out) | `nav_msgs/Odometry` | pose from encoder counts only, 20 times a second |
| `/base/status` (out) | `std_msgs/String` | link, drive state, speed limit, unmeasured values, battery, last fault, once a second |
| `/battery` (out) | `sensor_msgs/BatteryState` | battery voltage read by the ESP32, once a second while the reading is fresh |
| `/base/mq4_millivolts` (out) | `std_msgs/Int32` | voltage on the ESP32's gas sensor pin; meaningless until an MQ-4 is installed |
| `/base/arm` | `std_srvs/Trigger` | the only way the base is ever armed |
| `/base/stop` | `std_srvs/Trigger` | disarms and sends `STOP` |
| `/base/command`, `/base/reply` | `std_msgs/String` | the text lines to and from the serial bridge |

What it does, in the order it matters:

- It never arms by itself. `/base/arm` is refused until the ESP32 has announced
  `READY sentinel_motor 2`. The serial bridge holds the ESP32 in reset until the driver is
  listening and then lets it boot, so the banner is always seen; nobody has to press EN.
- While armed it sends `V <left> <right>` ten times a second. With no `cmd_vel` in the last
  half second it sends `V 0 0`: the robot holds still but stays armed.
- Any `EVT`, `ERR`, controller restart or missing reply disarms it. Arming again takes a new
  `/base/arm` call.
- It asks for encoder counts (`E`) twenty times a second and turns the changes into `/odom`,
  with the variances from `config/base.yaml`. It does not publish the `odom -> base_link`
  transform: the filter in `sentinel_localization` does, from `/odom` and the IMU.
- Once a second, when no `V` or `E` is due, it asks for the status (`S`) and publishes the
  battery voltage and the gas pin voltage.

`config/base.yaml` holds every number that must be measured on the robot, each with a
`measured` switch that starts `false`. While any is `false` the driver limits speed to
150 mm/s and says so at start and in `/base/status`. The values there now are design guesses:
track width from the CAD, wheel size and counts per turn from the firmware defaults.

## Bench lesson

`servo_test` publishes `SERVO <angle>` on `/wemos/command` once a second (integer `angle`
parameter, default 90, accepted 60–120) for the Wemos lesson in `hardware/serial-lab`.
Stopping it relies on the ESP command timeout; it does not send STOP or cut servo power.
