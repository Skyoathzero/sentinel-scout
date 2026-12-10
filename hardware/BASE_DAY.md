# Base day: from "the bottom is assembled" to "it drives and knows where it is"

Do the steps in order. Each has one command, one thing that must be true, and (where it
applies) one value to write into
[`src/sentinel_control/config/base.yaml`](../src/sentinel_control/config/base.yaml). Stop at
the first step that fails.

Status on 2026-12-03: steps marked **done** were carried out on the robot. Steps marked
**untested** use code that passed its checks but has never driven the base. No step that
powers a motor has been done.

Every command below runs on the Pi after `source ~/sentinel-scout-hardware/hardware/scripts/ros-env.sh`.

Before any step with motor power: **wheels off the ground, E-stop within reach.**

## A. The motor controller bench test

Run the five stages in [`motor-control/STAGED_TEST.md`](motor-control/STAGED_TEST.md) with
`staged_test.py` on the Pi (stop the ROS launch first: only one program can hold the ESP32's
port). Stage 1 is **done** (2026-12-03, battery off). Stages 2 to 5 power the motors and are
**untested**. They fix encoder signs, wheel directions and counts per turn. Carry these
results forward:

| Result of the staged test | Goes into `base.yaml` |
|---|---|
| counts for one wheel turn (Stage 4) | `counts_per_turn`, then `measured.counts_per_turn: true` |
| all four wheels count up and turn forward (Stages 2 and 3) | `measured.wheel_directions: true` |

## B. Connect the ESP32 to the Pi

1. **Ports (done).** The ESP32 board and the LiDAR adapter are both CP2102 chips that report
   serial number `0001`, so the `by-id` name cannot tell them apart. The names by USB socket
   are in [`sentinel_bringup/config/ports.yaml`](../src/sentinel_bringup/config/ports.yaml).
   Keep both devices in the same sockets; if one moves, `ls -l /dev/serial/by-path/` shows
   its new name.

2. **Start the robot software (done at rest, 2026-12-03).**

   ```sh
   ros2 launch sentinel_bringup robot.launch.py
   ```

   This starts the model, the base driver, the IMU, the wheel and IMU fusion, the LiDAR and
   mapping. It resets the ESP32 by itself; nobody has to press EN. In a second terminal:

   ```sh
   ros2 topic echo /base/status --once
   ```

   Pass: `link=ready drive=disarmed firmware_identified=True`.

3. **Encoders reach ROS (untested).** Battery off. Turn the left wheels forward by hand.

   ```sh
   ros2 topic echo /odom --field pose.pose
   ```

   Pass: the pose changes only while you turn a wheel, and turning the left side forward makes
   the heading go clockwise (negative). Turning both sides forward makes `x` grow.

## C. First powered moves, at the 150 mm/s calibration limit

While any `measured` switch is `false` the driver will not send more than 150 mm/s.

4. **Arm and stop (untested).** Wheels off the ground.

   ```sh
   ros2 service call /base/arm std_srvs/srv/Trigger
   ros2 service call /base/stop std_srvs/srv/Trigger
   ```

   Pass: after arm, `/base/status` shows `drive=armed` and nothing moves. After stop it shows
   `drive=disarmed`. Leaving it armed with no command for a few seconds must not move anything.

5. **Forward, wheels still off the ground (untested).** Arm, then:

   ```sh
   ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped '{twist: {linear: {x: 0.1}}}'
   ```

   Pass: all four wheels turn forward and `/odom` `x` grows at about 0.1 m/s. Press Ctrl-C: the
   wheels stop within half a second and the base stays armed. Call `/base/stop`.

6. **E-stop (untested).** Repeat step 5 and press the E-stop. Pass: the wheels stop at once and
   within about a second `/base/status` shows `drive=disarmed fault=EVT STALL ...`.

## D. On the floor: three measurements

7. **Wheel size.** Tape two marks 1.000 m apart. Arm, drive forward slowly between them with
   the command from step 5, stop, and read `/odom` `x`.

   Value: new `wheel_circumference_mm` = old × (1.000 ÷ `x` reported). Then
   `measured.wheel_circumference: true`.

8. **Track width against the IMU.** Open the [sensor viewer](viewer/README.md) and press
   "Use this pose as level". Arm, then spin on the spot for about ten seconds:

   ```sh
   ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped '{twist: {angular: {z: 0.8}}}'
   ```

   Stop, and compare how far `/odom` says it turned with the IMU's "Turn" in the viewer (count
   full turns by eye). Value: new `track_width_m` = old × (odom turn ÷ IMU turn). Then
   `measured.track_width: true`. A skid-steer base slips while turning, so this effective
   width is usually larger than the 164 mm between the wheels and changes with the floor.

9. **Restart the driver** so it reads the new values. `/base/status` must show
   `unmeasured=none` and `speed_limit_mm_s=300`.

## E. Where the sensors sit

The mounts are in
[`sentinel_description/config/mounts.yaml`](../src/sentinel_description/config/mounts.yaml),
with the designed positions from the chassis CAD. Two directions still have to be confirmed
on the robot. Until the LiDAR direction is confirmed, `robot.launch.py` refuses to activate
navigation.

10. **LiDAR direction.** With the launch from step 2 running, clear everything within 0.6 m
    of the robot, hold a flat board 0.3 m in front of it, square to it, and run:

    ```sh
    python3 ~/sentinel-scout-hardware/hardware/lidar/nearest_bearing.py
    ```

    It prints where the near returns are centred and the `laser.yaw_rad` that follows from
    it. Write that value into `mounts.yaml` and set `laser.yaw_confirmed_on_robot: true`.
    Cross-check: move the board to the robot's left side; the printed centre must grow by
    about 90°. The [sensor viewer](viewer/README.md) shows the same picture.
11. **IMU direction (optional).** The chip lying Z up is already confirmed, and that is all
    the planar filter needs. To record the rest: lift the robot's front a few centimetres and
    note which of roll and pitch changes on `/imu/data`, and its sign.

After changing `mounts.yaml`: commit, `tools/orangepi sync-layout`, `tools/orangepi build-layout`.

## F. Mapping and navigation

- **Fusion:** `robot_localization` fuses wheel speed with IMU heading and turn rate and
  publishes `odom -> base_link` (see `sentinel_localization`). Checked at rest only.
- **Mapping:** part of the launch in step 2. Push the disarmed robot around by hand to see
  the map grow before letting it drive.
- **Navigation:** `ros2 launch sentinel_bringup robot.launch.py navigation:=true
  navigation_autostart:=true`, then `/base/arm`. An active Nav2 with an armed base can move
  the robot: wheels on the floor, clear space, someone at the E-stop. Never done yet.
