# Sentinel Scout

**A small tethered rover that maps a confined space by itself, looks for gas leaks, and finds its own way back, with no GPS, Wi-Fi or radio link to the outside.**

Sentinel Scout runs ROS 2 on an Orange Pi 4 Pro for mapping and navigation, and an ESP32 for real-time motor control. This repository holds the software: the ESP32 firmware, the ROS 2 packages, the Nav2 tether-aware planner plugin, and the test records.

<p align="center">
  <img src="docs/media/rover.jpg" alt="The assembled rover on its test stand" width="38%">
  &nbsp;
  <img src="docs/media/maze-console.jpg" alt="The test console after a completed maze run" width="58%">
</p>

> **Status on 11 December 2026: work in progress.** The rover is assembled and its motors, encoders, LiDAR and IMU work. Its navigation software has explored a simulated maze end to end while the real wheels followed. It has **not yet driven on the floor**, and the tether and gas sensor are not fitted. Every unfinished part is marked as unfinished below.

## Results so far

| | |
|---|---|
| **4 of 5** | simulated maze runs explored to the end (one was stopped by the operator at 20 s) |
| **135 to 237 s** | time to explore a 6 × 6 cell maze, 16.8 to 18.0 m driven, no wall contacts |
| **4 motors, 4 encoders** | running together on the bench at 35 % power for 30 s |
| **7 checkers** | every decision core is checked against written safety laws, with planted bugs to prove the checks bite |

<p align="center">
  <img src="docs/media/map-growth.jpg" alt="Four moments of one maze run: the simulated maze on the left of each pair, the map the rover's software builds on the right" width="100%">
</p>
<p align="center"><em>One maze run, start to finish. Left of each pair: the simulated maze and the robot's track. Right: the map built by SLAM Toolbox, Nav2 and explore_lite running on the Orange Pi.</em></p>

## How it fits together

```mermaid
flowchart LR
  subgraph Sensors
    L[RPLIDAR A1M8]
    I[BNO080 IMU]
    E[Wheel encoders]
  end
  subgraph PI["Orange Pi 4 Pro, ROS 2"]
    F["EKF: wheels + IMU"]
    S[SLAM Toolbox]
    N["Nav2 + tether-aware planner"]
    X[explore_lite]
    M["Mission: explore, confirm, return"]
    B[Base driver]
  end
  subgraph MCU[ESP32]
    C["Motor firmware: soft start, watchdog, speed loop"]
  end
  L --> S
  I --> F
  E --> C
  C -- encoder counts --> B
  B --> F
  F --> S
  S --> N
  X --> N
  M --> X
  N -- velocity --> B
  B -- serial --> C
  C --> W[4 motors]
```

The Orange Pi decides where to go. The ESP32 decides how much power each motor gets, and it is the part that stops the motors when a command goes missing. The two talk over a plain text serial protocol.

## What is in this repository

```text
hardware/
  motor-control/        ESP32 firmware and everything needed to bench-test it
    sentinel_motor/       the firmware (Arduino, C++): pins, encoders, PWM, serial
      control_core.h      every decision in one hardware-free file
    LAWS.md               the 13 safety laws, written before the code
    test/                 host checker for the laws, with 30 planted bugs
    motor_cli.py          bench tool: status, check, spin, hold, shell
    STAGED_TEST.md        five-stage bench procedure
    BENCH_LOG.md          dated record of what happened on the bench
  imu/                  BNO080 wiring guide, laws and checker
  lidar/                RPLIDAR A1M8 bring-up and range calibration
  sim/                  scripts that start the simulated maze run on the Pi
  viewer/               live browser view of LiDAR and IMU
  scripts/              Orange Pi provisioning and build helpers
  mech/chassis-v2/      printed chassis: STEP, STL, FreeCAD scripts, assembly guide
src/                    ROS 2 packages
  sentinel_bringup/       one layered launch file for the whole robot
  sentinel_description/   robot model and measured sensor mounts
  sentinel_serial/        UART bridge
  sentinel_control/       base driver: velocity in, wheel commands out, odometry back
  sentinel_imu/           BNO080 driver publishing sensor_msgs/Imu
  sentinel_localization/  wheel and IMU fusion
  sentinel_navigation/    SLAM, Nav2 and exploration launch and tuning
  sentinel_mission/       explore, confirm, return state machine and session logger
  sentinel_gas/           MQ-4 reading to ppm
  sentinel_tether/        estimate of tether paid out
  sentinel_tether_planner/  Nav2 global planner plugin that respects the tether
  sentinel_sim/           seeded maze simulator, motor mirror and operator console
docs/validation/        test records with raw output
tools/orangepi          sync and build on the Orange Pi over SSH
```

## What works and what does not

Legend: ✅ works on the robot or bench · 🚧 written and checked, not finished or not validated on the robot · ⬜ hardware not fitted

| Part | State | Where it stands |
|---|---|---|
| ESP32 motor firmware (`hardware/motor-control`) | 🚧 | Runs on the robot. Drives all four motors and reads all four encoders in open loop. **Closed-loop speed control is not validated**: the encoder signs do not match the wiring yet. Bench stages 2 to 5 are not done. No distance sensor is read. |
| Printed chassis v2 (`hardware/mech/chassis-v2`) | ✅ | Six printed parts as STEP and STL, with the FreeCAD scripts that build them. Printed, and the rover is built on them. The assembly model still shows the first electronics layout (perfboard, emergency stop, gas sensor), not the driver board now fitted. **The electrical schematic and the bill of materials are not published yet.** |
| LiDAR bring-up (`hardware/lidar`) | ✅ | Scans on the Orange Pi. Its mounting direction in the robot model is not confirmed on the robot. |
| IMU driver (`src/sentinel_imu`) | ✅ | Publishes orientation at 50 Hz. Its yaw direction in the robot model is not confirmed on the robot. |
| Base driver (`src/sentinel_control`) | 🚧 | Checked against its laws. Used in the dry run on the robot; the maze simulator reuses its core. Track width and wheel circumference are not measured. |
| Wheel and IMU fusion (`src/sentinel_localization`) | 🚧 | Runs at rest and in simulation. Not validated while moving. |
| SLAM, Nav2, exploration (`src/sentinel_navigation`) | 🚧 | Planned and commanded on the real sensors with the base disarmed, and explored the simulated maze. **The robot has not driven on the floor.** |
| Mission and session logger (`src/sentinel_mission`) | 🚧 | Checked against 13 laws. The logger wrote one session with the rover at rest. No mission has run on the robot. |
| Tether-aware planner (`src/sentinel_tether_planner`) | 🚧 | Compiles against Nav2 1.5.1 and its rule passes 3,000,000 random paths. **Never loaded by the planner server.** It has no tension cost layer: it accepts or refuses a path. |
| Tether estimate (`src/sentinel_tether`) | ⬜ | Code and checker exist. No tether is fitted. |
| Gas reading (`src/sentinel_gas`) | ⬜ | Code and checker exist. No gas sensor is fitted, so no reading is published. |
| Maze simulator and console (`src/sentinel_sim`) | ✅ | Used for the runs above. |

## Evidence

| Test | Date | Result | Record |
|---|---|---|---|
| Four motors and encoders together | 10 Dec 2026 | 35 % power for 30 s, wheels in the air; counts A −34001, B +34541, C −31922, D +34630 | [`BENCH_LOG.md`](hardware/motor-control/BENCH_LOG.md) |
| Simulated maze, real wheels following | 11 Dec 2026 | 4 of 5 runs explored to the end in 170, 160, 237 and 135 s | [`maze-demo-2026-12-11.md`](docs/validation/maze-demo-2026-12-11.md) |
| Navigation dry run on the real sensors, base disarmed | 3 Dec 2026 | 5.30 m plan with 210 poses; 436 velocity commands, at most 0.150 m/s | [`navigation-dry-run-20261203/`](docs/validation/navigation-dry-run-20261203/) |
| First logged session, rover at rest | 3 Dec 2026 | SQLite, CSV and a saved map | [`session-20261203T124750Z/`](docs/validation/session-20261203T124750Z/) |

The maze run is a simulation: the LiDAR, IMU and wheel base are simulated, the motors run in open loop, and the wheels are off the ground. It shows that the navigation software and the command path down to the motors work. It does not show the rover driving by itself on a floor.

## Try it

**Check the logic, no robot needed.** Each script checks the real code against its laws and then plants bugs to confirm the checker rejects them.

```sh
sh hardware/motor-control/test/run.sh
sh src/sentinel_tether_planner/verification/run.sh
sh src/sentinel_mission/verification/run.sh
sh src/sentinel_control/verification/run.sh
sh src/sentinel_gas/verification/run.sh
sh src/sentinel_tether/verification/run.sh
sh hardware/imu/verification/run.sh
```

**Bench-test the motors with only the ESP32.** Wheels off the ground. Power is capped at 55 %.

```sh
cd hardware/motor-control
./motor_cli.py status
./motor_cli.py check
```

**Start the stack on the robot.**

```sh
ros2 launch sentinel_bringup robot.launch.py navigation:=true
```

Flashing, wiring and the serial protocol are in [`hardware/motor-control/README.md`](hardware/motor-control/README.md). The simulated maze run is described in [`src/sentinel_sim/README.md`](src/sentinel_sim/README.md).

## Hardware as built

- Orange Pi 4 Pro (12 GB), Ubuntu 26.04, ROS 2 Lyrical
- ESP32 DOIT DevKit V1
- RPLIDAR A1M8
- BNO080 IMU on I2C
- Four JGA25-370 12 V motors with Hall encoders
- One 4-channel TB6612FNG driver board
- 3S LiPo, 2200 mAh
- 3D-printed chassis, 200 × 130 mm plates ([CAD files](hardware/mech/chassis-v2))

Not fitted yet: tether spool, gas sensor, emergency stop, battery voltage sense.

## Depends on

Nav2 1.5.1, [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox), `explore_lite` from [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2), [sllidar_ros2](https://github.com/Slamtec/sllidar_ros2) and robot_localization. They are not copied into this repository.

## Next steps

1. Fix the encoder signs in the firmware and finish bench stages 2 to 5, so closed-loop speed control works.
2. Measure track width and wheel circumference, confirm the sensor directions, and drive on the floor.
3. Fit the tether spool and the gas sensor.
4. Load the tether-aware planner in Nav2 and add the tension cost layer.
5. Record five full sessions and publish them as a dataset.

## Ringkasan (Bahasa Indonesia)

Sentinel Scout adalah micro-rover ber-tether untuk memetakan ruang sempit dan mencari kebocoran gas tanpa GPS maupun koneksi nirkabel. Repositori ini berisi firmware ESP32, paket ROS 2, plugin Nav2 tether-aware, berkas CAD sasis (STEP dan STL), dan catatan uji. Skematik elektrik dan BoM belum diunggah. Per 11 Desember 2026 rover sudah terakit, keempat motor dan encoder bekerja, dan perangkat lunak navigasinya menjelajahi labirin simulasi sampai tuntas pada 4 dari 5 percobaan. Rover belum diuji berjalan di lantai, dan tether serta sensor gas belum terpasang. Bagian yang belum selesai ditandai pada tabel di atas.

## License

Apache License 2.0. See [LICENSE](LICENSE). The two files in `hardware/patches` are changes to SLAM Toolbox and sllidar_ros2 and keep the licences of those projects.

Built by team Shade Grown Green Tea with support from the MIS Student Grant 2026.
