# Live sensor viewer

One browser page showing what the top deck's two sensors report right now:

- **LiDAR**: the latest sweep seen from above, one dot per degree, rings every metre.
- **IMU**: a block that tilts and turns with the BNO080, with roll, pitch and turn in degrees.

It is a bring-up tool. It shows raw sensor output. It does not build a map, estimate position
or prove calibration.

## Use it

From the Mac repository root, with the Pi powered and the LiDAR head free to spin:

```sh
hardware/viewer/viewer.sh
```

That copies four files to `/home/orangepi/sentinel-viewer/` on the Pi, starts the LiDAR driver
and the viewer there, opens an SSH tunnel and opens <http://127.0.0.1:8791/> on the Mac. Ctrl-C
closes the tunnel only. The sensors keep running until:

```sh
hardware/viewer/viewer.sh stop
```

`viewer.sh status` prints whether both units run and one snapshot of the live data.
`viewer.sh watch` reopens the tunnel and the page without restarting anything.
Set `SENTINEL_VIEWER_LOCAL_PORT` if port 8791 is taken on the Mac.

## How it works

| Piece | Where | What it does |
|---|---|---|
| `sentinel-lidar` unit | Pi | the vendor `sllidar_ros2` launch, publishing `/scan` (ROS domain 42, localhost only) |
| `sensor_viewer.py` in the `sentinel-sensor-viewer` unit | Pi | subscribes to `/scan` with `rclpy`, reads the IMU with [`bno08x_i2c.py`](../imu/bno08x_i2c.py), serves the page and a live event stream on `127.0.0.1:8765` |
| `viewer.html` | browser | draws both views from the event stream |

Both units are transient `systemd-run --user` units and are not enabled at boot. The viewer
listens on loopback only; SSH carries it to the Mac. It uses the Python standard library and
the ROS installation already on the Pi, with no added packages.

The stream sends about 15 kB/s: ten small updates a second, plus each new sweep reduced to the
nearest return in each of 360 one-degree slots.

## Reading the page honestly

- **LIVE / STALE / NO LINK** come from data age. If the page stops hearing from the Pi for
  1.5 s it covers both views and says they are frozen. A sweep older than 2 s or an IMU reading
  older than 1 s is marked stale. Sensor age is measured on the Pi when each update is
  sent, so updates queued in a slow tunnel can arrive late and still read as live.
- The LiDAR arrow is the LiDAR's own 0° direction. It is not tied to the robot's front: there
  is no robot transform yet.
- The IMU block is in the sensor's own axes. "Treat this pose as level" only changes what the
  page draws.
- The IMU sends the game rotation vector (report `0x08`): gyroscope and accelerometer, no
  magnetometer. Turn is relative to the start-up pose and drifts slowly.
- "Sensor confidence" is the sensor's own accuracy flag, not a measured error.

## Checked on the hardware (2026-11-25)

With the GY-BNO080 on `i2c-0` at `0x4b` and the RPLIDAR A1M8 on its USB adapter:

- `/state` fetched through the tunnel twice, 3 s apart: IMU readings went from 1439 to 1499
  (20.0 per second, quaternion length 1.000, accuracy 3) and the sweep counter from 507 to 529
  (7.3 per second, 937 to 951 valid points, 329 to 332 of 360 slots filled, 0.21 m to 3.20 m).
- In headless Chrome the page reported `LINK OK`, `LIVE`, `LIVE` and drew both views.
- The Pi's Wi-Fi dropped repeatedly during the check (signal between -73 and -87 dBm). The page
  then showed `LINK LOST` and the frozen-data cover, as designed.

Not checked: accuracy of either sensor, the LiDAR direction against the room, IMU drift over
time, and behaviour with the robot moving.
