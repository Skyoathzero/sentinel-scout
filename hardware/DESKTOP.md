# Orange Pi LiDAR viewer

Open the live RViz scan view on the Mac:

<http://127.0.0.1:6085/vnc.html?autoconnect=true&resize=scale&view_only=true>

RViz runs on the Pi in a standard Xvfb display (`:99`, 1280×900) with Mesa
software rendering. On this board, RViz crashed during OGRE graphics setup on
the physical X11 session (`:0`) with HDMI disconnected. The virtual display
works without a monitor. The browser now shows this dedicated RViz display.

The [RViz configuration](lidar/scan.rviz) uses the vendor's `/scan` display and
`laser` frame, with a closer top-down camera and only the Displays panel.
Grid cells are one metre. This is the live scan, not an accumulated SLAM map.
A global TF warning is expected because the standalone driver publishes no
robot transforms; the LaserScan display itself reports OK.

The active 2026-09-22 bench session uses `/scan_calibrated` from the optional
[range-correction service](lidar/README.md#provisional-bench-range-correction).
The original `/scan` remains raw. The copied Pi `scan.rviz` selects the corrected
topic; its pre-correction backup is
`/home/orangepi/sllidar_ws/scan-raw-before-calibration-2026-09-22.rviz`.
The canonical configuration and default start instructions below still select
raw scans. Start the correction service separately when using its topic.

## Start the viewer

The standard `ros-lyrical-rviz2` and `xvfb` packages were installed on 2026-09-17.
Start the scanner separately using [the LiDAR instructions](lidar/README.md).
Copy the configuration from the Mac repository root:

```sh
rsync -a hardware/lidar/scan.rviz orangepi4pro:/home/orangepi/sllidar_ws/scan.rviz
```

In a Pi terminal, start the viewer:

```sh
mkdir -p /home/orangepi/.cache/sentinel-desktop
systemd-run --user --unit=sentinel-lidar-viewer --collect \
  --setenv=ROS_DOMAIN_ID=42 --setenv=ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  --setenv=LIBGL_ALWAYS_SOFTWARE=1 --setenv=GALLIUM_DRIVER=llvmpipe \
  /bin/bash -c '
    source /opt/ros/lyrical/setup.bash
    source /home/orangepi/sllidar_ws/install/setup.bash
    exec xvfb-run --server-num=99 \
      --auth-file=/home/orangepi/.cache/sentinel-desktop/viewer.Xauthority \
      --server-args="-screen 0 1280x900x24 -nolisten tcp" \
      rviz2 -d /home/orangepi/sllidar_ws/scan.rviz
  '
```

Once `systemctl --user status sentinel-lidar-viewer` shows RViz running, start
VNC and the web bridge using the existing extracted Ubuntu packages:

```sh
systemd-run --user --unit=sentinel-desktop-vnc --collect \
  --setenv=LD_LIBRARY_PATH=/home/orangepi/.cache/sentinel-desktop/runtime/usr/lib/aarch64-linux-gnu \
  /home/orangepi/.cache/sentinel-desktop/runtime/usr/bin/x11vnc \
  -display :99 -auth /home/orangepi/.cache/sentinel-desktop/viewer.Xauthority \
  -localhost -rfbport 5905 -forever -shared -viewonly -noclipboard -nopw -noxdamage

systemd-run --user --unit=sentinel-desktop-web --collect \
  --setenv=PYTHONPATH=/home/orangepi/.cache/sentinel-desktop/runtime/usr/lib/python3/dist-packages \
  /usr/bin/python3 -m websockify \
  --web /home/orangepi/.cache/sentinel-desktop/runtime/usr/share/novnc \
  127.0.0.1:6085 127.0.0.1:5905
```

On the Mac, open the SSH tunnel if it is not already running:

```sh
ssh -M -S /tmp/sentinel-desktop-ssh.sock -fNT \
  -o ExitOnForwardFailure=yes -o ServerAliveInterval=30 -o ServerAliveCountMax=3 \
  -L 127.0.0.1:6085:127.0.0.1:6085 orangepi4pro
```

Then open the browser link above. The viewer is view-only and clipboard transfer
is disabled. VNC and web listeners bind to loopback only; SSH carries the
connection to Mac loopback port `6085`. Xvfb disables TCP access and uses an
Xauthority cookie created by `xvfb-run`.

## Stop or restart

The three services are transient and are not enabled at boot. Closing the
browser does not stop them or the scanner. Stop the viewer session from the Mac:

```sh
ssh orangepi4pro 'systemctl --user stop sentinel-desktop-vnc sentinel-desktop-web sentinel-lidar-viewer'
ssh -S /tmp/sentinel-desktop-ssh.sock -O exit orangepi4pro
```

Stop the scanner with Ctrl-C in its launch terminal. To restart the viewer
session, repeat the start commands. If only the browser loses its connection,
check the three services and SSH tunnel before restarting them.

The extracted runtime is `/home/orangepi/.cache/sentinel-desktop/runtime`;
source `.deb` files are in the adjacent `packages/` directory. Packages came
from the configured Ubuntu repository: x11vnc 0.9.17-2, noVNC 1:1.6.0-2,
libvncserver1/libvncclient1 0.9.15+dfsg-3, and python3-websockify
0.13.0+dfsg1-2ubuntu1. These streaming packages were extracted without changing
system packages. RViz and Xvfb were installed normally with apt.
