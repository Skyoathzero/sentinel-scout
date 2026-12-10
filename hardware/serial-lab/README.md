# Wemos UART and ROS 2 lesson

The first goal is an actual `PONG` from the Wemos on a ROS topic. Source lives
on the Mac; the Python node runs on the Orange Pi through VS Code Remote SSH.
Keep VS Code open at the main Pi folder, `/home/orangepi/sentinel-scout-hardware`.
The firmware and bench guide are under `hardware/serial-lab`; the ROS code is
under `src/sentinel_serial`. Both paths match the Mac repository. There is no
separate top-level lab workspace.
This is a serial and SG90 learning lesson, separate from the blank rover
motor-control project. The ESP firmware now includes servo commands on D5;
only its compilation is verified. Servo power and physical motion remain
unverified. Application control belongs in `sentinel_control`; the serial
bridge forwards bounded ASCII lines without interpreting servo targets.

```text
/wemos/command -> Python node -> Pi UART7 TX -> Wemos RX
/wemos/reply   <- Python node <- Pi UART7 RX <- Wemos TX
```

The Wemos runs Arduino firmware. ROS 2 runs on the Pi. The Python node translates
between ROS `std_msgs/msg/String` messages and newline-terminated UART text.
The firmware does not implement ROS or micro-ROS.

## 1. Use the split hardware UART firmware

Upload the complete [wemos_ping.ino](wemos_ping/wemos_ping.ino) from the Mac.
Stop the ROS bridge before uploading. Its input uses UART0 in receive-only
mode, remapped with `Serial.swap()` to **GPIO13 / D7**. Replies use the
transmit-only UART1, `Serial1`, on **GPIO2 / D4**. Both run at 115200 baud.

This keeps the Pi's TX separate from the Wemos USB bridge's TX and removes
D8/GPIO15 from the physical data link. On 2026-10-01 it was found that
attaching D8 to Pi pin 10 prevented uploading, while disconnecting only that
wire restored it. GPIO15 must be low during reset; its actual voltage was not
measured. The earlier D7/D8 map is retained in the historical validation record.
The UART-only version compiled and received a real ROS PONG on 2026-10-01.
The subsequent servo firmware adds the contract below; its own upload and
physical operation are pending. Repeated reset, cold-start and upload with
all new wiring attached still need separate confirmation.

GPIO2 must be high during reset, so D4 also needs its normal boot pull-up.
It is now a serial output; do not also use it for the onboard LED. Sketch
replies go to D4, while USB still programs and powers the board and carries
the ROM boot log at 74880 baud.

Keep the bridge stopped until USB uploading has fully finished. In serial
download mode, the ESP ROM also sends binary programming traffic on GPIO2.
Starting the line-oriented bridge during upload can trip its 128-byte framing
limit. After an upload, restart the bridge rather than increasing that limit.

`setup()` starts both serial interfaces and leaves the servo unattached.
`loop()` collects complete newline-terminated commands with a 32-byte limit.
It discards invalid or oversized lines through the next newline. The input
budget keeps the servo timeout running even if data arrives continuously.

| Command | Reply and effect |
| --- | --- |
| `PING` | `PONG`; does not refresh servo activity |
| `SERVO 90` | `OK SERVO 90`; attaches D5 and sets the requested target |
| `STOP` | `STOPPED`; stops generating servo pulses |

Targets initially range from 60 to 120, using the library's 1000–2000 us pulse
mapping. This narrow bench range is provisional, not calibrated physical
degrees. Send another valid SERVO command within three seconds to retain
control; otherwise the firmware detaches and sends `TIMEOUT SERVO`.
Acknowledgements report accepted targets, not measured shaft position.
Detach stops pulses, not servo power. Malformed or out-of-range commands
return ERR and do not activate the servo or refresh its timeout.

Keep the SG90 disconnected until the firmware is uploaded and the lesson
reaches supervised motion. Its eventual signal is D5/GPIO14, ground is G/GND,
and the proposed temporary supply is the Wemos USB-fed 5V pin. Supply capacity
and behaviour under servo load are not established; a reset or brownout is a
reason to use a separately supplied regulated servo rail with common ground.

Check the actual board has the standard D1 mini D7/D4 labels before wiring;
the FTDI device detected on the Mac did not independently identify the board.

## 2. Enable the Pi UART

In the **VS Code SSH terminal on the Pi**, run:

```sh
sudo apt-get install --no-install-recommends python3-serial
sudo orangepi-config
```

Enter the sudo password in that terminal. In `orangepi-config`, use
**System -> Hardware -> uart7 -> Save**, then leave the tool. UART7's overlay
exists on this Pi but its live device-tree node was disabled on 2026-09-28.
The setting takes effect after the next boot. Do not change ttyS0, which is
the existing debug console.

## 3. Connect three signals with power removed

After saving the UART setting, shut the Pi down with `sudo poweroff`, wait for
shutdown to finish, and remove power from both boards before connecting wires.
Connect the Pi's **40-pin header**, not its separate debug-serial connector:

| Orange Pi physical header pin | Function | Wemos pin |
| --- | --- | --- |
| 8 | UART7 TX / PL6 | D7 / GPIO13, remapped RX |
| 10 | UART7 RX / PL7 | D4 / GPIO2, UART1 TX |
| 6 | Ground | G / GND |

These are **physical Pi pin numbers**, not GPIO numbers. Use the board's pin-1
mark and the manufacturer's diagram to orient the header. Do not count from
an arbitrary corner. Both boards use 3.3 V logic. Connect only the three lines
above; do not connect either board's 5 V or 3.3 V power header in this setup.
Power the Pi through its normal supply and the Wemos through its existing USB
connection. The common ground gives both serial signals the same reference.
Leave D8 disconnected. Preserve the board's D4 boot pull-up; do not connect
D4 to ground or a power output.

The Pi header has male pins, so the jumper end on the Pi must be female. The
other end must match the actual Wemos header. Leave the SG90 disconnected
while recovering the serial link; servo power and motion are separate checks.

Power the boards again, reconnect VS Code SSH, and verify:

```sh
ls -l /dev/ttyS7
python3 -c 'import serial; print(serial.__version__)'
```

If ttyS7 is absent, the UART overlay has not taken effect. Fix that before
starting the node. Serial access through `dialout` was already confirmed.

## 4. Read and run the ROS node

The node is now a proper `ament_python` package. In the main VS Code SSH folder,
open **src -> sentinel_serial -> sentinel_serial -> serial_bridge.py**. The
firmware remains under **hardware -> serial-lab -> wemos_ping**.

Source and Git records stay on the Mac. From the Mac repository root, after
committing changes:

```sh
tools/orangepi sync-layout
tools/orangepi build-layout
tools/orangepi check-layout
```

Sync refuses to overwrite Pi-side edits: preserve them back in the Mac source
before refreshing. In the VS Code SSH terminal, after UART setup:

```sh
source /opt/ros/lyrical/setup.bash
source /home/orangepi/sentinel-scout-hardware/install/setup.bash
ros2 run sentinel_serial serial_bridge
```

Or use the top-level launch file with explicit hardware access:

```sh
ros2 launch sentinel_bringup bench.launch.py enable_serial:=true serial_port:=/dev/ttyS7
```

Read the [node implementation](../../src/sentinel_serial/sentinel_serial/serial_bridge.py)
in this order:

1. `SerialBridge(Node)` names the ROS node `wemos_serial_bridge`.
2. `serial.Serial(...)` opens the port using the configured baud rate.
3. `create_subscription(...)` dispatches `/wemos/command` to `send_command`.
4. `send_command` writes `PING\n`; the newline completes the firmware command.
5. `create_timer(0.02, ...)` checks incoming bytes every 20 ms.
6. `read_replies` retains partial lines, then publishes complete received text.
7. `rclpy.spin` dispatches callbacks until Ctrl+C.

The package's `setup.py` registers the executable name used by `ros2 run`.
`package.xml` declares dependencies, and `config/serial.yaml` holds UART
settings. See [the project layout guide](../../docs/ROS2_LAYOUT.md) for the
package/build/install flow.

The node bounds outgoing ASCII frames and reply size, and stops on serial errors.
It publishes received text, never a locally invented `PONG`. It has no
angle-selection policy, encoder feedback, or automatic reconnect.

## 5. Send a ROS command and observe the real reply

Open a second SSH terminal on the Pi, source ROS, and start the observer:

```sh
source /opt/ros/lyrical/setup.bash
ros2 topic echo /wemos/reply
```

In a third SSH terminal:

```sh
source /opt/ros/lyrical/setup.bash
ros2 topic pub --once /wemos/command std_msgs/msg/String '{data: PING}'
```

The expected output in the second terminal is:

```text
data: PONG
---
```

`TX: PING` alone proves only that the node wrote bytes. A received `PONG` is
the first successful round trip. No reply is not a pass: check power, common
ground, the split UART firmware, crossed pins, and baud rate. `READY` may have
been sent before the node started and is not required for a later PING.

## Sources and verification

- Orange Pi 4 Pro A733 manual, section 3.15 (printed p. 115):
  [header diagram](../../skills/orangepi4pro-hardware/references/pinout-page-122.png)
  and 3.3 V signals. Section 3.17.5 (pp. 125-127): UART7, pins 8/10,
  overlay activation and ttyS7.
- [ESP8266 Arduino serial reference](https://arduino-esp8266.readthedocs.io/en/3.1.2/reference.html#serial):
  receive-only UART0 can be swapped to GPIO13; `Serial1` transmits on GPIO2.
- [ESP8266 boot requirements](https://docs.espressif.com/projects/esptool/en/latest/esp8266/advanced-topics/boot-mode-selection.html):
  GPIO15 must be low and GPIO2 high during reset.
- [Wemos D1 mini pin reference](https://www.wemos.cc/en/latest/d1/d1_mini_3.1.0.html#pin):
  D7 is GPIO13, D4 is GPIO2, D8 is GPIO15, and GPIO signals are 3.3 V.
- [Dated bench evidence](../../docs/validation/wemos-uart-2026-09-28.md).
- [Split UART preparation and remaining checks](../../docs/validation/wemos-uart-2026-10-01.md).
- [SG90 firmware preparation](../../docs/validation/sg90-firmware-2026-10-01.md).

Software preparation does not establish physical wiring, successful flashing,
a UART round trip, or servo motion. See the evidence for exactly what ran.
