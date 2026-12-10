# sentinel_serial

This package owns serial transport. Its first executable, `serial_bridge`, is
the Wemos bench transport. It subscribes to `/wemos/command` and publishes
received text on `/wemos/reply`; both use `std_msgs/msg/String`.

The transport forwards a nonempty line of at most 32 printable ASCII
characters and adds one newline. Embedded newlines/control characters and
non-ASCII payloads are rejected. It does not interpret servo angles or select
application commands: that policy belongs in `sentinel_control` and the ESP.

- `sentinel_serial/serial_bridge.py`: node implementation.
- `setup.py`: registers the `serial_bridge` executable.
- `package.xml`: declares ROS and Python serial dependencies.
- `config/serial.yaml`: port and baud rate.
- `launch/serial.launch.py`: starts the node with a selectable port.
- `test/test_serial_bridge.py`: installed-executable integration test with a
  pseudo-terminal peer, not a physical Wemos.

After building and sourcing the workspace:

```sh
ros2 run sentinel_serial serial_bridge --ros-args -p port:=/dev/ttyS7
# Or use the parameter file through launch:
ros2 launch sentinel_serial serial.launch.py port:=/dev/ttyS7
```

With `hold_in_reset_until_listened_to: true` the bridge opens the port with RTS asserted, which
holds an ESP32 development board in reset, and releases it as soon as something subscribes to
the reply topic. The board then boots with its listener in place, so its start-up banner is
never missed. The base driver launch uses this; the Wemos bench does not.

These commands open the selected serial port. System Python needs
`python3-serial`; device setup and firmware are in
[the bench guide](../../hardware/serial-lab/README.md). The eventual motor
protocol is still undefined and must not be inferred from this text demo.
