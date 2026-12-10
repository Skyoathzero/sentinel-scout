# Bringup configuration

`ports.yaml` holds the serial devices of the ESP32 and the LiDAR adapter, named by USB socket.
Both adapters are CP2102 chips with the same serial number, so names by id cannot tell them
apart. Found on the robot on 2026-12-03; they change if a plug moves to another socket.

Device paths and chosen configuration files belong here or in launch arguments, not in Python
constants. No default may arm the base or activate Nav2.
