#!/usr/bin/env python3
"""Optional bench range correction; the vendor /scan topic stays untouched."""

from copy import deepcopy
import math

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def corrected_scan(scan, offset_m):
    if not math.isfinite(offset_m):
        raise ValueError("offset_m must be finite")
    corrected = deepcopy(scan)
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
            continue
        shifted = distance + offset_m
        corrected.ranges[index] = (
            shifted if scan.range_min <= shifted <= scan.range_max else math.inf
        )
    return corrected


class RangeOffset(Node):
    def __init__(self):
        super().__init__("lidar_range_offset")
        self.offset_m = self.declare_parameter(
            "offset_m", 0.0, ParameterDescriptor(read_only=True)
        ).value
        if not math.isfinite(self.offset_m):
            raise ValueError("offset_m must be finite")
        self.publisher = self.create_publisher(LaserScan, "/scan_calibrated", 10)
        self.subscription = self.create_subscription(
            LaserScan, "/scan", self.on_scan, qos_profile_sensor_data
        )
        self.get_logger().info(
            f"Publishing /scan_calibrated with {self.offset_m:.6f} m offset; /scan is raw"
        )

    def on_scan(self, scan):
        self.publisher.publish(corrected_scan(scan, self.offset_m))


def main():
    rclpy.init()
    node = RangeOffset()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
