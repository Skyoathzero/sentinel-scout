#!/usr/bin/env python3
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, Int32, String

from sentinel_gas import gas_core

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class GasNode(Node):
    def __init__(self):
        super().__init__('sentinel_gas')
        values = {}
        for name, default in vars(gas_core.Calibration()).items():
            self.declare_parameter(name, default)
            values[name] = type(default)(self.get_parameter(name).value)
        self.calibration = gas_core.Calibration(**values)
        self.reading = self.create_publisher(Float32, '/gas/ppm', 10)
        self.status = self.create_publisher(String, '/gas/status', LATCHED)
        self.status.publish(String(data=gas_core.status_text(self.calibration)))
        self.create_subscription(Int32, '/base/mq4_millivolts', self.on_millivolts, 10)
        self.get_logger().info('Gas sensor: %s. No ppm is published unless it is installed and calibrated.'
                               % gas_core.status_text(self.calibration))

    def on_millivolts(self, message):
        value = gas_core.ppm(self.calibration, message.data)
        if value is not None:
            self.reading.publish(Float32(data=float(value)))


def main():
    rclpy.init()
    node = None
    try:
        node = GasNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
