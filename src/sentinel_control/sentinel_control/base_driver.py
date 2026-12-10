#!/usr/bin/env python3
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger

from sentinel_control.base_core import BaseCore

TICK_PERIOD_SECONDS = 0.01
STATUS_PERIOD_SECONDS = 1.0
MEASURED_VALUES = ('track_width', 'wheel_circumference', 'counts_per_turn', 'wheel_directions')
MILLIMETRES_PER_METRE = 1000.0
MILLIVOLTS_PER_VOLT = 1000.0
COVARIANCE_SIZE = 36
COVARIANCE_X, COVARIANCE_Y, COVARIANCE_Z, COVARIANCE_ROLL, COVARIANCE_PITCH, COVARIANCE_YAW = 0, 7, 14, 21, 28, 35
NOT_MEASURED_BY_WHEELS = 1.0e6
VARIANCES = ('position_m2', 'heading_rad2', 'forward_speed_m2_s2', 'sideways_speed_m2_s2', 'turn_rate_rad2_s2')


def diagonal(values):
    covariance = [0.0] * COVARIANCE_SIZE
    for index, value in values.items():
        covariance[index] = float(value)
    return covariance


def monotonic_ms():
    return int(time.monotonic() * 1000)


class BaseDriver(Node):
    def __init__(self):
        super().__init__('sentinel_base_driver')
        self.declare_parameter('track_width_m', 0.164)
        self.declare_parameter('wheel_circumference_mm', 204.2)
        self.declare_parameter('counts_per_turn', 937)
        self.declare_parameter('max_speed_m_s', 0.3)
        self.declare_parameter('stamped_cmd_vel', True)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        for name in MEASURED_VALUES:
            self.declare_parameter('measured.' + name, False)
        self.declare_parameter('odometry_variance.position_m2', 0.01)
        self.declare_parameter('odometry_variance.heading_rad2', 0.25)
        self.declare_parameter('odometry_variance.forward_speed_m2_s2', 0.0025)
        self.declare_parameter('odometry_variance.sideways_speed_m2_s2', 0.0001)
        self.declare_parameter('odometry_variance.turn_rate_rad2_s2', 0.09)
        variance = {name: self.get_parameter('odometry_variance.' + name).value for name in VARIANCES}
        assert all(value > 0.0 for value in variance.values()), 'odometry variances must be positive'
        self.pose_covariance = diagonal({
            COVARIANCE_X: variance['position_m2'], COVARIANCE_Y: variance['position_m2'], COVARIANCE_YAW: variance['heading_rad2'],
            COVARIANCE_Z: NOT_MEASURED_BY_WHEELS, COVARIANCE_ROLL: NOT_MEASURED_BY_WHEELS, COVARIANCE_PITCH: NOT_MEASURED_BY_WHEELS})
        self.twist_covariance = diagonal({
            COVARIANCE_X: variance['forward_speed_m2_s2'], COVARIANCE_Y: variance['sideways_speed_m2_s2'],
            COVARIANCE_YAW: variance['turn_rate_rad2_s2'],
            COVARIANCE_Z: NOT_MEASURED_BY_WHEELS, COVARIANCE_ROLL: NOT_MEASURED_BY_WHEELS, COVARIANCE_PITCH: NOT_MEASURED_BY_WHEELS})
        self.unmeasured = [name for name in MEASURED_VALUES if not self.get_parameter('measured.' + name).value]
        self.core = BaseCore(
            self.get_parameter('track_width_m').value * MILLIMETRES_PER_METRE,
            self.get_parameter('wheel_circumference_mm').value,
            self.get_parameter('counts_per_turn').value,
            int(self.get_parameter('max_speed_m_s').value * MILLIMETRES_PER_METRE),
            not self.unmeasured,
        )
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.published_updates = 0
        self.commands = self.create_publisher(String, '/base/command', 10)
        self.odometry = self.create_publisher(Odometry, '/odom', 10)
        self.status = self.create_publisher(String, '/base/status', 10)
        self.battery = self.create_publisher(BatteryState, '/battery', 10)
        self.gas_pin = self.create_publisher(Int32, '/base/mq4_millivolts', 10)
        self.create_subscription(String, '/base/reply', self.on_reply, 50)
        if self.get_parameter('stamped_cmd_vel').value:
            self.create_subscription(TwistStamped, 'cmd_vel', lambda message: self.on_velocity(message.twist), 10)
        else:
            self.create_subscription(Twist, 'cmd_vel', self.on_velocity, 10)
        self.create_service(Trigger, '/base/arm', self.on_arm)
        self.create_service(Trigger, '/base/stop', self.on_stop)
        self.create_timer(TICK_PERIOD_SECONDS, self.tick)
        self.create_timer(STATUS_PERIOD_SECONDS, self.publish_status)
        if self.unmeasured:
            self.get_logger().warning('Still unmeasured: %s. Speed is limited to %d mm/s and odometry is not trustworthy.'
                                      % (', '.join(self.unmeasured), self.core.speed_limit_mm_s))

    def on_velocity(self, twist):
        self.core.set_velocity(twist.linear.x, twist.angular.z, monotonic_ms())

    def on_reply(self, message):
        self.core.on_line(message.data, monotonic_ms())
        if self.core.odometry_updates != self.published_updates:
            self.published_updates = self.core.odometry_updates
            self.publish_odometry()

    def on_arm(self, request, response):
        response.success, response.message = self.core.request_arm(monotonic_ms())
        self.get_logger().warning('Arm requested: %s' % response.message)
        return response

    def on_stop(self, request, response):
        self.core.request_stop(monotonic_ms())
        response.success, response.message = True, 'stop sent'
        self.get_logger().warning('Stop requested')
        return response

    def tick(self):
        now_ms = monotonic_ms()
        line = self.core.next_line(now_ms)
        if line is not None:
            self.commands.publish(String(data=line))
            self.core.line_sent(now_ms)

    def publish_odometry(self):
        message = Odometry()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.odom_frame
        message.child_frame_id = self.base_frame
        message.pose.pose.position.x = self.core.x_m
        message.pose.pose.position.y = self.core.y_m
        message.pose.pose.orientation.z = math.sin(self.core.heading_rad / 2.0)
        message.pose.pose.orientation.w = math.cos(self.core.heading_rad / 2.0)
        message.pose.covariance = self.pose_covariance
        message.twist.twist.linear.x = self.core.linear_m_s
        message.twist.twist.angular.z = self.core.angular_rad_s
        message.twist.covariance = self.twist_covariance
        self.odometry.publish(message)

    def publish_readings(self, reading):
        _, battery_mv, gas_pin_mv = reading
        if gas_pin_mv >= 0:
            self.gas_pin.publish(Int32(data=gas_pin_mv))
        if battery_mv < 0:
            return
        battery = BatteryState()
        battery.header.stamp = self.get_clock().now().to_msg()
        battery.voltage = battery_mv / MILLIVOLTS_PER_VOLT
        battery.current = battery.charge = battery.capacity = battery.design_capacity = battery.percentage = math.nan
        battery.temperature = math.nan
        battery.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
        battery.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        battery.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
        battery.present = True
        self.battery.publish(battery)

    @staticmethod
    def battery_text(reading):
        if not reading:
            return 'unknown'
        return reading[1] if reading[1] >= 0 else 'not_measured'

    def publish_status(self):
        core = self.core
        reading = core.reading(monotonic_ms())
        text = 'link=%s drive=%s firmware_identified=%s speed_limit_mm_s=%d unmeasured=%s battery_mv=%s fault=%s' % (
            core.link, core.drive, core.firmware_identified, core.speed_limit_mm_s,
            ','.join(self.unmeasured) or 'none', self.battery_text(reading), core.fault or 'none')
        self.status.publish(String(data=text))
        if reading:
            self.publish_readings(reading)


def main():
    rclpy.init()
    node = None
    try:
        node = BaseDriver()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except (AssertionError, ValueError) as error:
        print('Base driver stopped: %s' % error, file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
