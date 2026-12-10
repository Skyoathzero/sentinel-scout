#!/usr/bin/env python3
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from sentinel_imu import bno08x_core as core
from sentinel_imu.bno08x_i2c import Bno08xPort, monotonic_ms

MICROSECONDS_PER_SECOND = 1000000
POLL_PERIOD_SECONDS = 0.004
MAX_TRANSFERS_PER_POLL = 8
VECTOR_FRESH_MS = 200
ERROR_LOG_PERIOD_SECONDS = 5.0
NO_ESTIMATE = -1.0


def diagonal_covariance(diagonal):
    x, y, z = diagonal
    return [float(x), 0.0, 0.0, 0.0, float(y), 0.0, 0.0, 0.0, float(z)]


class ImuNode(Node):
    def __init__(self):
        super().__init__('sentinel_imu')
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('orientation_covariance_diagonal', [0.0, 0.0, 0.0])
        self.declare_parameter('angular_velocity_covariance_diagonal', [0.0, 0.0, 0.0])
        self.declare_parameter('linear_acceleration_covariance_diagonal', [0.0, 0.0, 0.0])
        self.frame_id = self.get_parameter('frame_id').value
        rate_hz = self.get_parameter('rate_hz').value
        if not 1.0 <= rate_hz <= 100.0:
            raise ValueError('rate_hz must be between 1 and 100, got %r' % rate_hz)
        interval_us = int(MICROSECONDS_PER_SECOND / rate_hz)
        self.covariance = {
            'orientation': diagonal_covariance(self.get_parameter('orientation_covariance_diagonal').value),
            'angular_velocity': diagonal_covariance(self.get_parameter('angular_velocity_covariance_diagonal').value),
            'linear_acceleration': diagonal_covariance(self.get_parameter('linear_acceleration_covariance_diagonal').value),
        }
        self.port = Bno08xPort((
            (core.REPORT_GAME_ROTATION_VECTOR, interval_us),
            (core.REPORT_GYROSCOPE, interval_us),
            (core.REPORT_ACCELEROMETER, interval_us),
        ))
        self.latest_vector = {}
        self.publisher = self.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)
        self.timer = self.create_timer(POLL_PERIOD_SECONDS, self.poll)
        self.get_logger().info('Reading BNO08x at 0x%02x on %s, publishing /imu/data in frame %s at %.0f Hz'
                               % (self.port.address, self.port.bus_path, self.frame_id, rate_hz))

    def poll(self):
        try:
            for _ in range(MAX_TRANSFERS_PER_POLL):
                readings = self.port.step()
                if readings is None:
                    return
                for reading in readings:
                    self.accept(reading)
        except OSError as error:
            self.get_logger().warning('IMU bus error: %s' % error, throttle_duration_sec=ERROR_LOG_PERIOD_SECONDS)

    def accept(self, reading):
        if reading.report_id != core.REPORT_GAME_ROTATION_VECTOR:
            self.latest_vector[reading.report_id] = (reading.values, monotonic_ms())
            return
        message = Imu()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frame_id
        (message.orientation.x, message.orientation.y,
         message.orientation.z, message.orientation.w) = reading.values
        message.orientation_covariance = self.covariance['orientation']
        self.fill_vector(message.angular_velocity, 'angular_velocity', core.REPORT_GYROSCOPE, message)
        self.fill_vector(message.linear_acceleration, 'linear_acceleration', core.REPORT_ACCELEROMETER, message)
        self.publisher.publish(message)

    def fill_vector(self, target, field, report_id, message):
        covariance = list(self.covariance[field])
        latest = self.latest_vector.get(report_id)
        if latest is not None and monotonic_ms() - latest[1] <= VECTOR_FRESH_MS:
            target.x, target.y, target.z = latest[0]
        else:
            covariance[0] = NO_ESTIMATE
        setattr(message, field + '_covariance', covariance)


def main():
    rclpy.init()
    node = None
    try:
        node = ImuNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError) as error:
        print('IMU node stopped: %s' % error, file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.port.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
