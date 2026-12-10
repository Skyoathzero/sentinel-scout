#!/usr/bin/env python3
import json
import math
import sys
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Float32MultiArray, String

from sentinel_control.base_core import BaseCore, side_speeds_mm_s
from sentinel_control.base_driver import (
    COVARIANCE_PITCH, COVARIANCE_ROLL, COVARIANCE_X, COVARIANCE_Y, COVARIANCE_YAW, COVARIANCE_Z,
    MEASURED_VALUES, NOT_MEASURED_BY_WHEELS, diagonal)
from sentinel_description.mounts import load_mounts
from sentinel_sim.maze import wall_segments
from sentinel_sim.world import LEFT, RIGHT, World

PHYSICS_PERIOD_SECONDS = 0.02
ODOMETRY_PERIOD_SECONDS = 0.05
IMU_PERIOD_SECONDS = 0.02
STATE_PERIOD_SECONDS = 0.05
LONGEST_PHYSICS_STEP_SECONDS = 0.1
MILLIMETRES_PER_METRE = 1000.0
STANDARD_GRAVITY_M_S2 = 9.80665
STATE_BEAM_STRIDE = 6
CENTIMETRES_PER_METRE = 100.0
NO_RETURN_CM = 0


def base_parameters():
    path = Path(get_package_share_directory('sentinel_control')) / 'config' / 'base.yaml'
    with path.open() as stream:
        return yaml.safe_load(stream)['sentinel_base_driver']['ros__parameters']


def monotonic_ms():
    return int(time.monotonic() * 1000)


class MazeSim(Node):
    def __init__(self):
        super().__init__('sentinel_maze_sim')
        self.declare_parameter('seed', 7)
        self.declare_parameter('maze_columns', 6)
        self.declare_parameter('maze_rows', 6)
        self.declare_parameter('cell_size_m', 0.7)
        self.declare_parameter('extra_openings', 2)
        self.declare_parameter('firmware_acceleration_mm_s2', 1500.0)
        self.declare_parameter('command_timeout_ms', 500)
        self.declare_parameter('hold_until_released', True)
        self.declare_parameter('command_linear_acceleration_m_s2', 0.5)
        self.declare_parameter('command_angular_acceleration_rad_s2', 2.0)
        self.declare_parameter('turn_efficiency', 0.97)
        self.declare_parameter('body_radius_m', 0.13)
        self.declare_parameter('scan_bins', 1080)
        self.declare_parameter('scan_rate_hz', 6.6)
        self.declare_parameter('scan_range_min_m', 0.15)
        self.declare_parameter('scan_range_max_m', 12.0)
        self.declare_parameter('scan_noise_m', 0.008)
        self.declare_parameter('scan_dropout_fraction', 0.01)
        self.declare_parameter('gyro_noise_rad_s', 0.002)
        value = lambda name: self.get_parameter(name).value
        base = base_parameters()
        mounts = load_mounts()
        self.unmeasured = [name for name in MEASURED_VALUES if not base['measured'][name]]
        self.core = BaseCore(
            base['track_width_m'] * MILLIMETRES_PER_METRE, base['wheel_circumference_mm'], base['counts_per_turn'],
            int(base['max_speed_m_s'] * MILLIMETRES_PER_METRE), not self.unmeasured)
        self.segments = wall_segments(value('maze_columns'), value('maze_rows'), value('cell_size_m'),
                                      value('extra_openings'), value('seed'))
        self.world = World(
            self.segments, base['track_width_m'], base['wheel_circumference_mm'], base['counts_per_turn'],
            value('firmware_acceleration_mm_s2'), value('turn_efficiency'), value('body_radius_m'),
            mounts['laser']['x_m'], mounts['laser']['yaw_rad'], value('scan_bins'), value('scan_range_min_m'),
            value('scan_range_max_m'), value('scan_noise_m'), value('scan_dropout_fraction'),
            value('gyro_noise_rad_s'), value('seed'))
        self.command_timeout_ms = value('command_timeout_ms')
        self.command_acceleration = (value('command_linear_acceleration_m_s2'), value('command_angular_acceleration_rad_s2'))
        assert all(limit > 0 for limit in self.command_acceleration), 'command accelerations must be positive'
        self.smoothed_command = [0.0, 0.0]
        self.scan_period_seconds = 1.0 / value('scan_rate_hz')
        self.odom_frame = base['odom_frame']
        self.base_frame = base['base_frame']
        variance = base['odometry_variance']
        self.pose_covariance = diagonal({
            COVARIANCE_X: variance['position_m2'], COVARIANCE_Y: variance['position_m2'],
            COVARIANCE_YAW: variance['heading_rad2'], COVARIANCE_Z: NOT_MEASURED_BY_WHEELS,
            COVARIANCE_ROLL: NOT_MEASURED_BY_WHEELS, COVARIANCE_PITCH: NOT_MEASURED_BY_WHEELS})
        self.twist_covariance = diagonal({
            COVARIANCE_X: variance['forward_speed_m2_s2'], COVARIANCE_Y: variance['sideways_speed_m2_s2'],
            COVARIANCE_YAW: variance['turn_rate_rad2_s2'], COVARIANCE_Z: NOT_MEASURED_BY_WHEELS,
            COVARIANCE_ROLL: NOT_MEASURED_BY_WHEELS, COVARIANCE_PITCH: NOT_MEASURED_BY_WHEELS})
        self.target_mm_s = (0, 0)
        self.command = (0.0, 0.0)
        self.command_at_ms = None
        self.stepped_at = time.monotonic()
        self.started_at = time.monotonic()
        self.published_updates = 0
        self.last_scan = None
        self.scans_published = 0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.scan_publisher = self.create_publisher(LaserScan, '/scan', 10)
        self.odometry_publisher = self.create_publisher(Odometry, '/odom', 10)
        self.imu_publisher = self.create_publisher(Imu, '/imu/data', 10)
        self.wheel_publisher = self.create_publisher(Float32MultiArray, '/sim/wheel_speeds_mm_s', 10)
        self.state_publisher = self.create_publisher(String, '/sim/state', 10)
        self.world_publisher = self.create_publisher(String, '/sim/world', latched)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_velocity, 10)
        self.released = not value('hold_until_released')
        self.create_subscription(Bool, '/sim/released', self.on_release, 10)
        self.create_timer(PHYSICS_PERIOD_SECONDS, self.step_physics)
        self.create_timer(ODOMETRY_PERIOD_SECONDS, self.publish_odometry)
        self.create_timer(IMU_PERIOD_SECONDS, self.publish_imu)
        self.create_timer(self.scan_period_seconds, self.publish_scan)
        self.create_timer(STATE_PERIOD_SECONDS, self.publish_state)
        self.world_publisher.publish(String(data=json.dumps({
            'seed': value('seed'), 'columns': value('maze_columns'), 'rows': value('maze_rows'),
            'cell_size_m': value('cell_size_m'), 'walls': [[round(v, 4) for v in segment] for segment in self.segments],
            'body_radius_m': value('body_radius_m'), 'chassis': mounts['chassis'], 'laser': mounts['laser'],
            'speed_limit_mm_s': self.core.speed_limit_mm_s, 'unmeasured': self.unmeasured,
            'scan_range_max_m': value('scan_range_max_m'), 'beam_stride_rad': self.world.scan_angle_increment * STATE_BEAM_STRIDE,
        })))
        self.get_logger().info('Maze %dx%d, seed %d, %d wall runs. Wheel speed limit %d mm/s.' % (
            value('maze_columns'), value('maze_rows'), value('seed'), len(self.segments), self.core.speed_limit_mm_s))

    def on_release(self, message):
        self.released = self.released or message.data

    def on_velocity(self, message):
        self.command = (message.twist.linear.x, message.twist.angular.z)
        self.command_at_ms = monotonic_ms()

    def step_physics(self):
        now = time.monotonic()
        elapsed = min(now - self.stepped_at, LONGEST_PHYSICS_STEP_SECONDS)
        self.stepped_at = now
        if elapsed <= 0:
            return
        fresh = (self.released and self.command_at_ms is not None
                 and monotonic_ms() - self.command_at_ms < self.command_timeout_ms)
        wanted = self.command if fresh else (0.0, 0.0)
        for axis, limit in enumerate(self.command_acceleration):
            largest_change = limit * elapsed
            self.smoothed_command[axis] += max(-largest_change, min(largest_change, wanted[axis] - self.smoothed_command[axis]))
        linear, angular = self.smoothed_command
        self.target_mm_s = side_speeds_mm_s(linear, angular, self.core.track_width_mm, self.core.speed_limit_mm_s)
        self.world.step(self.target_mm_s[LEFT], self.target_mm_s[RIGHT], elapsed)
        self.wheel_publisher.publish(Float32MultiArray(data=[
            float(self.world.side_speed_mm_s[LEFT]), float(self.world.side_speed_mm_s[RIGHT])]))

    def publish_odometry(self):
        self.core.integrate(self.world.encoder_counts(), monotonic_ms())
        if self.core.odometry_updates == self.published_updates:
            return
        self.published_updates = self.core.odometry_updates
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
        self.odometry_publisher.publish(message)

    def publish_imu(self):
        message = Imu()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'imu_link'
        message.orientation.z = math.sin(self.world.yaw_rad / 2.0)
        message.orientation.w = math.cos(self.world.yaw_rad / 2.0)
        message.angular_velocity.z = self.world.gyro_z_rad_s()
        message.linear_acceleration.z = STANDARD_GRAVITY_M_S2
        self.imu_publisher.publish(message)

    def publish_scan(self):
        laser_pose = self.world.laser_pose()
        ranges = self.world.scan_ranges()
        message = LaserScan()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'laser'
        message.angle_min = self.world.scan_angle_min
        message.angle_max = self.world.scan_angle_min + self.world.scan_angle_increment * (self.world.scan_bins - 1)
        message.angle_increment = self.world.scan_angle_increment
        message.time_increment = 0.0
        message.scan_time = self.scan_period_seconds
        message.range_min = self.world.scan_range_min_m
        message.range_max = self.world.scan_range_max_m
        message.ranges = ranges.tolist()
        self.scan_publisher.publish(message)
        self.scans_published += 1
        sampled = ranges[::STATE_BEAM_STRIDE]
        self.last_scan = {
            'origin': [round(laser_pose[0], 3), round(laser_pose[1], 3), round(laser_pose[2], 4)],
            'ranges_cm': [int(r * CENTIMETRES_PER_METRE) if math.isfinite(r) else NO_RETURN_CM for r in sampled.tolist()],
        }

    def publish_state(self):
        world = self.world
        self.state_publisher.publish(String(data=json.dumps({
            'elapsed_s': round(time.monotonic() - self.started_at, 1),
            'pose': [round(world.x_m, 3), round(world.y_m, 3), round(world.yaw_rad, 4)],
            'wheel_mm_s': [round(world.side_speed_mm_s[LEFT], 1), round(world.side_speed_mm_s[RIGHT], 1)],
            'target_mm_s': list(self.target_mm_s),
            'encoder_counts': world.encoder_counts(),
            'blocked': world.blocked,
            'blocked_steps': world.blocked_steps,
            'travelled_m': round(world.travelled_m, 2),
            'scans': self.scans_published,
            'scan': self.last_scan,
        })))


def main():
    rclpy.init()
    node = None
    try:
        node = MazeSim()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (AssertionError, ValueError) as error:
        print('Maze simulator stopped: %s' % error, file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
