#!/usr/bin/env python3
import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

NEAR_LIMIT_M = 0.60
REPORT_EVERY_SCANS = 7


class NearestBearing(Node):
    def __init__(self):
        super().__init__('nearest_bearing')
        self.scans_seen = 0
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        print('Hold a flat board about 0.3 m from the robot. Ctrl-C to stop.')

    def on_scan(self, scan):
        self.scans_seen += 1
        if self.scans_seen % REPORT_EVERY_SCANS:
            return
        near = [(distance, scan.angle_min + index * scan.angle_increment)
                for index, distance in enumerate(scan.ranges)
                if math.isfinite(distance) and scan.range_min < distance < NEAR_LIMIT_M]
        if not near:
            print('nothing closer than %.2f m' % NEAR_LIMIT_M)
            return
        east = sum(math.cos(angle) / distance for distance, angle in near)
        north = sum(math.sin(angle) / distance for distance, angle in near)
        bearing = math.atan2(north, east)
        nearest = min(distance for distance, _ in near)
        print('%4d beams closer than %.2f m, nearest %.2f m, centred at %+7.1f deg in the %s frame. '
              'If that is straight ahead of the robot: laser.yaw_rad = %+.3f'
              % (len(near), NEAR_LIMIT_M, nearest, math.degrees(bearing), scan.header.frame_id, -bearing))


def main():
    rclpy.init()
    try:
        rclpy.spin(NearestBearing())
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
