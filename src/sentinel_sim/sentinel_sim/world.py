import math

import numpy

MILLIMETRES_PER_METRE = 1000.0
PARALLEL_EPSILON = 1.0e-12
SEGMENT_END_TOLERANCE = 1.0e-9
LEFT, RIGHT = 0, 1
WHEEL_SIDES = (LEFT, LEFT, RIGHT, RIGHT)


class World:
    def __init__(self, segments, track_width_m, wheel_circumference_mm, counts_per_turn, acceleration_mm_s2,
                 turn_efficiency, body_radius_m, laser_forward_m, laser_yaw_rad, scan_bins, scan_range_min_m,
                 scan_range_max_m, scan_noise_m, scan_dropout_fraction, gyro_noise_rad_s, seed):
        assert len(segments) > 0 and track_width_m > 0 and counts_per_turn > 0 and acceleration_mm_s2 > 0
        assert 0 < turn_efficiency <= 1.0 and scan_bins > 0 and 0 <= scan_dropout_fraction < 1.0
        walls = numpy.asarray(segments, dtype=numpy.float64)
        self.wall_start = walls[:, 0:2]
        self.wall_span = walls[:, 2:4] - walls[:, 0:2]
        self.wall_length_squared = numpy.sum(self.wall_span * self.wall_span, axis=1)
        assert numpy.all(self.wall_length_squared > 0)
        self.track_width_m = track_width_m
        self.counts_per_mm = counts_per_turn / wheel_circumference_mm
        self.acceleration_mm_s2 = acceleration_mm_s2
        self.turn_efficiency = turn_efficiency
        self.body_radius_m = body_radius_m
        self.laser_forward_m = laser_forward_m
        self.laser_yaw_rad = laser_yaw_rad
        self.scan_bins = scan_bins
        self.scan_angle_min = -math.pi
        self.scan_angle_increment = 2.0 * math.pi / scan_bins
        self.scan_range_min_m = scan_range_min_m
        self.scan_range_max_m = scan_range_max_m
        self.scan_noise_m = scan_noise_m
        self.scan_dropout_fraction = scan_dropout_fraction
        self.gyro_noise_rad_s = gyro_noise_rad_s
        self.rng = numpy.random.default_rng(seed)
        self.beam_angles = self.scan_angle_min + self.scan_angle_increment * numpy.arange(scan_bins)
        self.x_m = 0.0
        self.y_m = 0.0
        self.yaw_rad = 0.0
        self.side_speed_mm_s = [0.0, 0.0]
        self.wheel_turn_counts = [0.0, 0.0, 0.0, 0.0]
        self.yaw_rate_rad_s = 0.0
        self.forward_speed_m_s = 0.0
        self.blocked = False
        self.blocked_steps = 0
        self.travelled_m = 0.0
        assert self.clearance_m(0.0, 0.0) > body_radius_m, 'the robot starts inside a wall'

    def clearance_m(self, x_m, y_m):
        offset = numpy.array([x_m, y_m]) - self.wall_start
        along = numpy.clip(numpy.sum(offset * self.wall_span, axis=1) / self.wall_length_squared, 0.0, 1.0)
        nearest = self.wall_start + self.wall_span * along[:, None]
        return float(numpy.min(numpy.hypot(x_m - nearest[:, 0], y_m - nearest[:, 1])))

    def step(self, target_left_mm_s, target_right_mm_s, dt_s):
        assert dt_s > 0
        largest_change = self.acceleration_mm_s2 * dt_s
        for side, target in ((LEFT, target_left_mm_s), (RIGHT, target_right_mm_s)):
            change = max(-largest_change, min(largest_change, target - self.side_speed_mm_s[side]))
            self.side_speed_mm_s[side] += change
        left_m_s = self.side_speed_mm_s[LEFT] / MILLIMETRES_PER_METRE
        right_m_s = self.side_speed_mm_s[RIGHT] / MILLIMETRES_PER_METRE
        for wheel, side in enumerate(WHEEL_SIDES):
            self.wheel_turn_counts[wheel] += self.side_speed_mm_s[side] * dt_s * self.counts_per_mm
        forward_m_s = (left_m_s + right_m_s) / 2.0
        self.yaw_rate_rad_s = (right_m_s - left_m_s) / self.track_width_m * self.turn_efficiency
        turn_rad = self.yaw_rate_rad_s * dt_s
        heading = self.yaw_rad + turn_rad / 2.0
        next_x = self.x_m + forward_m_s * dt_s * math.cos(heading)
        next_y = self.y_m + forward_m_s * dt_s * math.sin(heading)
        self.yaw_rad = math.atan2(math.sin(self.yaw_rad + turn_rad), math.cos(self.yaw_rad + turn_rad))
        moving_away = self.clearance_m(next_x, next_y) >= self.clearance_m(self.x_m, self.y_m)
        self.blocked = self.clearance_m(next_x, next_y) < self.body_radius_m and not moving_away
        if self.blocked:
            self.blocked_steps += 1
            self.forward_speed_m_s = 0.0
            return
        self.travelled_m += math.hypot(next_x - self.x_m, next_y - self.y_m)
        self.x_m, self.y_m = next_x, next_y
        self.forward_speed_m_s = forward_m_s

    def encoder_counts(self):
        return [int(math.floor(count)) for count in self.wheel_turn_counts]

    def gyro_z_rad_s(self):
        return self.yaw_rate_rad_s + float(self.rng.normal(0.0, self.gyro_noise_rad_s))

    def laser_pose(self):
        return (self.x_m + self.laser_forward_m * math.cos(self.yaw_rad),
                self.y_m + self.laser_forward_m * math.sin(self.yaw_rad),
                self.yaw_rad + self.laser_yaw_rad)

    def scan_ranges(self):
        origin_x, origin_y, laser_yaw = self.laser_pose()
        angles = self.beam_angles + laser_yaw
        beam_x = numpy.cos(angles)[:, None]
        beam_y = numpy.sin(angles)[:, None]
        to_wall_x = (self.wall_start[:, 0] - origin_x)[None, :]
        to_wall_y = (self.wall_start[:, 1] - origin_y)[None, :]
        span_x = self.wall_span[:, 0][None, :]
        span_y = self.wall_span[:, 1][None, :]
        denominator = beam_x * span_y - beam_y * span_x
        crossing = numpy.abs(denominator) > PARALLEL_EPSILON
        safe = numpy.where(crossing, denominator, 1.0)
        distance = (to_wall_x * span_y - to_wall_y * span_x) / safe
        along_wall = (to_wall_x * beam_y - to_wall_y * beam_x) / safe
        hit = (crossing & (distance > 0.0)
               & (along_wall >= -SEGMENT_END_TOLERANCE) & (along_wall <= 1.0 + SEGMENT_END_TOLERANCE))
        ranges = numpy.min(numpy.where(hit, distance, numpy.inf), axis=1)
        ranges = ranges + self.rng.normal(0.0, self.scan_noise_m, self.scan_bins)
        dropped = self.rng.random(self.scan_bins) < self.scan_dropout_fraction
        outside = (ranges < self.scan_range_min_m) | (ranges > self.scan_range_max_m)
        return numpy.where(dropped | outside, numpy.inf, ranges).astype(numpy.float32)
