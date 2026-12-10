import math
import re

FIRMWARE_NAME = 'sentinel_motor'
FIRMWARE_VERSION = '2'
FIRMWARE_SPEED_LIMIT_MM_S = 600
CALIBRATION_SPEED_MM_S = 150
MAX_LINE_CHARACTERS = 32

PING_PERIOD_MS = 1000
V_PERIOD_MS = 100
E_PERIOD_MS = 50
S_PERIOD_MS = 1000
STATUS_STALE_MS = 3000
REPLY_TIMEOUT_MS = 300
CMD_VEL_TIMEOUT_MS = 500
MAX_COUNT_JUMP = 5000
MILLIMETRES_PER_METRE = 1000.0

LINK_UNKNOWN = 'unknown'
LINK_READY = 'ready'
DRIVE_DISARMED = 'disarmed'
DRIVE_ARMING = 'arming'
DRIVE_ARMED = 'armed'

LINE_PING = 'PING'
LINE_ARM = 'ARM'
LINE_STOP = 'STOP'
LINE_ENCODERS = 'E'
LINE_VELOCITY = 'V'
LINE_STATUS = 'S'

ENCODER_REPLY = re.compile(r'^E (-?\d{1,10}) (-?\d{1,10}) (-?\d{1,10}) (-?\d{1,10})$')
BANNER = re.compile(r'^READY (\S+) (\S+)')
STATUS_REPLY = re.compile(r'^S mode=(\d) vbat_mv=(-?\d{1,7}) mq_mv=(-?\d{1,7})$')


def side_speeds_mm_s(linear_m_s, angular_rad_s, track_width_mm, speed_limit_mm_s):
    if not (math.isfinite(linear_m_s) and math.isfinite(angular_rad_s)):
        return 0, 0
    forward = linear_m_s * MILLIMETRES_PER_METRE
    half_turn = angular_rad_s * track_width_mm / 2.0
    left, right = forward - half_turn, forward + half_turn
    largest = max(abs(left), abs(right))
    if largest > speed_limit_mm_s:
        left, right = left * speed_limit_mm_s / largest, right * speed_limit_mm_s / largest
    return int(math.trunc(left)), int(math.trunc(right))


class BaseCore:
    def __init__(self, track_width_mm, wheel_circumference_mm, counts_per_turn, max_speed_mm_s, all_measured):
        assert track_width_mm > 0 and wheel_circumference_mm > 0 and counts_per_turn > 0
        assert 0 < max_speed_mm_s <= FIRMWARE_SPEED_LIMIT_MM_S
        self.track_width_mm = float(track_width_mm)
        self.mm_per_count = wheel_circumference_mm / float(counts_per_turn)
        self.speed_limit_mm_s = max_speed_mm_s if all_measured else min(max_speed_mm_s, CALIBRATION_SPEED_MM_S)
        self.link = LINK_UNKNOWN
        self.drive = DRIVE_DISARMED
        self.firmware_identified = False
        self.arm_requested = False
        self.stop_pending = False
        self.handed_out = None
        self.outstanding = None
        self.outstanding_at_ms = None
        self.last_sent_at_ms = {LINE_PING: None, LINE_VELOCITY: None, LINE_ENCODERS: None, LINE_STATUS: None}
        self.command = (0, 0)
        self.command_at_ms = None
        self.baseline_counts = None
        self.counts_at_ms = None
        self.x_m = 0.0
        self.y_m = 0.0
        self.heading_rad = 0.0
        self.linear_m_s = 0.0
        self.angular_rad_s = 0.0
        self.odometry_updates = 0
        self.rejected_count_jumps = 0
        self.status_reading = None
        self.status_at_ms = None
        self.fault = None

    def set_velocity(self, linear_m_s, angular_rad_s, now_ms):
        self.command = side_speeds_mm_s(linear_m_s, angular_rad_s, self.track_width_mm, self.speed_limit_mm_s)
        self.command_at_ms = now_ms

    def request_arm(self, now_ms):
        self.expire_reply(now_ms)
        if not self.firmware_identified:
            return False, 'the controller has not announced itself as %s %s; press EN on the ESP32' % (FIRMWARE_NAME, FIRMWARE_VERSION)
        if self.link != LINK_READY:
            return False, 'the controller is not answering'
        if self.stop_pending:
            return False, 'a stop is still being sent'
        if self.drive != DRIVE_DISARMED:
            return False, 'already %s' % self.drive
        self.arm_requested = True
        self.fault = None
        return True, 'arming'

    def reading(self, now_ms):
        if self.status_reading is None or now_ms - self.status_at_ms >= STATUS_STALE_MS:
            return None
        return self.status_reading

    def request_stop(self, now_ms):
        self.disarm('stopped by the operator')
        self.stop_pending = True

    def disarm(self, reason):
        if self.drive != DRIVE_DISARMED or self.arm_requested:
            self.fault = reason
        self.drive = DRIVE_DISARMED
        self.arm_requested = False

    def expire_reply(self, now_ms):
        if self.outstanding is None or now_ms - self.outstanding_at_ms < REPLY_TIMEOUT_MS:
            return
        was_active = self.drive != DRIVE_DISARMED or self.arm_requested
        silent_line = self.outstanding
        self.outstanding = None
        self.link = LINK_UNKNOWN
        if was_active:
            self.disarm('no reply to %s' % silent_line)
            self.stop_pending = True

    def due(self, kind, period_ms, now_ms):
        last = self.last_sent_at_ms[kind]
        return last is None or now_ms - last >= period_ms

    def next_line(self, now_ms):
        self.expire_reply(now_ms)
        self.handed_out = self.choose_line(now_ms)
        if self.handed_out == LINE_VELOCITY:
            fresh = self.command_at_ms is not None and now_ms - self.command_at_ms < CMD_VEL_TIMEOUT_MS
            left, right = self.command if fresh else (0, 0)
            return '%s %d %d' % (LINE_VELOCITY, left, right)
        return self.handed_out

    def choose_line(self, now_ms):
        if self.stop_pending:
            return LINE_STOP
        if self.outstanding is not None:
            return None
        if self.link != LINK_READY:
            return LINE_PING if self.due(LINE_PING, PING_PERIOD_MS, now_ms) else None
        if self.arm_requested and self.drive == DRIVE_DISARMED:
            return LINE_ARM
        if self.drive == DRIVE_ARMED and self.due(LINE_VELOCITY, V_PERIOD_MS, now_ms):
            return LINE_VELOCITY
        if self.due(LINE_ENCODERS, E_PERIOD_MS, now_ms):
            return LINE_ENCODERS
        if self.due(LINE_STATUS, S_PERIOD_MS, now_ms):
            return LINE_STATUS
        return None

    def line_sent(self, now_ms):
        kind = self.handed_out
        self.handed_out = None
        if kind is None:
            return
        self.outstanding = kind
        self.outstanding_at_ms = now_ms
        if kind in self.last_sent_at_ms:
            self.last_sent_at_ms[kind] = now_ms
        if kind == LINE_STOP:
            self.stop_pending = False
        elif kind == LINE_ARM:
            self.arm_requested = False
            self.drive = DRIVE_ARMING

    def answered(self, kind):
        if self.outstanding == kind:
            self.outstanding = None

    def on_line(self, text, now_ms):
        self.expire_reply(now_ms)
        banner = BANNER.match(text)
        if banner:
            self.firmware_identified = banner.group(1) == FIRMWARE_NAME and banner.group(2) == FIRMWARE_VERSION
            self.disarm('the controller restarted')
            self.link = LINK_READY
            self.outstanding = None
            self.baseline_counts = None
            self.status_reading = None
            return
        if text.startswith('EVT'):
            self.disarm(text)
            return
        if text.startswith('ERR'):
            self.outstanding = None
            self.disarm(text)
            self.stop_pending = True
            return
        if text == 'PONG':
            if self.outstanding == LINE_PING:
                self.link = LINK_READY
            self.answered(LINE_PING)
        elif text == 'OK ARM':
            if self.outstanding == LINE_ARM and self.drive == DRIVE_ARMING:
                self.drive = DRIVE_ARMED
                self.last_sent_at_ms[LINE_VELOCITY] = None
            self.answered(LINE_ARM)
        elif text == 'OK STOP':
            self.answered(LINE_STOP)
        elif text == 'OK':
            self.answered(LINE_VELOCITY)
        else:
            counts = ENCODER_REPLY.match(text)
            status = STATUS_REPLY.match(text)
            if counts:
                self.answered(LINE_ENCODERS)
                self.integrate([int(group) for group in counts.groups()], now_ms)
            elif status:
                self.answered(LINE_STATUS)
                self.status_reading = tuple(int(group) for group in status.groups())
                self.status_at_ms = now_ms

    def integrate(self, counts, now_ms):
        previous, previous_at_ms = self.baseline_counts, self.counts_at_ms
        self.baseline_counts, self.counts_at_ms = counts, now_ms
        if previous is None:
            return
        deltas = [now - before for now, before in zip(counts, previous)]
        if any(abs(delta) > MAX_COUNT_JUMP for delta in deltas):
            self.rejected_count_jumps += 1
            self.linear_m_s = self.angular_rad_s = 0.0
            return
        left_mm = (deltas[0] + deltas[1]) / 2.0 * self.mm_per_count
        right_mm = (deltas[2] + deltas[3]) / 2.0 * self.mm_per_count
        distance_m = (left_mm + right_mm) / 2.0 / MILLIMETRES_PER_METRE
        turn_rad = (right_mm - left_mm) / self.track_width_mm
        self.x_m += distance_m * math.cos(self.heading_rad + turn_rad / 2.0)
        self.y_m += distance_m * math.sin(self.heading_rad + turn_rad / 2.0)
        self.heading_rad += turn_rad
        elapsed_s = (now_ms - previous_at_ms) / 1000.0
        if elapsed_s > 0:
            self.linear_m_s = distance_m / elapsed_s
            self.angular_rad_s = turn_rad / elapsed_s
        self.odometry_updates += 1
