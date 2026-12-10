import math
import re

FIRMWARE_NAME = 'sentinel_motor'
FIRMWARE_VERSION = '2'
FIRMWARE_DUTY_FULL_SCALE = 1023
FIRMWARE_STALL_GUARD_DUTY = 600
HARD_DUTY_CEILING = 563
OPEN_LOOP_FEED_FORWARD_THOUSANDTHS = 1000
OPEN_LOOP_GAINS_LINE = 'K 0 0 %d' % OPEN_LOOP_FEED_FORWARD_THOUSANDTHS

LINE_STOP = 'STOP'
LINE_ARM = 'ARM'
LINE_GAINS = 'G'
LINE_ENCODERS = 'E'
LINE_VELOCITY = 'V'

VELOCITY_PERIOD_MS = 100
ENCODER_PERIOD_MS = 100
REPLY_TIMEOUT_MS = 300
BOOT_TIMEOUT_MS = 6000
WHEEL_SPEED_STALE_MS = 300
MEASURED_SPEED_STALE_MS = 500
MAX_COUNT_JUMP = 5000
SMALLEST_SPEED_GAIN = 1.0
LARGEST_SPEED_GAIN = 3.0

LINK_BOOTING = 'booting'
LINK_SETTING_GAINS = 'setting open-loop gains'
LINK_CHECKING_GAINS = 'checking gains'
LINK_READY = 'ready'
LINK_REFUSED = 'refused'
DRIVE_DISARMED = 'disarmed'
DRIVE_ARMING = 'arming'
DRIVE_ARMED = 'armed'

BANNER = re.compile(r'^READY (\S+) (\S+)')
GAINS_REPLY = re.compile(r'^G kp=(\d+) ki=(\d+) kff=(\d+) cpr=(\d+)$')
ENCODER_REPLY = re.compile(r'^E (-?\d{1,10}) (-?\d{1,10}) (-?\d{1,10}) (-?\d{1,10})$')


class MirrorCore:
    def __init__(self, standstill_duty, duty_per_mm_s, max_duty, min_speed_mm_s, mm_per_count,
                 encoder_forward_sign, speed_gain, started_at_ms):
        assert 0 <= standstill_duty < max_duty <= HARD_DUTY_CEILING < FIRMWARE_STALL_GUARD_DUTY
        assert duty_per_mm_s >= 0 and min_speed_mm_s > 0 and mm_per_count > 0
        assert len(encoder_forward_sign) == 4 and all(sign in (-1, 1) for sign in encoder_forward_sign)
        self.standstill_duty = standstill_duty
        self.duty_per_mm_s = duty_per_mm_s
        self.max_duty = max_duty
        self.min_speed_mm_s = min_speed_mm_s
        self.mm_per_count = mm_per_count
        self.encoder_forward_sign = list(encoder_forward_sign)
        self.speed_gain = SMALLEST_SPEED_GAIN
        self.set_speed_gain(speed_gain)
        self.link = LINK_BOOTING
        self.drive = DRIVE_DISARMED
        self.fault = None
        self.boot_started_at_ms = started_at_ms
        self.arm_requested = False
        self.stop_pending = False
        self.handed_out = None
        self.outstanding = None
        self.outstanding_at_ms = None
        self.last_sent_at_ms = {LINE_VELOCITY: None, LINE_ENCODERS: None}
        self.wheel_speed_mm_s = (0.0, 0.0)
        self.wheel_speed_at_ms = None
        self.commanded_duty = (0, 0)
        self.counts = None
        self.counts_at_ms = None
        self.measured_mm_s = [0.0, 0.0, 0.0, 0.0]
        self.lost_replies = 0
        self.lines_sent = 0
        self.armed_count = 0

    def set_speed_gain(self, gain):
        if math.isfinite(gain):
            self.speed_gain = max(SMALLEST_SPEED_GAIN, min(LARGEST_SPEED_GAIN, float(gain)))

    def duty_for_speed(self, speed_mm_s):
        magnitude = abs(speed_mm_s)
        if not math.isfinite(magnitude) or magnitude < self.min_speed_mm_s:
            return 0
        duty = min(self.standstill_duty + self.duty_per_mm_s * magnitude * self.speed_gain, float(self.max_duty))
        signed = int(math.copysign(round(duty), speed_mm_s))
        assert abs(signed) <= self.max_duty
        return signed

    def set_wheel_speeds(self, left_mm_s, right_mm_s, now_ms):
        self.wheel_speed_mm_s = (left_mm_s, right_mm_s)
        self.wheel_speed_at_ms = now_ms

    def request_arm(self):
        if self.link != LINK_READY:
            return False, 'the controller is %s' % self.link
        if self.stop_pending:
            return False, 'a stop is still being sent'
        if self.drive != DRIVE_DISARMED:
            return False, 'already %s' % self.drive
        self.arm_requested = True
        self.fault = None
        return True, 'arming'

    def request_stop(self):
        self.disarm('stopped by the operator')
        self.stop_pending = True

    def disarm(self, reason):
        if self.drive != DRIVE_DISARMED or self.arm_requested:
            self.fault = reason
        self.drive = DRIVE_DISARMED
        self.arm_requested = False
        self.commanded_duty = (0, 0)

    def expire_reply(self, now_ms):
        if self.outstanding is None or now_ms - self.outstanding_at_ms < REPLY_TIMEOUT_MS:
            return
        self.outstanding = None
        self.lost_replies += 1

    def due(self, kind, period_ms, now_ms):
        last = self.last_sent_at_ms[kind]
        return last is None or now_ms - last >= period_ms

    def velocity_line(self, now_ms):
        fresh = self.wheel_speed_at_ms is not None and now_ms - self.wheel_speed_at_ms < WHEEL_SPEED_STALE_MS
        left, right = self.wheel_speed_mm_s if fresh else (0.0, 0.0)
        self.commanded_duty = (self.duty_for_speed(left), self.duty_for_speed(right))
        return '%s %d %d' % (LINE_VELOCITY, self.commanded_duty[0], self.commanded_duty[1])

    def choose_line(self, now_ms):
        if self.stop_pending:
            return LINE_STOP
        if self.outstanding is not None:
            return None
        if self.link == LINK_BOOTING:
            if self.fault is None and now_ms - self.boot_started_at_ms >= BOOT_TIMEOUT_MS:
                self.fault = 'no READY banner from the controller'
            return None
        if self.link == LINK_SETTING_GAINS:
            return OPEN_LOOP_GAINS_LINE
        if self.link == LINK_CHECKING_GAINS:
            return LINE_GAINS
        if self.link != LINK_READY:
            return None
        if self.arm_requested and self.drive == DRIVE_DISARMED:
            return LINE_ARM
        if self.drive == DRIVE_ARMED and self.due(LINE_VELOCITY, VELOCITY_PERIOD_MS, now_ms):
            return LINE_VELOCITY
        if self.due(LINE_ENCODERS, ENCODER_PERIOD_MS, now_ms):
            return LINE_ENCODERS
        return None

    def next_line(self, now_ms):
        self.expire_reply(now_ms)
        self.handed_out = self.choose_line(now_ms)
        if self.handed_out == LINE_VELOCITY:
            return self.velocity_line(now_ms)
        return self.handed_out

    def line_sent(self, now_ms):
        kind = self.handed_out
        self.handed_out = None
        if kind is None:
            return
        self.lines_sent += 1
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
        banner = BANNER.match(text)
        if banner:
            self.disarm('the controller restarted')
            self.outstanding = None
            self.counts = None
            identified = banner.group(1) == FIRMWARE_NAME and banner.group(2) == FIRMWARE_VERSION
            self.link = LINK_SETTING_GAINS if identified else LINK_REFUSED
            if not identified:
                self.fault = 'unexpected firmware: %s' % text
            return
        if text.startswith('EVT'):
            self.disarm(text)
            return
        if text.startswith('ERR'):
            self.outstanding = None
            if self.link in (LINK_SETTING_GAINS, LINK_CHECKING_GAINS):
                self.link = LINK_REFUSED
                self.fault = 'the controller refused the open-loop gains: %s' % text
                return
            self.disarm(text)
            self.stop_pending = True
            return
        if text == 'OK K':
            if self.outstanding == OPEN_LOOP_GAINS_LINE:
                self.link = LINK_CHECKING_GAINS
            self.answered(OPEN_LOOP_GAINS_LINE)
        elif text == 'OK ARM':
            if self.outstanding == LINE_ARM and self.drive == DRIVE_ARMING:
                self.drive = DRIVE_ARMED
                self.armed_count += 1
                self.last_sent_at_ms[LINE_VELOCITY] = None
            self.answered(LINE_ARM)
        elif text == 'OK STOP':
            self.answered(LINE_STOP)
        elif text == 'OK':
            self.answered(LINE_VELOCITY)
        else:
            gains = GAINS_REPLY.match(text)
            counts = ENCODER_REPLY.match(text)
            if gains:
                self.answered(LINE_GAINS)
                self.accept_gains(*(int(group) for group in gains.groups()[:3]))
            elif counts:
                self.answered(LINE_ENCODERS)
                self.measure([int(group) for group in counts.groups()], now_ms)

    def accept_gains(self, kp, ki, kff):
        if self.link != LINK_CHECKING_GAINS:
            return
        if (kp, ki, kff) == (0, 0, OPEN_LOOP_FEED_FORWARD_THOUSANDTHS):
            self.link = LINK_READY
            return
        self.link = LINK_REFUSED
        self.fault = 'gains are kp=%d ki=%d kff=%d, not open loop' % (kp, ki, kff)

    def measure(self, counts, now_ms):
        previous, previous_at_ms = self.counts, self.counts_at_ms
        self.counts, self.counts_at_ms = counts, now_ms
        if previous is None or now_ms <= previous_at_ms:
            return
        deltas = [now - before for now, before in zip(counts, previous)]
        if any(abs(delta) > MAX_COUNT_JUMP for delta in deltas):
            return
        elapsed_s = (now_ms - previous_at_ms) / 1000.0
        self.measured_mm_s = [delta * sign * self.mm_per_count / elapsed_s
                              for delta, sign in zip(deltas, self.encoder_forward_sign)]

    def snapshot(self, now_ms):
        measured_fresh = self.counts_at_ms is not None and now_ms - self.counts_at_ms < MEASURED_SPEED_STALE_MS
        return {
            'link': self.link,
            'drive': self.drive,
            'fault': self.fault,
            'duty': list(self.commanded_duty),
            'duty_percent': [round(100.0 * duty / FIRMWARE_DUTY_FULL_SCALE, 1) for duty in self.commanded_duty],
            'max_duty_percent': round(100.0 * self.max_duty / FIRMWARE_DUTY_FULL_SCALE, 1),
            'wheel_mm_s': [round(speed, 1) for speed in self.wheel_speed_mm_s],
            'speed_gain': round(self.speed_gain, 2),
            'speed_gain_range': [SMALLEST_SPEED_GAIN, LARGEST_SPEED_GAIN],
            'measured_mm_s': [round(speed, 1) for speed in self.measured_mm_s] if measured_fresh else None,
            'counts': self.counts,
            'lost_replies': self.lost_replies,
            'lines_sent': self.lines_sent,
            'armed_count': self.armed_count,
        }
