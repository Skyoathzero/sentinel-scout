#!/usr/bin/env python3
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCE = open(os.path.join(HERE, '..', 'sentinel_control', 'base_core.py')).read()

MUTANTS = [
    ('L1', 'ARM is sent as soon as the link answers, with no operator arm',
     "        if self.arm_requested and self.drive == DRIVE_DISARMED:\n            return LINE_ARM",
     "        if self.drive == DRIVE_DISARMED:\n            return LINE_ARM"),
    ('L1', 'ARM is repeated until it is answered',
     "        elif kind == LINE_ARM:\n            self.arm_requested = False\n            self.drive = DRIVE_ARMING",
     "        elif kind == LINE_ARM:\n            self.drive = DRIVE_ARMING"),
    ('L1', 'V lines are sent whenever the link answers',
     "        if self.drive == DRIVE_ARMED and self.due(LINE_VELOCITY, V_PERIOD_MS, now_ms):",
     "        if self.due(LINE_VELOCITY, V_PERIOD_MS, now_ms):"),
    ('L1', 'an operator arm is accepted for an unidentified controller',
     "        if not self.firmware_identified:\n            return False,", "        if False:\n            return False,"),
    ('L1', 'any firmware version counts as identified',
     "banner.group(1) == FIRMWARE_NAME and banner.group(2) == FIRMWARE_VERSION", "banner.group(1) == FIRMWARE_NAME"),
    ('L1', 'OK ARM arms even when no ARM is outstanding',
     "            if self.outstanding == LINE_ARM and self.drive == DRIVE_ARMING:\n                self.drive = DRIVE_ARMED",
     "            if True:\n                self.drive = DRIVE_ARMED"),
    ('L2', 'an EVT line is ignored',
     "        if text.startswith('EVT'):\n            self.disarm(text)\n            return",
     "        if text.startswith('EVT'):\n            return"),
    ('L2', 'an ERR line does not disarm',
     "            self.outstanding = None\n            self.disarm(text)\n            self.stop_pending = True",
     "            self.outstanding = None\n            self.stop_pending = True"),
    ('L2', 'an ERR line is not followed by STOP',
     "            self.outstanding = None\n            self.disarm(text)\n            self.stop_pending = True",
     "            self.outstanding = None\n            self.disarm(text)"),
    ('L2', 'a controller restart keeps the armed state',
     "            self.disarm('the controller restarted')\n", ""),
    ('L2', 'a reply timeout while armed is ignored',
     "        if was_active:\n            self.disarm('no reply to %s' % silent_line)\n            self.stop_pending = True",
     "        if False:\n            self.disarm('no reply to %s' % silent_line)\n            self.stop_pending = True"),
    ('L2', 'an operator stop keeps the operator arm',
     "        self.drive = DRIVE_DISARMED\n        self.arm_requested = False", "        self.drive = DRIVE_DISARMED"),
    ('L2', 'an operator stop does not send STOP',
     "        self.disarm('stopped by the operator')\n        self.stop_pending = True", "        self.disarm('stopped by the operator')"),
    ('L3', 'the speed limit is not applied',
     "    if largest > speed_limit_mm_s:", "    if largest > 100000:"),
    ('L4', 'an old command keeps driving',
     "            fresh = self.command_at_ms is not None and now_ms - self.command_at_ms < CMD_VEL_TIMEOUT_MS",
     "            fresh = self.command_at_ms is not None"),
    ('L4', 'a command that is not a number is passed on',
     "    if not (math.isfinite(linear_m_s) and math.isfinite(angular_rad_s)):\n        return 0, 0",
     "    if not math.isfinite(angular_rad_s):\n        return 0, 0\n    if not math.isfinite(linear_m_s):\n        return int(speed_limit_mm_s), int(speed_limit_mm_s)"),
    ('L5', 'left and right are swapped',
     "    left, right = forward - half_turn, forward + half_turn", "    left, right = forward + half_turn, forward - half_turn"),
    ('L5', 'each side is clamped on its own, changing the turn',
     "        left, right = left * speed_limit_mm_s / largest, right * speed_limit_mm_s / largest",
     "        left, right = max(-speed_limit_mm_s, min(speed_limit_mm_s, left)), max(-speed_limit_mm_s, min(speed_limit_mm_s, right))"),
    ('L5', 'unmeasured values do not lower the speed limit',
     "self.speed_limit_mm_s = max_speed_mm_s if all_measured else min(max_speed_mm_s, CALIBRATION_SPEED_MM_S)", "self.speed_limit_mm_s = max_speed_mm_s"),
    ('L6', 'the commanded speed moves the pose',
     "        self.command_at_ms = now_ms\n", "        self.command_at_ms = now_ms\n        self.x_m += self.command[0] * 0.00001\n"),
    ('L6', 'the first counts after start move the pose',
     "        if previous is None:\n            return", "        if previous is None:\n            previous, previous_at_ms = [0, 0, 0, 0], now_ms"),
    ('L6', 'a controller restart keeps the old starting counts',
     "            self.outstanding = None\n            self.baseline_counts = None", "            self.outstanding = None"),
    ('L6', 'a count jump is integrated',
     "        if any(abs(delta) > MAX_COUNT_JUMP for delta in deltas):", "        if False:"),
    ('L6', 'the turn uses the wrong sign',
     "        turn_rad = (right_mm - left_mm) / self.track_width_mm", "        turn_rad = (left_mm - right_mm) / self.track_width_mm"),
    ('L6', 'only the front wheels are counted',
     "        left_mm = (deltas[0] + deltas[1]) / 2.0 * self.mm_per_count", "        left_mm = deltas[0] * self.mm_per_count"),
    ('L7', 'lines are sent while one is outstanding',
     "        if self.outstanding is not None:\n            return None\n        if self.link != LINK_READY:", "        if self.link != LINK_READY:"),
    ('L7', 'the encoder poll ignores its period',
     "        if self.due(LINE_ENCODERS, E_PERIOD_MS, now_ms):", "        if True:"),
    ('L7', 'a reply never times out',
     "        if self.outstanding is None or now_ms - self.outstanding_at_ms < REPLY_TIMEOUT_MS:\n            return", "        if True:\n            return"),
    ('L1', 'a version 1 controller, which has no soft start, is accepted',
     "banner.group(1) == FIRMWARE_NAME and banner.group(2) == FIRMWARE_VERSION", "banner.group(1) == FIRMWARE_NAME and banner.group(2) in ('1', FIRMWARE_VERSION)"),
    ('L3', 'the core sends BRAKE when it has no fresh command',
     "            left, right = self.command if fresh else (0, 0)\n", "            left, right = self.command if fresh else (0, 0)\n            if not fresh:\n                return 'BRAKE'\n"),
    ('L3', 'the core sends an open-loop PWM line instead of the status poll',
     "        if self.handed_out == LINE_VELOCITY:", "        if self.handed_out == LINE_STATUS:\n            return 'PWM 30 30 500'\n        if self.handed_out == LINE_VELOCITY:"),
    ('L7', 'the status poll is sent ahead of a due speed command',
     "        if self.drive == DRIVE_ARMED and self.due(LINE_VELOCITY, V_PERIOD_MS, now_ms):",
     "        if self.drive == DRIVE_ARMED and self.due(LINE_STATUS, S_PERIOD_MS, now_ms):\n            return LINE_STATUS\n        if self.drive == DRIVE_ARMED and self.due(LINE_VELOCITY, V_PERIOD_MS, now_ms):"),
    ('L7', 'the status poll ignores its period',
     "        if self.due(LINE_STATUS, S_PERIOD_MS, now_ms):", "        if True:"),
    ('L8', 'a status reply moves the pose',
     "                self.status_at_ms = now_ms\n", "                self.status_at_ms = now_ms\n                self.x_m += 0.001\n"),
    ('L8', 'a status reply that reports a running mode marks the core armed',
     "                self.status_at_ms = now_ms\n", "                self.status_at_ms = now_ms\n                if self.status_reading[0] != 0:\n                    self.drive = DRIVE_ARMED\n"),
    ('L8', 'a stale reading is still offered',
     "        if self.status_reading is None or now_ms - self.status_at_ms >= STATUS_STALE_MS:", "        if self.status_reading is None:"),
    ('L8', 'a controller restart keeps the old reading',
     "            self.baseline_counts = None\n            self.status_reading = None", "            self.baseline_counts = None"),
    ('L8', 'a status line with trailing junk is accepted',
     "mq_mv=(-?\\d{1,7})$')", "mq_mv=(-?\\d{1,7})')"),
    ('L8', 'a status reply answers whatever line is outstanding',
     "                self.answered(LINE_STATUS)", "                self.outstanding = None"),
]


def main():
    all_rejected = True
    for law, what, old, new in MUTANTS:
        assert SOURCE.count(old) == 1, 'mutant target not found exactly once: ' + what
        mutant_dir = tempfile.mkdtemp()
        with open(os.path.join(mutant_dir, 'base_core.py'), 'w') as handle:
            handle.write(SOURCE.replace(old, new))
        run = subprocess.run(
            [sys.executable, os.path.join(HERE, 'check_laws.py'), '--core-dir', mutant_dir, '--depth', '3', '--random-events', '300000'],
            capture_output=True, text=True)
        shutil.rmtree(mutant_dir)
        first_line = (run.stderr.strip().splitlines() or ['(no message)'])[0]
        blamed_laws = first_line.split(' violated')[0].split('/')
        if run.returncode == 0:
            print('%s  SURVIVED   %s' % (law, what))
            all_rejected = False
        elif law not in blamed_laws:
            print('%s  WRONG LAW  %-62s -> %s' % (law, what, first_line[:110]))
            all_rejected = False
        else:
            print('%s  rejected   %-62s -> %s' % (law, what, first_line[:110]))
    print('ALL %d PLANTED BUGS REJECTED BY THEIR OWN LAW' % len(MUTANTS) if all_rejected else 'SOME PLANTED BUGS WERE NOT REJECTED BY THEIR LAW')
    return 0 if all_rejected else 1


if __name__ == '__main__':
    sys.exit(main())
