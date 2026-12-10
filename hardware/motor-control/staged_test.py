#!/usr/bin/env python3
import argparse
import datetime
import fcntl
import json
import os
import select
import signal
import statistics
import struct
import sys
import termios
import time
import traceback

EXPECTED_BANNER = 'READY sentinel_motor 2 (disarmed)'
BAUD = termios.B115200
MAX_LINE = 32
WHEEL_NAMES = {1: 'M1 front left', 2: 'M2 rear left', 3: 'M3 front right', 4: 'M4 rear right'}
WHEELS = (1, 2, 3, 4)
LEFT_WHEELS = (1, 2)
FIRMWARE_STALL_DUTY_PERCENT = 59
HIGHEST_DUTY_THIS_SCRIPT_SENDS = 50
FIRMWARE_LONGEST_OPEN_LOOP_MS = 5000
FIRMWARE_BRAKE_HOLD_MS = 500
WHEEL_CIRCUMFERENCE_MM = 204.2

BOOT_WAIT_S = 4.0
MANUAL_RESET_WAIT_S = 20.0
REPLY_WAIT_S = 1.0
RESET_PULSE_S = 0.1
STANDBY_WATCH_S = 3.0
STANDBY_WATCH_SAMPLES = 10
TB6612_STBY_LOW_MAX_V = 0.8

DRIVER_BURST_MS = 1200
DUTY_LADDER_STEP = 5
MOVED_MIN_COUNTS = 60
STILL_MAX_COUNTS = 20
STOP_TEST_SPIN_UP_S = 1.5
STOP_TEST_REST_S = 0.8
STOP_TEST_REPEATS = 3
STOP_TEST_EXTRA_DUTY = 10
STOP_DISTANCE_NOISE_COUNTS = 10

ENCODER_BURST_MS = 1500
PHASE_MIN_EDGES = 30
PHASE_ABSOLUTE_TOLERANCE = 4
PHASE_RELATIVE_TOLERANCE = 0.02
DOUBLE_STEP_RELATIVE_TOLERANCE = 0.01

RPM_FIRST_SAMPLE_S = 1.5
RPM_SECOND_SAMPLE_S = 4.5
RPM_DISCREPANCY_PASS_PERCENT = 5.0
CPR_PLAUSIBLE_RANGE = (100, 5000)

COMBINED_STEADY_AFTER_S = 1.0
COMBINED_STATUS_PERIOD_S = 0.5
COMBINED_LAST_STATUS_BEFORE_END_S = 1.0
COMBINED_MIN_SPEED_MM_S = 20
COMBINED_SLOW_WHEEL_FRACTION = 0.5
SECONDS_PER_MINUTE = 60.0
RESTART_MARKERS = ('BOOT ', 'READY ', 'rst:', 'ets ', 'Brownout', 'Guru Meditation', 'Rebooting')


class TestAborted(Exception):
    pass


class OperatorInput:
    def __init__(self):
        self.fd = sys.stdin.fileno()
        self.pending = b''

    def line_waiting(self):
        return b'\n' in self.pending

    def readline(self):
        while not self.line_waiting():
            chunk = os.read(self.fd, 4096)
            if not chunk:
                raise TestAborted('operator input closed')
            self.pending += chunk
        raw, self.pending = self.pending.split(b'\n', 1)
        return raw.decode('utf-8', 'replace').strip()


OPERATOR = OperatorInput()
OPERATOR_PRESSED_ENTER = object()


class SerialLink:
    def __init__(self, path):
        self.path = path
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            os.close(self.fd)
            raise TestAborted('%s is in use by another program (stop the ROS base driver first)' % path)
        fcntl.ioctl(self.fd, termios.TIOCEXCL)
        attributes = termios.tcgetattr(self.fd)
        attributes[0] = 0
        attributes[1] = 0
        attributes[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attributes[3] = 0
        attributes[4] = BAUD
        attributes[5] = BAUD
        attributes[6][termios.VMIN] = 0
        attributes[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attributes)
        self.pending = b''
        self.transcript = []
        self.started = time.monotonic()

    def _modem_line(self, bit, asserted):
        request = termios.TIOCMBIS if asserted else termios.TIOCMBIC
        fcntl.ioctl(self.fd, request, struct.pack('I', bit))

    def reset_board(self):
        self._modem_line(termios.TIOCM_DTR, False)
        self._modem_line(termios.TIOCM_RTS, True)
        time.sleep(RESET_PULSE_S)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.pending = b''
        self._modem_line(termios.TIOCM_RTS, False)

    def _note(self, direction, text):
        self.transcript.append({'t': round(time.monotonic() - self.started, 3), 'dir': direction, 'text': text})

    def send(self, *lines):
        for line in lines:
            assert len(line) <= MAX_LINE, line
            self._note('tx', line)
        os.write(self.fd, ''.join(line + '\n' for line in lines).encode('ascii'))

    def read_line(self, deadline, watch_operator=False):
        while True:
            if b'\n' in self.pending:
                raw, self.pending = self.pending.split(b'\n', 1)
                text = raw.decode('latin-1').strip('\r')
                printable = ''.join(ch if ' ' <= ch <= '~' else '?' for ch in text)
                self._note('rx', printable)
                return printable
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            if watch_operator and OPERATOR.line_waiting():
                return OPERATOR_PRESSED_ENTER
            watched = [self.fd] + ([OPERATOR.fd] if watch_operator else [])
            readable, _, _ = select.select(watched, [], [], remaining)
            if watch_operator and OPERATOR.fd in readable:
                return OPERATOR_PRESSED_ENTER
            if self.fd in readable:
                self.pending += os.read(self.fd, 4096)

    def close(self):
        os.close(self.fd)


class Report:
    def __init__(self):
        self.checks = []
        self.notes = []

    def add(self, stage, name, outcome, measured='', expected=''):
        assert outcome in ('PASS', 'FAIL', 'SKIP', 'INFO'), outcome
        self.checks.append({'stage': stage, 'check': name, 'outcome': outcome,
                            'measured': str(measured), 'expected': str(expected)})
        print('  [%s] %s%s%s' % (outcome, name, ('  -> ' + str(measured)) if str(measured) else '',
                                 ('   (want ' + str(expected) + ')') if str(expected) else ''))

    def verdict(self, stage, name, passed, measured='', expected=''):
        self.add(stage, name, 'PASS' if passed else 'FAIL', measured, expected)
        return passed

    def note(self, text):
        self.notes.append(text)
        print('  NOTE: ' + text)

    def failures(self, stage=None):
        return [c for c in self.checks if c['outcome'] == 'FAIL' and (stage is None or c['stage'] == stage)]


class Controller:
    def __init__(self, link, report):
        self.link = link
        self.report = report
        self.events = []
        self.telemetry = []
        self.collect_telemetry = False

    def _classify(self, line):
        if line.startswith('EVT '):
            self.events.append(line)
            return None
        if line.startswith('T ') and len(line.split()) == 10:
            if self.collect_telemetry:
                self.telemetry.append((time.monotonic(), [int(v) for v in line.split()[1:]]))
            return None
        if line.startswith(RESTART_MARKERS):
            raise TestAborted('the ESP32 restarted in the middle of the test (%s): supply dip, loop watchdog or reset button' % line)
        return line

    def reply(self, wait_s=REPLY_WAIT_S):
        deadline = time.monotonic() + wait_s
        while True:
            line = self.link.read_line(deadline)
            if line is None:
                raise TestAborted('no reply from the ESP32 within %.1f s' % wait_s)
            answer = self._classify(line)
            if answer is not None:
                return answer

    def ask(self, line):
        self.link.send(line)
        return self.reply()

    def expect(self, line, wanted_prefix):
        answer = self.ask(line)
        if not answer.startswith(wanted_prefix):
            raise TestAborted("sent '%s', expected '%s...', got '%s'" % (line, wanted_prefix, answer))
        return answer

    def stop_quietly(self):
        try:
            self.link.send('STOP', 'T 0')
            time.sleep(0.2)
        except OSError:
            pass

    def encoder_counts(self):
        return [int(v) for v in self.expect('E', 'E ').split()[1:]]

    def phase_counters(self, wheel):
        fields = dict(part.split('=') for part in self.expect('Q %d' % wheel, 'Q ').split()[2:])
        return {name: int(value) for name, value in fields.items()}

    def outputs(self):
        answer = self.expect('I', 'I ')
        head, pwm_text = answer.split(' pwm=')
        fields = dict(part.split('=') for part in head.split()[1:])
        return {'stby': int(fields['stby']), 'stby_pad': int(fields['stby_pad']), 'brake': int(fields['brake']),
                'in_pads': fields['in_pads'], 'pwm': [int(v) for v in pwm_text.split()], 'text': answer}

    def status(self):
        fields = dict(part.split('=') for part in self.expect('S', 'S ').split()[1:])
        return {name: int(value) for name, value in fields.items()}

    def settings(self):
        fields = dict(part.split('=') for part in self.expect('G', 'G ').split()[1:])
        return {name: int(value) for name, value in fields.items()}

    def take_events(self):
        taken, self.events = self.events, []
        return taken

    def wait_for_event(self, wanted, wait_s, stop_on_enter=True):
        deadline = time.monotonic() + wait_s
        while True:
            if self.events:
                event = self.events.pop(0)
                if event == wanted:
                    return
                raise TestAborted("expected '%s' but the controller reported '%s'" % (wanted, event))
            line = self.link.read_line(deadline, watch_operator=stop_on_enter)
            if line is OPERATOR_PRESSED_ENTER:
                OPERATOR.readline()
                raise TestAborted('operator pressed Enter: stopped')
            if line is None:
                raise TestAborted("no '%s' within %.1f s" % (wanted, wait_s))
            leftover = self._classify(line)
            if leftover is not None:
                raise TestAborted("unexpected line while waiting for '%s': %s" % (wanted, leftover))

    def pause_listening(self, seconds):
        deadline = time.monotonic() + seconds
        while True:
            line = self.link.read_line(deadline, watch_operator=True)
            if line is OPERATOR_PRESSED_ENTER:
                OPERATOR.readline()
                raise TestAborted('operator pressed Enter: stopped')
            if line is None:
                return
            leftover = self._classify(line)
            if leftover is not None:
                raise TestAborted('unexpected line: %s' % leftover)
            if self.events:
                raise TestAborted('the controller reported %s' % self.events[0])

    def start_single_wheel(self, wheel, percent, run_ms):
        assert abs(percent) <= HIGHEST_DUTY_THIS_SCRIPT_SENDS and run_ms <= FIRMWARE_LONGEST_OPEN_LOOP_MS
        self.expect('ARM', 'OK ARM')
        self.expect('M %d %d %d' % (wheel, percent, run_ms), 'OK M')

    def start_all_wheels(self, left_percent, right_percent, run_ms):
        assert max(abs(left_percent), abs(right_percent)) <= HIGHEST_DUTY_THIS_SCRIPT_SENDS
        assert run_ms <= FIRMWARE_LONGEST_OPEN_LOOP_MS
        self.expect('ARM', 'OK ARM')
        self.expect('PWM %d %d %d' % (left_percent, right_percent, run_ms), 'OK PWM')

    def single_wheel_burst(self, wheel, percent, run_ms):
        self.expect('Z', 'OK Z')
        self.start_single_wheel(wheel, percent, run_ms)
        self.pause_listening(run_ms / 2000.0)
        outputs_mid_run = self.outputs()
        self.wait_for_event('EVT DONE', run_ms / 1000.0 + REPLY_WAIT_S)
        self.pause_listening(STOP_TEST_REST_S)
        return self.encoder_counts(), outputs_mid_run


def prompt(text):
    sys.stdout.write(text)
    sys.stdout.flush()
    return OPERATOR.readline()


def prompt_choice(text, choices):
    while True:
        answer = prompt('%s [%s] ' % (text, '/'.join(choices))).lower()
        if answer in choices:
            return answer


def prompt_number(text):
    while True:
        answer = prompt(text + ' (blank = not measured) ')
        if answer == '':
            return None
        try:
            return float(answer)
        except ValueError:
            print('  not a number')


def confirm_powered_setup(controller, report, stage, arguments):
    print('\nThis stage powers the motors. Before it starts:')
    print('  - the robot is on a stand and all four wheels or hubs turn freely in the air')
    print('  - the E-stop is released and within reach')
    print('  - the battery is on')
    print('  - nothing is running on the ROS side that talks to this ESP32')
    print('While a motor runs, pressing Enter stops it at once. The E-stop always works.')
    if prompt('Type YES to continue: ') != 'YES':
        raise TestAborted('operator did not confirm the powered setup')
    battery_mv = controller.status()['vbat_mv']
    if battery_mv < 0:
        report.add(stage, 'battery voltage before powering motors', 'SKIP',
                   'this board has no battery sense wire: the supply is not watched, the operator is the only check')
        print('  WARNING: the controller cannot measure the battery. Nothing stops this test if the supply sags.')
        return battery_mv
    in_range = arguments.min_battery_mv <= battery_mv <= arguments.max_battery_mv
    report.verdict(stage, 'battery voltage before powering motors', in_range, '%d mV' % battery_mv,
                   '%d to %d mV' % (arguments.min_battery_mv, arguments.max_battery_mv))
    if not in_range:
        raise TestAborted('battery reads %d mV: off, flat, or the divider on VP is wrong' % battery_mv)
    return battery_mv


def boot_lines_after_reset(link):
    link.reset_board()
    lines = []
    deadline = time.monotonic() + BOOT_WAIT_S
    while True:
        line = link.read_line(deadline)
        if line is None:
            return lines, False
        lines.append(line)
        if line.startswith('READY '):
            return lines, True


def boot_lines_after_manual_reset(link):
    print('  No boot message after an automatic reset. Press the EN button on the ESP32 now.')
    lines = []
    deadline = time.monotonic() + MANUAL_RESET_WAIT_S
    while True:
        line = link.read_line(deadline)
        if line is None:
            return lines, False
        lines.append(line)
        if line.startswith('READY '):
            return lines, True


def stage_1_boot(controller, report, arguments):
    stage = 'Stage 1 boot'
    print('\n=== Stage 1: boot validation (no motor power needed) ===')
    link = controller.link
    started = time.monotonic()
    lines, ready = boot_lines_after_reset(link)
    if not ready:
        lines, ready = boot_lines_after_manual_reset(link)
    boot_seconds = time.monotonic() - started
    banner = lines[-1] if ready else '(none)'
    report.verdict(stage, 'ESP32 boots and prints its banner', ready, banner, EXPECTED_BANNER)
    if not ready or banner != EXPECTED_BANNER:
        if ready:
            report.add(stage, 'firmware is sentinel_motor version 2', 'FAIL', banner, EXPECTED_BANNER)
        raise TestAborted('this port does not run sentinel_motor version 2: flash it first (see README.md)')
    report.add(stage, 'time from reset to banner', 'INFO', '%.2f s' % boot_seconds)

    boot_steps = [line for line in lines if line.startswith('BOOT ')]
    step_names = [line.split()[2] for line in boot_steps if len(line.split()) > 2]
    report.verdict(stage, 'boot log shows the four bring-up steps in order',
                   step_names == ['drivers_off', 'pwm_zero', 'encoders_on', 'loop_watchdog_on'],
                   ' '.join(step_names), 'drivers_off pwm_zero encoders_on loop_watchdog_on')
    report.verdict(stage, 'STBY pad is low at every boot step',
                   bool(boot_steps) and all(' stby_pad=0 ' in line for line in boot_steps),
                   '%d of %d steps low' % (sum(' stby_pad=0 ' in line for line in boot_steps), len(boot_steps)))
    report.verdict(stage, 'direction pads are low at every boot step',
                   bool(boot_steps) and all(' in_pads=0000 ' in line for line in boot_steps))
    report.verdict(stage, 'all four PWM channels read 0 at every boot step',
                   bool(boot_steps) and all(line.endswith(' pwm=0 0 0 0') for line in boot_steps))

    sent = time.monotonic()
    pong = controller.ask('PING')
    report.verdict(stage, 'serial link answers PING', pong == 'PONG', '%s in %.0f ms' % (pong, (time.monotonic() - sent) * 1000), 'PONG')

    mode = controller.status()['mode']
    report.verdict(stage, 'controller reports disarmed', mode == 0, 'mode=%d' % mode, 'mode=0')
    outputs = controller.outputs()
    all_off = (outputs['stby'] == 0 and outputs['stby_pad'] == 0 and outputs['brake'] == 0
               and outputs['in_pads'] == '0000' and outputs['pwm'] == [0, 0, 0, 0])
    report.verdict(stage, 'outputs after boot: STBY low, directions low, PWM 0', all_off, outputs['text'])

    refused = {}
    for line in ('V 100 100', 'RUN 100 100 500', 'PWM 20 20 500', 'M 1 20 500', 'BRAKE'):
        refused[line] = controller.ask(line)
    report.verdict(stage, 'motion commands are refused while disarmed',
                   all(answer == 'ERR DISARMED' for answer in refused.values()),
                   ', '.join('%s -> %s' % item for item in refused.items()), 'ERR DISARMED for each')

    still_low = 0
    for _ in range(STANDBY_WATCH_SAMPLES):
        outputs = controller.outputs()
        still_low += int(outputs['stby_pad'] == 0 and outputs['pwm'] == [0, 0, 0, 0] and outputs['in_pads'] == '0000')
        time.sleep(STANDBY_WATCH_S / STANDBY_WATCH_SAMPLES)
    report.verdict(stage, 'STBY stays low and PWM stays 0 for %.0f s with no ARM' % STANDBY_WATCH_S,
                   still_low == STANDBY_WATCH_SAMPLES, '%d of %d samples' % (still_low, STANDBY_WATCH_SAMPLES))

    status = controller.status()
    report.add(stage, 'battery reading', 'INFO', '%d mV' % status['vbat_mv'] if status['vbat_mv'] >= 0 else 'no battery sense wire on this board')
    report.add(stage, 'MQ-4 reading', 'INFO', '%d mV' % status['mq_mv'] if status['mq_mv'] >= 0 else 'no MQ-4 fitted')

    if arguments.skip_meter:
        report.add(stage, 'STBY at the TB6612 pin stays low through resets (multimeter)', 'SKIP', 'skipped by --skip-meter')
        return
    print('\n  Meter check: put a multimeter (DC volts) between the STBY pin of a TB6612 and GND.')
    print('  The ESP32 will now be reset three times. Watch the highest voltage on the meter.')
    prompt('  Press Enter when the probes are in place. ')
    for _ in range(3):
        lines, ready = boot_lines_after_reset(link)
        if not ready:
            raise TestAborted('the ESP32 did not come back after a reset')
    highest_v = prompt_number('  Highest voltage seen on STBY, in volts')
    if highest_v is None:
        report.add(stage, 'STBY at the TB6612 pin stays low through resets (multimeter)', 'SKIP', 'not measured')
    else:
        report.verdict(stage, 'STBY at the TB6612 pin stays low through resets (multimeter)',
                       highest_v <= TB6612_STBY_LOW_MAX_V, '%.2f V' % highest_v, 'at most %.1f V' % TB6612_STBY_LOW_MAX_V)


def expected_single_wheel_pads(wheel, pads):
    left, right = pads[:2], pads[2:]
    driven, idle = (left, right) if wheel in LEFT_WHEELS else (right, left)
    return driven in ('10', '01') and idle == '00'


def direction_advice(wheel, seen, counts, commanded_forward):
    turned_as_commanded = (seen == 'f') == commanded_forward
    counted_as_commanded = (counts > 0) == commanded_forward
    if seen == 'n':
        return 'wheel did not turn: check the motor wires on terminal pins 1 and 6, the driver output and fuse'
    if abs(counts) < MOVED_MIN_COUNTS:
        return 'wheel turns but its encoder does not count: Stage 3 shows which phase is missing'
    if turned_as_commanded and counted_as_commanded:
        return ''
    if turned_as_commanded:
        return 'wheel turns the right way but counts the wrong way: flip ENC_SIGN[%d] in sentinel_motor.ino' % (wheel - 1)
    if counted_as_commanded:
        return 'wheel turns the wrong way and its encoder agrees with the command: swap M+ and M- of this motor and flip ENC_SIGN[%d]' % (wheel - 1)
    return 'wheel turns the wrong way: swap M+ and M- of this motor (if both wheels of the side do it, flip SIDE_FWD_IN1_HIGH for the side instead)'


def lowest_duty_that_moves(controller, wheel, sign, arguments):
    duty = arguments.duty
    while True:
        counts, outputs = controller.single_wheel_burst(wheel, sign * duty, DRIVER_BURST_MS)
        if abs(counts[wheel - 1]) >= MOVED_MIN_COUNTS or duty + DUTY_LADDER_STEP > arguments.max_duty:
            return duty, counts, outputs
        print('    no motion seen by the encoder at %d %%, trying %d %%' % (duty, duty + DUTY_LADDER_STEP))
        duty += DUTY_LADDER_STEP


def measure_stop_distance(controller, wheel, duty, stop_command):
    distances = []
    for _ in range(STOP_TEST_REPEATS):
        controller.expect('Z', 'OK Z')
        controller.start_single_wheel(wheel, duty, FIRMWARE_LONGEST_OPEN_LOOP_MS)
        controller.pause_listening(STOP_TEST_SPIN_UP_S)
        controller.link.send('E', stop_command)
        counts_reply = controller.reply()
        if not counts_reply.startswith('E '):
            raise TestAborted("'E' answered '%s'" % counts_reply)
        counts_at_stop = [int(v) for v in counts_reply.split()[1:]]
        acknowledged = controller.reply()
        if acknowledged != 'OK ' + stop_command:
            raise TestAborted("'%s' answered '%s'" % (stop_command, acknowledged))
        outputs_right_after = controller.outputs()
        if stop_command == 'BRAKE':
            controller.wait_for_event('EVT DONE', FIRMWARE_BRAKE_HOLD_MS / 1000.0 + REPLY_WAIT_S)
        controller.pause_listening(STOP_TEST_REST_S)
        counts_at_rest = controller.encoder_counts()
        distances.append((abs(counts_at_rest[wheel - 1] - counts_at_stop[wheel - 1]), outputs_right_after))
    return distances


def stage_2_drivers(controller, report, arguments):
    stage = 'Stage 2 drivers'
    print('\n=== Stage 2: driver validation, one motor at a time at low PWM ===')
    confirm_powered_setup(controller, report, stage, arguments)
    working_duty = arguments.working_duty
    for wheel in WHEELS:
        name = WHEEL_NAMES[wheel]
        for commanded_forward in (True, False):
            word = 'forward' if commanded_forward else 'reverse'
            sign = 1 if commanded_forward else -1
            print('\n  %s, %s:' % (name, word))
            duty, counts, outputs = lowest_duty_that_moves(controller, wheel, sign, arguments)
            working_duty[wheel] = max(working_duty[wheel], duty)
            own = counts[wheel - 1]
            others = [counts[other - 1] for other in WHEELS if other != wheel]
            pwm_only_this_wheel = outputs['pwm'][wheel - 1] > 0 and all(
                outputs['pwm'][other - 1] == 0 for other in WHEELS if other != wheel)
            report.verdict(stage, '%s %s: only its PWM channel is active, drivers enabled' % (name, word),
                           pwm_only_this_wheel and outputs['stby_pad'] == 1 and expected_single_wheel_pads(wheel, outputs['in_pads']),
                           outputs['text'])
            report.verdict(stage, '%s %s: no other encoder moved' % (name, word),
                           all(abs(value) <= STILL_MAX_COUNTS for value in others), 'others %s' % others,
                           'each within %d counts' % STILL_MAX_COUNTS)
            seen = prompt_choice('    Which way did %s turn? f = forward, b = backward, n = not at all' % name, ('f', 'b', 'n'))
            advice = direction_advice(wheel, seen, own, commanded_forward)
            turned_right_way = (seen == 'f') == commanded_forward and seen != 'n'
            report.verdict(stage, '%s turns %s at %d %% duty (operator saw it)' % (name, word, duty), turned_right_way,
                           {'f': 'forward', 'b': 'backward', 'n': 'no motion'}[seen], word)
            report.add(stage, '%s %s: encoder count after %.1f s' % (name, word, DRIVER_BURST_MS / 1000.0), 'INFO', own)
            if advice:
                report.note('%s %s: %s' % (name, word, advice))

        stop_duty = min(arguments.max_duty, working_duty[wheel] + STOP_TEST_EXTRA_DUTY)
        print('\n  %s, stop and brake from %d %% duty:' % (name, stop_duty))
        coast = measure_stop_distance(controller, wheel, stop_duty, 'STOP')
        brake = measure_stop_distance(controller, wheel, stop_duty, 'BRAKE')
        stop_outputs_off = all(o['stby_pad'] == 0 and o['pwm'] == [0, 0, 0, 0] and o['in_pads'] == '0000' for _, o in coast)
        brake_outputs_on = all(o['brake'] == 1 and o['stby_pad'] == 1 and o['pwm'] == [0, 0, 0, 0] and o['in_pads'] == '1111'
                               for _, o in brake)
        report.verdict(stage, '%s STOP: drivers in standby at once (STBY low, PWM 0)' % name, stop_outputs_off, coast[-1][1]['text'])
        report.verdict(stage, '%s BRAKE: both direction pins high, PWM 0, drivers enabled' % name, brake_outputs_on, brake[-1][1]['text'])
        after_brake = controller.outputs()
        report.verdict(stage, '%s after the brake hold: disarmed, STBY low' % name,
                       after_brake['stby_pad'] == 0 and after_brake['brake'] == 0 and controller.status()['mode'] == 0,
                       after_brake['text'])
        coast_counts = statistics.median(distance for distance, _ in coast)
        brake_counts = statistics.median(distance for distance, _ in brake)
        report.add(stage, '%s counts until rest after STOP (coast)' % name, 'INFO',
                   'median %d of %s' % (coast_counts, [distance for distance, _ in coast]))
        report.add(stage, '%s counts until rest after BRAKE' % name, 'INFO',
                   'median %d of %s' % (brake_counts, [distance for distance, _ in brake]))
        report.add(stage, '%s brake stops shorter than coast' % name, 'INFO',
                   'yes, by %d counts' % (coast_counts - brake_counts) if brake_counts < coast_counts - STOP_DISTANCE_NOISE_COUNTS
                   else 'no clear difference (a geared motor with no wheel load stops almost at once either way)')


def stage_3_encoders(controller, report, arguments):
    stage = 'Stage 3 encoders'
    print('\n=== Stage 3: encoder validation, each motor rotated on its own ===')
    confirm_powered_setup(controller, report, stage, arguments)
    for wheel in WHEELS:
        name = WHEEL_NAMES[wheel]
        signed_counts = {}
        for commanded_forward in (True, False):
            word = 'forward' if commanded_forward else 'reverse'
            sign = 1 if commanded_forward else -1
            counts, _ = controller.single_wheel_burst(wheel, sign * arguments.working_duty[wheel], ENCODER_BURST_MS)
            phases = controller.phase_counters(wheel)
            own = counts[wheel - 1]
            signed_counts[commanded_forward] = own
            edges = phases['a'] + phases['b']
            tolerance = max(PHASE_ABSOLUTE_TOLERANCE, PHASE_RELATIVE_TOLERANCE * max(edges, 1))
            report.verdict(stage, '%s %s: count changes' % (name, word), abs(own) >= MOVED_MIN_COUNTS, own,
                           'at least %d counts' % MOVED_MIN_COUNTS)
            report.verdict(stage, '%s %s: phase A toggles' % (name, word), phases['a'] >= PHASE_MIN_EDGES, '%d edges' % phases['a'],
                           'at least %d' % PHASE_MIN_EDGES)
            report.verdict(stage, '%s %s: phase B toggles' % (name, word), phases['b'] >= PHASE_MIN_EDGES, '%d edges' % phases['b'],
                           'at least %d' % PHASE_MIN_EDGES)
            report.verdict(stage, '%s %s: phases A and B see the same number of edges' % (name, word),
                           abs(phases['a'] - phases['b']) <= tolerance, 'A %d, B %d' % (phases['a'], phases['b']),
                           'within %d' % tolerance)
            report.verdict(stage, '%s %s: every edge counted in one direction (A and B are 90 degrees apart)' % (name, word),
                           abs(abs(own) - edges) <= tolerance, 'count %d, edges %d' % (own, edges), 'equal within %d' % tolerance)
            report.verdict(stage, '%s %s: no invalid double steps' % (name, word),
                           phases['bad'] <= max(PHASE_ABSOLUTE_TOLERANCE, DOUBLE_STEP_RELATIVE_TOLERANCE * max(edges, 1)),
                           '%d' % phases['bad'])
            others = [counts[other - 1] for other in WHEELS if other != wheel]
            report.verdict(stage, '%s %s: the other three encoders stay still' % (name, word),
                           all(abs(value) <= STILL_MAX_COUNTS for value in others), 'others %s' % others)
            if phases['a'] >= PHASE_MIN_EDGES and phases['b'] < PHASE_MIN_EDGES:
                report.note('%s: phase B is dead. Check its wire (terminal pin for encoder B) and its 10k pull-up.' % name)
            if phases['b'] >= PHASE_MIN_EDGES and phases['a'] < PHASE_MIN_EDGES:
                report.note('%s: phase A is dead. Check its wire (terminal pin for encoder A) and its 10k pull-up.' % name)
            if edges < PHASE_MIN_EDGES:
                report.note('%s: no encoder edges at all. Check encoder power (3V3, GND) and that the motor turned.' % name)
        forward, reverse = signed_counts[True], signed_counts[False]
        report.verdict(stage, '%s direction detection: forward counts up, reverse counts down' % name,
                       forward >= MOVED_MIN_COUNTS and reverse <= -MOVED_MIN_COUNTS, 'forward %d, reverse %d' % (forward, reverse))
    stage_failures = report.failures(stage)
    report.verdict(stage, 'all four encoder channels work', not stage_failures, '%d failed checks' % len(stage_failures))


def parse_physical_measurement(text):
    text = text.strip().lower()
    if text == '':
        return None
    try:
        return text[-1], float(text[:-1])
    except ValueError:
        return 'invalid', 0.0


def stage_4_rpm(controller, report, arguments):
    stage = 'Stage 4 RPM'
    print('\n=== Stage 4: RPM validation and counts per output-shaft turn ===')
    confirm_powered_setup(controller, report, stage, arguments)
    firmware_cpr = controller.settings()['cpr']
    report.add(stage, 'counts per turn the firmware assumes', 'INFO', firmware_cpr)
    print('\n  Put a tape mark on each wheel or hub and a fixed pointer next to it.')
    calibrated = {}
    for wheel in WHEELS:
        name = WHEEL_NAMES[wheel]
        duty = arguments.working_duty[wheel]
        prompt('\n  %s: counts-per-turn run, %d %% for 5 s. Count the turns of the mark. Press Enter to start. ' % (name, duty))
        counts, _ = controller.single_wheel_burst(wheel, duty, FIRMWARE_LONGEST_OPEN_LOOP_MS)
        turns = prompt_number('    Turns of the mark, with fraction, for example 4.25')
        if turns is None or turns <= 0:
            report.add(stage, '%s counts per output-shaft turn' % name, 'SKIP', 'turns not counted')
            continue
        cpr = abs(counts[wheel - 1]) / turns
        plausible = CPR_PLAUSIBLE_RANGE[0] <= cpr <= CPR_PLAUSIBLE_RANGE[1]
        if plausible:
            calibrated[wheel] = cpr
        report.add(stage, '%s counts per output-shaft turn' % name, 'INFO' if plausible else 'FAIL',
                   '%.1f (%d counts over %.2f turns), %+.1f %% against the firmware value %d'
                   % (cpr, abs(counts[wheel - 1]), turns, 100.0 * (cpr - firmware_cpr) / firmware_cpr, firmware_cpr))

    if calibrated:
        mean_cpr = statistics.mean(calibrated.values())
        spread = (max(calibrated.values()) - min(calibrated.values())) / mean_cpr * 100.0
        report.add(stage, 'calibrated counts per turn, mean of %d wheels' % len(calibrated), 'INFO',
                   '%.0f (spread %.1f %% between wheels)' % (mean_cpr, spread))
        report.note('To use the calibrated value: set k.cpr = %d in control_core.h (or send C %d after each boot) and '
                    'counts_per_turn: %d in src/sentinel_control/config/base.yaml, then set measured.counts_per_turn: true.'
                    % (round(mean_cpr), round(mean_cpr), round(mean_cpr)))

    print('\n  RPM runs. After each run enter what you measured:')
    print('    a number then r = steady RPM from a tachometer or slow-motion video, for example 86r')
    print('    a number then t = turns of the mark during the whole 5 s run, for example 7.25t')
    for wheel in WHEELS:
        name = WHEEL_NAMES[wheel]
        cpr = calibrated.get(wheel, firmware_cpr)
        for duty in arguments.rpm_duties:
            prompt('\n  %s at %d %% for 5 s. Press Enter to start. ' % (name, duty))
            controller.expect('Z', 'OK Z')
            controller.start_single_wheel(wheel, duty, FIRMWARE_LONGEST_OPEN_LOOP_MS)
            run_started = time.monotonic()
            controller.pause_listening(RPM_FIRST_SAMPLE_S)
            first_counts, first_time = controller.encoder_counts(), time.monotonic()
            controller.pause_listening(RPM_SECOND_SAMPLE_S - (time.monotonic() - run_started))
            second_counts, second_time = controller.encoder_counts(), time.monotonic()
            controller.wait_for_event('EVT DONE', FIRMWARE_LONGEST_OPEN_LOOP_MS / 1000.0)
            controller.pause_listening(STOP_TEST_REST_S)
            total_counts = controller.encoder_counts()[wheel - 1]
            steady_rpm = (abs(second_counts[wheel - 1] - first_counts[wheel - 1]) / cpr / (second_time - first_time) * SECONDS_PER_MINUTE)
            encoder_turns = abs(total_counts) / cpr
            label = '%s at %d %% duty' % (name, duty)
            report.add(stage, '%s: encoder RPM (steady) and turns (whole run)' % label, 'INFO',
                       '%.1f RPM, %.2f turns, with %.0f counts per turn' % (steady_rpm, encoder_turns, cpr))
            measurement = parse_physical_measurement(prompt('    Measured (86r or 7.25t, blank = not measured): '))
            if measurement is None:
                report.add(stage, '%s: encoder against physical measurement' % label, 'SKIP', 'not measured')
                continue
            unit, value = measurement
            if unit not in ('r', 't') or value <= 0:
                report.add(stage, '%s: encoder against physical measurement' % label, 'SKIP', 'entry not understood')
                continue
            encoder_value = steady_rpm if unit == 'r' else encoder_turns
            discrepancy = 100.0 * (encoder_value - value) / value
            unit_name = 'RPM' if unit == 'r' else 'turns'
            report.verdict(stage, '%s: encoder against physical measurement' % label,
                           abs(discrepancy) <= RPM_DISCREPANCY_PASS_PERCENT,
                           'encoder %.2f %s, physical %.2f %s, discrepancy %+.1f %%' % (encoder_value, unit_name, value, unit_name, discrepancy),
                           'within %.0f %%' % RPM_DISCREPANCY_PASS_PERCENT)


def ask_driver_temperature(report, stage, moment, arguments):
    answer = prompt('  Driver temperature %s: degrees C, or c = cool, w = warm, h = too hot to keep a finger on: ' % moment).lower()
    if answer in ('', 'c', 'w'):
        report.add(stage, 'driver temperature %s' % moment, 'INFO', {'': 'cool', 'c': 'cool', 'w': 'warm'}[answer])
        return
    if answer == 'h':
        report.add(stage, 'driver temperature %s' % moment, 'FAIL', 'too hot to touch')
        raise TestAborted('drivers too hot: stopped')
    try:
        degrees = float(answer)
    except ValueError:
        report.add(stage, 'driver temperature %s' % moment, 'SKIP', 'entry not understood')
        return
    report.verdict(stage, 'driver temperature %s' % moment, degrees < arguments.abort_driver_c, '%.0f C' % degrees,
                   'below %d C' % arguments.abort_driver_c)
    if degrees >= arguments.abort_driver_c:
        raise TestAborted('drivers at %.0f C: stopped' % degrees)


def combined_burst(controller, report, stage, label, left_percent, right_percent, idle_battery_mv, arguments):
    controller.telemetry = []
    controller.collect_telemetry = True
    controller.expect('Z', 'OK Z')
    controller.start_all_wheels(left_percent, right_percent, FIRMWARE_LONGEST_OPEN_LOOP_MS)
    run_started = time.monotonic()
    battery_samples = []
    while time.monotonic() - run_started < FIRMWARE_LONGEST_OPEN_LOOP_MS / 1000.0 - COMBINED_LAST_STATUS_BEFORE_END_S:
        controller.pause_listening(COMBINED_STATUS_PERIOD_S)
        battery_mv = controller.status()['vbat_mv']
        battery_samples.append(battery_mv)
        if idle_battery_mv >= 0 and (battery_mv < arguments.abort_battery_mv or idle_battery_mv - battery_mv > arguments.abort_sag_mv):
            controller.expect('STOP', 'OK STOP')
            report.add(stage, '%s: supply stable' % label, 'FAIL', '%d mV while running, %d mV idle' % (battery_mv, idle_battery_mv),
                       'at least %d mV and at most %d mV below idle' % (arguments.abort_battery_mv, arguments.abort_sag_mv))
            raise TestAborted('supply unstable: stopped')
    controller.wait_for_event('EVT DONE', FIRMWARE_LONGEST_OPEN_LOOP_MS / 1000.0)
    controller.collect_telemetry = False
    controller.pause_listening(STOP_TEST_REST_S)
    counts = controller.encoder_counts()

    steady = [values for moment, values in controller.telemetry if moment - run_started >= COMBINED_STEADY_AFTER_S]
    report.verdict(stage, '%s: telemetry received while running' % label, len(steady) >= 10, '%d lines' % len(steady), 'at least 10')
    if steady:
        commanded = [left_percent, left_percent, right_percent, right_percent]
        speeds = [statistics.mean(values[1 + index] for values in steady) for index in range(4)]
        in_direction = [speed if percent > 0 else -speed for speed, percent in zip(speeds, commanded)]
        mean_speed = statistics.mean(in_direction)
        report.verdict(stage, '%s: all four wheels turn in the commanded direction' % label,
                       all(speed >= COMBINED_MIN_SPEED_MM_S for speed in in_direction),
                       'speeds %s mm/s' % [round(speed) for speed in speeds], 'each at least %d mm/s' % COMBINED_MIN_SPEED_MM_S)
        report.verdict(stage, '%s: no wheel much slower than the others' % label,
                       all(speed >= COMBINED_SLOW_WHEEL_FRACTION * mean_speed for speed in in_direction),
                       'mean %d mm/s' % mean_speed, 'each at least %d %% of the mean' % (COMBINED_SLOW_WHEEL_FRACTION * 100))
        report.add(stage, '%s: wheel RPM from the encoders (with the firmware counts per turn)' % label, 'INFO',
                   [round(abs(speed) / WHEEL_CIRCUMFERENCE_MM * SECONDS_PER_MINUTE, 1) for speed in speeds])
        report.add(stage, '%s: duty the firmware applied (of 1023)' % label, 'INFO', steady[-1][5:9])
    report.add(stage, '%s: encoder counts over the run' % label, 'INFO', counts)
    lowest = min(battery_samples)
    report.verdict(stage, '%s: supply stable' % label, True,
                   'idle %d mV, lowest %d mV (sag %d mV), ripple %d mV peak to peak'
                   % (idle_battery_mv, lowest, idle_battery_mv - lowest, max(battery_samples) - lowest),
                   'at least %d mV and at most %d mV below idle' % (arguments.abort_battery_mv, arguments.abort_sag_mv))


def stage_5_combined(controller, report, arguments):
    stage = 'Stage 5 combined'
    print('\n=== Stage 5: all four motors together at low PWM ===')
    confirm_powered_setup(controller, report, stage, arguments)
    print('  Each run lasts 5 s. Press Enter at any moment to stop. Keep a finger or a thermometer near the two TB6612 drivers.')
    idle_battery_mv = round(statistics.mean(controller.status()['vbat_mv'] for _ in range(3)))
    report.add(stage, 'battery idle', 'INFO', '%d mV' % idle_battery_mv)
    ask_driver_temperature(report, stage, 'before the first run', arguments)
    controller.expect('T 1', 'OK T')
    duty = max(arguments.working_duty.values())
    for run_number in range(1, arguments.combined_runs + 1):
        forward = run_number <= (arguments.combined_runs + 1) // 2
        label = 'run %d of %d, %s at %d %%' % (run_number, arguments.combined_runs, 'forward' if forward else 'reverse', duty)
        print('\n  ' + label)
        signed = duty if forward else -duty
        combined_burst(controller, report, stage, label, signed, signed, idle_battery_mv, arguments)
        ask_driver_temperature(report, stage, 'after run %d' % run_number, arguments)
    controller.expect('T 0', 'OK T')
    outputs = controller.outputs()
    report.verdict(stage, 'after the last run: disarmed, STBY low, PWM 0',
                   outputs['stby_pad'] == 0 and outputs['pwm'] == [0, 0, 0, 0], outputs['text'])


STAGES = {1: stage_1_boot, 2: stage_2_drivers, 3: stage_3_encoders, 4: stage_4_rpm, 5: stage_5_combined}


def write_report(report, link, arguments, started_at, aborted_because):
    os.makedirs(arguments.report_dir, exist_ok=True)
    stamp = started_at.strftime('%Y%m%dT%H%M%SZ')
    base = os.path.join(arguments.report_dir, 'staged-test-' + stamp)
    failures = report.failures()
    result = 'ABORTED' if aborted_because else ('FAIL' if failures else 'PASS')
    with open(base + '.json', 'w') as handle:
        json.dump({'started_utc': stamp, 'port': arguments.port, 'stages': arguments.stages, 'result': result,
                   'aborted_because': aborted_because, 'checks': report.checks, 'notes': report.notes,
                   'settings': {k: v for k, v in vars(arguments).items()},
                   'serial_transcript': link.transcript if link else []}, handle, indent=1)
    with open(base + '.md', 'w') as handle:
        handle.write('# Motor controller staged test, %s\n\n' % stamp)
        handle.write('Result: **%s**. Port `%s`. Stages run: %s. Duty used: %d %%.\n\n'
                     % (result, arguments.port, ', '.join(str(s) for s in arguments.stages), max(arguments.working_duty.values())))
        if aborted_because:
            handle.write('Stopped early: %s\n\n' % aborted_because)
        counts = {outcome: sum(c['outcome'] == outcome for c in report.checks) for outcome in ('PASS', 'FAIL', 'SKIP', 'INFO')}
        handle.write('%d passed, %d failed, %d skipped, %d measurements.\n\n' % (counts['PASS'], counts['FAIL'], counts['SKIP'], counts['INFO']))
        handle.write('| Stage | Check | Outcome | Measured | Wanted |\n|---|---|---|---|---|\n')
        for check in report.checks:
            handle.write('| %s | %s | %s | %s | %s |\n' % tuple(
                check[key].replace('|', '/') for key in ('stage', 'check', 'outcome', 'measured', 'expected')))
        if report.notes:
            handle.write('\n## Notes and fixes\n\n')
            for note in report.notes:
                handle.write('- %s\n' % note)
        handle.write('\nThe full serial transcript is in `%s`.\n' % os.path.basename(base + '.json'))
    return base, result


def parse_arguments():
    parser = argparse.ArgumentParser(
        description='Staged bench test for the Sentinel Scout motor controller (ESP32, firmware sentinel_motor 2). '
                    'Stage 1 boot, 2 drivers, 3 encoders, 4 RPM, 5 combined. Every motor run is timed by the firmware '
                    'and limited to %d %% duty and 5 s. Pressing Enter during a run stops it.' % HIGHEST_DUTY_THIS_SCRIPT_SENDS)
    parser.add_argument('--port', required=True, help='serial port of the ESP32, for example /dev/ttyUSB0 or /dev/cu.usbserial-0001')
    parser.add_argument('--stages', default='1', help='stages to run, for example 1 or 1,2,3 or all (default 1: no motor power)')
    parser.add_argument('--duty', type=int, default=25, help='low PWM duty in percent used for the motor runs (default 25)')
    parser.add_argument('--max-duty', type=int, default=45, help='highest duty the script steps up to when a wheel does not move (default 45)')
    parser.add_argument('--rpm-duties', default='20,30,40', help='duties in percent for the Stage 4 RPM runs (default 20,30,40)')
    parser.add_argument('--combined-runs', type=int, default=4, help='number of 5 s runs in Stage 5, first half forward (default 4)')
    parser.add_argument('--min-battery-mv', type=int, default=9900, help='refuse to power motors below this battery reading (default 9900)')
    parser.add_argument('--max-battery-mv', type=int, default=12900, help='refuse to power motors above this battery reading (default 12900)')
    parser.add_argument('--abort-battery-mv', type=int, default=9900, help='Stage 5 stops if the battery reads below this (default 9900)')
    parser.add_argument('--abort-sag-mv', type=int, default=1500, help='Stage 5 stops if the battery drops this far below idle (default 1500)')
    parser.add_argument('--abort-driver-c', type=int, default=70, help='Stage 5 stops at this driver temperature in degrees C (default 70)')
    parser.add_argument('--skip-meter', action='store_true', help='skip the multimeter check of STBY in Stage 1')
    parser.add_argument('--report-dir', default='staged-test-reports', help='directory for the report files (default staged-test-reports)')
    arguments = parser.parse_args()
    arguments.stages = sorted(STAGES) if arguments.stages == 'all' else sorted({int(s) for s in arguments.stages.split(',')})
    arguments.rpm_duties = [int(d) for d in arguments.rpm_duties.split(',')]
    arguments.working_duty = {wheel: arguments.duty for wheel in WHEELS}
    if 1 not in arguments.stages:
        arguments.stages = [1] + arguments.stages
        arguments.skip_meter = True
    limits_ok = (all(stage in STAGES for stage in arguments.stages)
                 and 5 <= arguments.duty <= arguments.max_duty <= HIGHEST_DUTY_THIS_SCRIPT_SENDS
                 and all(5 <= duty <= HIGHEST_DUTY_THIS_SCRIPT_SENDS for duty in arguments.rpm_duties)
                 and 1 <= arguments.combined_runs <= 24)
    if not limits_ok:
        parser.error('stages are 1 to 5; duties must be between 5 and %d %% (the firmware stall guard starts at %d %%); '
                     'combined runs 1 to 24' % (HIGHEST_DUTY_THIS_SCRIPT_SENDS, FIRMWARE_STALL_DUTY_PERCENT))
    return arguments


def raise_keyboard_interrupt(signal_number, frame):
    raise KeyboardInterrupt


def main():
    arguments = parse_arguments()
    signal.signal(signal.SIGHUP, raise_keyboard_interrupt)
    signal.signal(signal.SIGTERM, raise_keyboard_interrupt)
    started_at = datetime.datetime.now(datetime.timezone.utc)
    report = Report()
    link = None
    controller = None
    aborted_because = ''
    try:
        link = SerialLink(arguments.port)
        controller = Controller(link, report)
        for stage in arguments.stages:
            STAGES[stage](controller, report, arguments)
            leftover_events = controller.take_events()
            if leftover_events:
                raise TestAborted('unexpected controller events: %s' % leftover_events)
    except TestAborted as stop:
        aborted_because = str(stop)
    except KeyboardInterrupt:
        aborted_because = 'interrupted by the operator'
    except OSError as error:
        aborted_because = 'serial port error: %s' % error
    except Exception as error:
        aborted_because = 'script error, motors stopped: %r' % (error,)
        traceback.print_exc()
    finally:
        if controller is not None:
            controller.stop_quietly()
    if aborted_because:
        print('\nSTOPPED: ' + aborted_because)
    base, result = write_report(report, link, arguments, started_at, aborted_because)
    if link is not None:
        link.close()
    print('\nResult: %s. Report: %s.md and %s.json' % (result, base, base))
    return 0 if result == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main())
