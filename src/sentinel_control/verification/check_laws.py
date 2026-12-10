#!/usr/bin/env python3
import argparse
import copy
import importlib.util
import math
import os
import random
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))

TRACK_MM = 200.0
CIRCUMFERENCE_MM = 204.2
COUNTS_PER_TURN = 937
MAX_SPEED_MM_S = 600
CALIBRATION_SPEED_MM_S = 150
MM_PER_COUNT = CIRCUMFERENCE_MM / COUNTS_PER_TURN
REPLY_TIMEOUT_MS = 300
CMD_VEL_TIMEOUT_MS = 500
MAX_COUNT_JUMP = 5000
STATUS_STALE_MS = 3000
PERIOD_MS = {'PING': 1000, 'V': 100, 'E': 50, 'S': 1000}
ALLOWED_LINE = re.compile(r'^(PING|ARM|STOP|E|S|V (-?\d{1,3}) (-?\d{1,3}))$')


class LawViolation(Exception):
    pass


def require(condition, law, message):
    if not condition:
        raise LawViolation('%s violated: %s' % (law, message))


def load_core(core_dir):
    spec = importlib.util.spec_from_file_location('base_core_under_check', os.path.join(core_dir, 'base_core.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def expected_side_speeds(linear, angular, limit):
    if not (math.isfinite(linear) and math.isfinite(angular)):
        return 0, 0
    left = linear * 1000.0 - angular * TRACK_MM / 2.0
    right = linear * 1000.0 + angular * TRACK_MM / 2.0
    largest = max(abs(left), abs(right))
    if largest > limit:
        left, right = left * limit / largest, right * limit / largest
    return int(math.trunc(left)), int(math.trunc(right))


class Reference:
    def __init__(self, limit):
        self.limit = limit
        self.now = 0
        self.link = 'unknown'
        self.drive = 'disarmed'
        self.identified = False
        self.credit = False
        self.stop_pending = False
        self.outstanding = None
        self.outstanding_at = None
        self.last = {'PING': None, 'V': None, 'E': None, 'S': None}
        self.command = (0, 0)
        self.command_is_a_number = True
        self.command_at = None
        self.baseline = None
        self.pose = (0.0, 0.0, 0.0)
        self.status = None
        self.status_at = None

    def clone(self):
        twin = copy.copy(self)
        twin.last = dict(self.last)
        return twin

    def disarm(self):
        self.drive = 'disarmed'
        self.credit = False

    def expire(self):
        if self.outstanding is None or self.now - self.outstanding_at < REPLY_TIMEOUT_MS:
            return
        active = self.drive != 'disarmed' or self.credit
        self.outstanding = None
        self.link = 'unknown'
        if active:
            self.disarm()
            self.stop_pending = True

    def reading(self):
        if self.status is None or self.now - self.status_at >= STATUS_STALE_MS:
            return None
        return self.status

    def due(self, kind):
        return self.last[kind] is None or self.now - self.last[kind] >= PERIOD_MS[kind]

    def tick(self):
        self.expire()
        if self.stop_pending:
            line = 'STOP'
        elif self.outstanding is not None:
            line = None
        elif self.link != 'ready':
            line = 'PING' if self.due('PING') else None
        elif self.credit and self.drive == 'disarmed':
            line = 'ARM'
        elif self.drive == 'armed' and self.due('V'):
            fresh = self.command_at is not None and self.now - self.command_at < CMD_VEL_TIMEOUT_MS
            line = 'V %d %d' % (self.command if fresh else (0, 0))
        elif self.due('E'):
            line = 'E'
        elif self.due('S'):
            line = 'S'
        else:
            line = None
        if line is not None:
            kind = line.split()[0]
            self.outstanding, self.outstanding_at = kind, self.now
            if kind in self.last:
                self.last[kind] = self.now
            if kind == 'STOP':
                self.stop_pending = False
            if kind == 'ARM':
                self.credit = False
                self.drive = 'arming'
        return line

    def arm(self):
        self.expire()
        accepted = self.identified and self.link == 'ready' and not self.stop_pending and self.drive == 'disarmed'
        if accepted:
            self.credit = True
        return accepted

    def stop(self):
        self.disarm()
        self.stop_pending = True

    def line(self, label, counts):
        self.expire()
        if label in ('banner_ok', 'banner_other'):
            self.identified = label == 'banner_ok'
            self.disarm()
            self.link = 'ready'
            self.outstanding = None
            self.baseline = None
            self.status = None
        elif label == 'evt':
            self.disarm()
        elif label == 'err':
            self.outstanding = None
            self.disarm()
            self.stop_pending = True
        elif label == 'pong':
            if self.outstanding == 'PING':
                self.link = 'ready'
                self.outstanding = None
        elif label == 'ok_arm':
            if self.outstanding == 'ARM':
                if self.drive == 'arming':
                    self.drive = 'armed'
                    self.last['V'] = None
                self.outstanding = None
        elif label == 'ok_stop':
            if self.outstanding == 'STOP':
                self.outstanding = None
        elif label == 'ok':
            if self.outstanding == 'V':
                self.outstanding = None
        elif label == 'status':
            if self.outstanding == 'S':
                self.outstanding = None
            self.status, self.status_at = counts, self.now
        elif label == 'counts':
            if self.outstanding == 'E':
                self.outstanding = None
            previous, self.baseline = self.baseline, counts
            if previous is None:
                return
            deltas = [after - before for after, before in zip(counts, previous)]
            if any(abs(delta) > MAX_COUNT_JUMP for delta in deltas):
                return
            left = (deltas[0] + deltas[1]) / 2.0 * MM_PER_COUNT
            right = (deltas[2] + deltas[3]) / 2.0 * MM_PER_COUNT
            distance = (left + right) / 2.0 / 1000.0
            turn = (right - left) / TRACK_MM
            x, y, heading = self.pose
            self.pose = (x + distance * math.cos(heading + turn / 2.0), y + distance * math.sin(heading + turn / 2.0), heading + turn)


LINES = [
    ('READY sentinel_motor 2 (disarmed)', 'banner_ok', None),
    ('READY sentinel_motor 1 (disarmed)', 'banner_other', None),
    ('READY other_firmware 1', 'banner_other', None),
    ('PONG', 'pong', None),
    ('OK ARM', 'ok_arm', None),
    ('OK STOP', 'ok_stop', None),
    ('OK', 'ok', None),
    ('E 0 0 0 0', 'counts', [0, 0, 0, 0]),
    ('E 100 100 100 100', 'counts', [100, 100, 100, 100]),
    ('E 50 50 150 150', 'counts', [50, 50, 150, 150]),
    ('E -40 -60 80 120', 'counts', [-40, -60, 80, 120]),
    ('E 9000 0 0 0', 'counts', [9000, 0, 0, 0]),
    ('E 1 2 3', 'ignored', None),
    ('E 1 2 3 x', 'ignored', None),
    ('S mode=0 vbat_mv=11800 mq_mv=640', 'status', (0, 11800, 640)),
    ('S mode=2 vbat_mv=9500 mq_mv=1200', 'status', (2, 9500, 1200)),
    ('S mode=0 vbat_mv=11800 mq_mv=640 junk', 'ignored', None),
    ('S mode=0 vbat_mv=11800', 'ignored', None),
    ('EVT WATCHDOG', 'evt', None),
    ('EVT STALL M2', 'evt', None),
    ('ERR DISARMED', 'err', None),
    ('ERR CMD', 'err', None),
    ('T 123 0 0 0 0 0 0 0 0', 'ignored', None),
    ('', 'ignored', None),
]
COMMANDS = [(0.2, 0.0), (0.0, 1.0), (5.0, 0.0), (0.3, 4.0), (float('nan'), 0.0), (0.1, float('inf')), (0.0, 0.0)]


def build_alphabet():
    events = [('time', ms) for ms in (20, 60, 120, 350, 600, 3000)]
    events += [('tick',), ('arm',), ('stop',)]
    events += [('command', linear, angular) for linear, angular in COMMANDS]
    events += [('line', text, label, counts) for text, label, counts in LINES]
    return events


def describe(event):
    if event[0] == 'time':
        return 'time+%d' % event[1]
    if event[0] == 'command':
        return 'cmd(%s,%s)' % (event[1], event[2])
    if event[0] == 'line':
        return repr(event[1])
    return event[0]


def clone_core(session):
    twin = copy.copy(session)
    twin.last_sent_at_ms = dict(session.last_sent_at_ms)
    return twin


def pose_of(session):
    return (session.x_m, session.y_m, session.heading_rad)


def check_tick(session, reference):
    was_armed = reference.drive == 'armed'
    had_credit = reference.credit
    was_outstanding = reference.outstanding is not None and reference.now - reference.outstanding_at < REPLY_TIMEOUT_MS
    fresh = reference.command_at is not None and reference.now - reference.command_at < CMD_VEL_TIMEOUT_MS
    must_stop = reference.stop_pending
    got = session.next_line(reference.now)
    session.line_sent(reference.now)
    expected = reference.tick()
    must_stop = must_stop or expected == 'STOP'
    if got is not None:
        shape = ALLOWED_LINE.match(got)
        require(shape is not None and len(got) <= 32 and got.isascii() and got.isprintable(), 'L3', 'sent %r' % (got,))
        if got.startswith('V'):
            left, right = int(shape.group(2)), int(shape.group(3))
            require(max(abs(left), abs(right)) <= MAX_SPEED_MM_S, 'L3', 'sent %r past the firmware limit %d' % (got, MAX_SPEED_MM_S))
            require(was_armed, 'L1', 'sent %r while not armed' % (got,))
            require(fresh or (left, right) == (0, 0), 'L4', 'sent %r with no fresh command' % (got,))
            require(reference.command_is_a_number or (left, right) == (0, 0), 'L4', 'sent %r for a command that is not a number' % (got,))
            require(max(abs(left), abs(right)) <= reference.limit, 'L5', 'sent %r past the speed limit %d' % (got, reference.limit))
            require((left, right) == (reference.command if fresh else (0, 0)), 'L5', 'sent %r, the geometry gives %r' % (got, reference.command))
        if got == 'ARM':
            require(had_credit, 'L1', 'sent ARM without an operator arm')
        if got != 'STOP':
            require(not was_outstanding, 'L7', 'sent %r while a line was outstanding' % (got,))
    if must_stop:
        require(got == 'STOP', 'L2', 'sent %r when STOP was due' % (got,))
    require(got == expected, 'L7', 'sent %r, expected %r' % (got, expected))


def everything_but_the_reading(session):
    return (session.drive, session.arm_requested, session.stop_pending, session.link, pose_of(session),
            session.command, session.command_at_ms, session.baseline_counts, session.firmware_identified, session.fault)


def check_state(core, session, reference, name):
    require(session.drive == reference.drive, 'L1/L2', 'after %s the drive state is %s, expected %s' % (name, session.drive, reference.drive))
    require(session.arm_requested == reference.credit, 'L1/L2', 'after %s the operator arm is %s, expected %s' % (name, session.arm_requested, reference.credit))
    require(session.stop_pending == reference.stop_pending, 'L2', 'after %s stop_pending is %s, expected %s' % (name, session.stop_pending, reference.stop_pending))
    require(session.link == reference.link, 'L7', 'after %s the link is %s, expected %s' % (name, session.link, reference.link))
    require(all(abs(a - b) < 1e-9 for a, b in zip(pose_of(session), reference.pose)), 'L6', 'after %s the pose is %r, expected %r' % (name, pose_of(session), reference.pose))
    require(session.reading(reference.now) == reference.reading(), 'L8', 'after %s the status reading is %r, expected %r' % (name, session.reading(reference.now), reference.reading()))


def apply_event(core, session, reference, event):
    kind = event[0]
    pose_before = pose_of(session)
    if kind == 'time':
        reference.now += event[1]
        return
    if kind == 'tick':
        check_tick(session, reference)
    elif kind == 'arm':
        expected = reference.arm()
        accepted, _ = session.request_arm(reference.now)
        require(accepted == expected, 'L1', 'request_arm returned %s, expected %s' % (accepted, expected))
    elif kind == 'stop':
        session.request_stop(reference.now)
        reference.stop()
    elif kind == 'command':
        session.set_velocity(event[1], event[2], reference.now)
        reference.command = expected_side_speeds(event[1], event[2], reference.limit)
        reference.command_is_a_number = math.isfinite(event[1]) and math.isfinite(event[2])
        reference.command_at = reference.now
    elif kind == 'line':
        starts_with_s = event[1].startswith('S')
        session.expire_reply(reference.now)
        before = everything_but_the_reading(session)
        outstanding_before = session.outstanding
        session.on_line(event[1], reference.now)
        reference.line(event[2], event[3])
        if starts_with_s:
            require(everything_but_the_reading(session) == before, 'L8', '%s changed more than the reading' % describe(event))
            require(session.outstanding in (outstanding_before, None) and (session.outstanding == outstanding_before or outstanding_before == 'S'),
                    'L8', '%s answered an outstanding %r' % (describe(event), outstanding_before))
    if not (kind == 'line' and event[2] == 'counts'):
        require(pose_of(session) == pose_before, 'L6', '%s moved the pose' % describe(event))
    check_state(core, session, reference, describe(event))


def new_pair(core, all_measured):
    session = core.BaseCore(TRACK_MM, CIRCUMFERENCE_MM, COUNTS_PER_TURN, MAX_SPEED_MM_S, all_measured)
    return session, Reference(MAX_SPEED_MM_S if all_measured else CALIBRATION_SPEED_MM_S)


def named(alphabet):
    return {describe(event): event for event in alphabet}


def prefixes(alphabet):
    by_name = named(alphabet)
    ready = [by_name["'READY sentinel_motor 2 (disarmed)'"]]
    armed = ready + [by_name['arm'], by_name['tick'], by_name["'OK ARM'"]]
    return [([], True), (ready, True), (armed, True), (armed, False)]


def exhaustive(core, alphabet, depth, prefix, all_measured):
    counted = [0]

    def walk(session, reference, remaining, trail):
        for event in alphabet:
            next_session = clone_core(session)
            next_reference = reference.clone()
            trail.append(event)
            try:
                apply_event(core, next_session, next_reference, event)
            except LawViolation as violation:
                raise LawViolation('%s\n  sequence: %s' % (violation, ' -> '.join(describe(e) for e in trail)))
            if remaining > 1:
                walk(next_session, next_reference, remaining - 1, trail)
            else:
                counted[0] += 1
            trail.pop()

    session, reference = new_pair(core, all_measured)
    for event in prefix:
        apply_event(core, session, reference, event)
    walk(session, reference, depth, list(prefix))
    return counted[0]


def random_sequences(core, alphabet, total_events, sequence_length, seed):
    rng = random.Random(seed)
    done = 0
    weighted = alphabet + [event for event in alphabet if event[0] in ('tick', 'time')] * 4
    while done < total_events:
        session, reference = new_pair(core, rng.random() < 0.5)
        trail = list(rng.choice(prefixes(alphabet))[0])
        for event in trail:
            apply_event(core, session, reference, event)
        for _ in range(sequence_length):
            event = rng.choice(weighted)
            if event[0] == 'line' and event[2] == 'counts' and rng.random() < 0.5:
                counts = [rng.randrange(-20000, 20000) if rng.random() < 0.1 else (reference.baseline or [0, 0, 0, 0])[i] + rng.randrange(-300, 300) for i in range(4)]
                event = ('line', 'E %d %d %d %d' % tuple(counts), 'counts', counts)
            trail.append(event)
            try:
                apply_event(core, session, reference, event)
            except LawViolation as violation:
                raise LawViolation('%s\n  seed %d, last events: %s' % (violation, seed, ' -> '.join(describe(e) for e in trail[-14:])))
            done += 1
    return done


def main():
    parser = argparse.ArgumentParser(description='Check the base driver laws (../LAWS.md) on the real base_core.py.')
    parser.add_argument('--core-dir', default=os.path.join(HERE, '..', 'sentinel_control'), help='directory holding the base_core.py to check')
    parser.add_argument('--depth', type=int, default=4, help='length of the event sequences checked exhaustively')
    parser.add_argument('--random-events', type=int, default=2000000, help='number of events in seeded random sequences')
    parser.add_argument('--seed', type=int, default=20261126, help='seed for the random part')
    args = parser.parse_args()
    core = load_core(args.core_dir)
    assert core.REPLY_TIMEOUT_MS == REPLY_TIMEOUT_MS and core.CMD_VEL_TIMEOUT_MS == CMD_VEL_TIMEOUT_MS
    assert core.MAX_COUNT_JUMP == MAX_COUNT_JUMP and core.CALIBRATION_SPEED_MM_S == CALIBRATION_SPEED_MM_S
    assert {'PING': core.PING_PERIOD_MS, 'V': core.V_PERIOD_MS, 'E': core.E_PERIOD_MS, 'S': core.S_PERIOD_MS} == PERIOD_MS
    assert core.STATUS_STALE_MS == STATUS_STALE_MS
    alphabet = build_alphabet()
    started = time.time()
    try:
        sequences = sum(exhaustive(core, alphabet, args.depth, prefix, measured) for prefix, measured in prefixes(alphabet))
        events = random_sequences(core, alphabet, args.random_events, 60, args.seed)
    except LawViolation as violation:
        print(violation, file=sys.stderr)
        return 1
    print('all laws hold: %d sequences of %d events from an alphabet of %d (from power-on, identified, armed, and armed with unmeasured values), %d random events (seed %d, %.1f s)'
          % (sequences, args.depth, len(alphabet), events, args.seed, time.time() - started))
    return 0


if __name__ == '__main__':
    sys.exit(main())
