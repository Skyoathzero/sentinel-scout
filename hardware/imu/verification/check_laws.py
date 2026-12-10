#!/usr/bin/env python3
import argparse
import copy
import importlib.util
import os
import random
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))

REPORT_ID = 0x08
GYROSCOPE_ID = 0x02
ACCELEROMETER_ID = 0x01
UNREQUESTED_REPORT_ID = 0x05
REQUESTED = ((REPORT_ID, 20000), (GYROSCOPE_ID, 20000), (ACCELEROMETER_ID, 20000))
HEADER = 4
RESET_RETRY_MS = 1000
STALE_MS = 2000
MAX_TRANSFER_BYTES = 512
NORM_TOLERANCE = 0.05

CAPTURED_REPORT_PAYLOAD = bytes.fromhex('fb15000000' '08000300' '8904fdff0100d73f')
CAPTURED_QUATERNION = (0x0489 / 16384, -3 / 16384, 1 / 16384, 0x3FD7 / 16384)
GYROSCOPE_RAW = (512, -256, 1024)
GYROSCOPE_VALUES = (1.0, -0.5, 2.0)
ACCELEROMETER_RAW = (256, -512, 2509)
ACCELEROMETER_VALUES = (1.0, -2.0, 2509 / 256)


class LawViolation(Exception):
    pass


def load_core(core_dir):
    spec = importlib.util.spec_from_file_location('bno08x_core_under_check', os.path.join(core_dir, 'bno08x_core.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def packet(channel, payload, continuation=True, declared=None, sequence=7):
    length = HEADER + len(payload) if declared is None else declared
    high = (length >> 8) & 0x7F
    if continuation:
        high |= 0x80
    return bytes([length & 0xFF, high, channel, sequence]) + bytes(payload)


def quaternion_report(report_id, raw, tail=b''):
    return bytes([report_id, 0, 3, 0]) + struct.pack('<4h', *raw) + tail


def vector_report(report_id, raw):
    return bytes([report_id, 0, 3, 0]) + struct.pack('<3h', *raw)


GOOD_RAW = (0x0489, -3, 1, 0x3FD7)
HALF_LENGTH_RAW = (8192, 0, 0, 0)
UNIT_WHEN_ZERO_PADDED_RAW = (16384, 0, 0, 0)
REPORT_BYTES_UP_TO_FIRST_COMPONENT = 6
BASE_TIMESTAMP = bytes.fromhex('fb15000000')
GOOD_REPORT = quaternion_report(REPORT_ID, GOOD_RAW)
assert BASE_TIMESTAMP + GOOD_REPORT == CAPTURED_REPORT_PAYLOAD
GYROSCOPE_REPORT = vector_report(GYROSCOPE_ID, GYROSCOPE_RAW)
ACCELEROMETER_REPORT = vector_report(ACCELEROMETER_ID, ACCELEROMETER_RAW)
QUATERNION_READING = (REPORT_ID, CAPTURED_QUATERNION)
GYROSCOPE_READING = (GYROSCOPE_ID, GYROSCOPE_VALUES)
ACCELEROMETER_READING = (ACCELEROMETER_ID, ACCELEROMETER_VALUES)

class Transfer:
    def __init__(self, name, data, kind, meaning, readings):
        self.name = name
        self.data = data
        self.kind = kind
        self.continuation = len(data) >= 2 and bool(data[1] & 0x80)
        self.meaning = meaning
        self.readings = readings


def transfer(name, data, kind, meaning='other', readings=()):
    return Transfer(name, data, kind, meaning, list(readings))


def build_transfers():
    report = BASE_TIMESTAMP + GOOD_REPORT
    whole_report = packet(3, report)
    oversize_head = packet(3, (report * 40)[:MAX_TRANSFER_BYTES - HEADER], continuation=False, declared=600)
    return [
        transfer('report', whole_report, 'whole', 'reports', [QUATERNION_READING]),
        transfer('report_first_transfer', packet(3, report, continuation=False), 'whole', 'reports', [QUATERNION_READING]),
        transfer('two_reports', packet(3, report + GOOD_REPORT), 'whole', 'reports', [QUATERNION_READING, QUATERNION_READING]),
        transfer('gyroscope_report', packet(3, BASE_TIMESTAMP + GYROSCOPE_REPORT), 'whole', 'reports', [GYROSCOPE_READING]),
        transfer('all_three_reports', packet(3, BASE_TIMESTAMP + ACCELEROMETER_REPORT + GYROSCOPE_REPORT + GOOD_REPORT), 'whole', 'reports',
                 [ACCELEROMETER_READING, GYROSCOPE_READING, QUATERNION_READING]),
        transfer('reports_around_unrequested', packet(3, BASE_TIMESTAMP + GYROSCOPE_REPORT + quaternion_report(UNREQUESTED_REPORT_ID, GOOD_RAW, b'\x00\x00') + ACCELEROMETER_REPORT),
                 'whole', 'reports', [GYROSCOPE_READING, ACCELEROMETER_READING]),
        transfer('gyroscope_runs_past_payload', packet(3, BASE_TIMESTAMP + GYROSCOPE_REPORT[:8]), 'whole'),
        transfer('reset_notice', packet(1, b'\x01'), 'whole', 'reset'),
        transfer('reset_notice_first_transfer', packet(1, b'\x01', continuation=False), 'whole', 'reset'),
        transfer('advertisement', packet(0, bytes(272)), 'whole'),
        transfer('feature_response', packet(2, bytes.fromhex('fc0800000050c30000') + bytes(8)), 'whole'),
        transfer('other_report_id', packet(3, BASE_TIMESTAMP + quaternion_report(UNREQUESTED_REPORT_ID, GOOD_RAW, b'\x00\x00')), 'whole'),
        transfer('quaternion_half_length', packet(3, BASE_TIMESTAMP + quaternion_report(REPORT_ID, HALF_LENGTH_RAW)), 'whole'),
        transfer('unknown_report_first', packet(3, b'\x99' + report), 'whole'),
        transfer('report_runs_past_payload', packet(3, BASE_TIMESTAMP + quaternion_report(REPORT_ID, UNIT_WHEN_ZERO_PADDED_RAW)[:REPORT_BYTES_UP_TO_FIRST_COMPONENT]), 'whole'),
        transfer('report_after_declared_end', packet(3, BASE_TIMESTAMP, declared=HEADER + 5) + GOOD_REPORT, 'whole'),
        transfer('report_on_control_channel', packet(2, report), 'whole'),
        transfer('reset_byte_on_control_channel', packet(2, b'\x01'), 'whole'),
        transfer('executable_not_reset', packet(1, b'\x02'), 'whole'),
        transfer('cut_report', whole_report[:10], 'cut'),
        transfer('cut_report_first_transfer', packet(3, report, continuation=False)[:10], 'cut'),
        transfer('oversize_head', oversize_head, 'cut'),
        transfer('cut_reset_notice', packet(1, b'\x01', declared=40), 'cut'),
        transfer('empty', b'', 'junk'),
        transfer('two_bytes', b'\x05\x00', 'junk'),
        transfer('reserved_length', b'\xff\xff\x03\x00' + report, 'junk'),
        transfer('declares_three_bytes', b'\x03\x00\x03\x00' + report, 'junk'),
    ]


def expected_reset_frame(sequence):
    return bytes([5, 0, 1, sequence & 0xFF, 1])


def expected_set_feature_frame(sequence, index):
    report_id, interval_us = REQUESTED[index]
    return bytes([21, 0, 2, sequence & 0xFF, 0xFD, report_id, 0, 0, 0]) + struct.pack('<I', interval_us) + bytes(8)


class Reference:
    def __init__(self):
        self.now = 0
        self.phase = 'resetting'
        self.skipping = False
        self.reset_written_at = None
        self.last_reading_at = None
        self.reset_writes = 0
        self.feature_writes = 0
        self.reports_enabled = 0

    def clone(self):
        return copy.copy(self)

    def expected_frame(self):
        if self.phase == 'streaming' and self.now - self.last_reading_at >= STALE_MS:
            self.phase = 'resetting'
            self.reset_written_at = None
        if self.phase == 'resetting':
            if self.reset_written_at is not None and self.now - self.reset_written_at < RESET_RETRY_MS:
                return None, None
            return 'reset', expected_reset_frame(self.reset_writes)
        if self.phase == 'enabling':
            return 'set_feature', expected_set_feature_frame(self.feature_writes, self.reports_enabled)
        return None, None

    def written(self, frame_kind):
        if frame_kind == 'reset':
            self.reset_written_at = self.now
            self.reset_writes += 1
        elif frame_kind == 'set_feature':
            self.feature_writes += 1
            self.reports_enabled += 1
            if self.reports_enabled == len(REQUESTED):
                self.phase = 'streaming'
                self.last_reading_at = self.now

    def acts_on(self, item):
        if item.kind == 'junk':
            return False
        if self.skipping:
            if item.continuation:
                self.skipping = item.kind == 'cut'
                return False
            self.skipping = False
        if item.kind == 'cut':
            self.skipping = True
            return False
        return True


def clone_session(session):
    twin = copy.copy(session)
    twin.write_sequence = dict(session.write_sequence)
    return twin


def fingerprint(session):
    return (
        session.state, session.skipping_fragments, session.handed_out_frame,
        session.reset_written_at_ms, session.last_reading_at_ms,
        tuple(sorted(session.write_sequence.items())), session.resets_seen, session.reports_enabled,
    )


def require(condition, law, message):
    if not condition:
        raise LawViolation('%s violated: %s' % (law, message))


def check_readings(readings, expected, event_name):
    require(len(readings) == len(expected), 'L5', '%s returned %d readings, expected %d' % (event_name, len(readings), len(expected)))
    for reading, (report_id, values) in zip(readings, expected):
        require(reading.report_id == report_id, 'L5', '%s returned report 0x%02x, expected 0x%02x' % (event_name, reading.report_id, report_id))
        require(len(reading.values) == len(values) and all(abs(a - b) < 1e-9 for a, b in zip(reading.values, values)),
                'L5', '%s decoded %r, expected %r' % (event_name, reading.values, values))
        require(reading.accuracy == 3, 'L5', '%s decoded accuracy %r' % (event_name, reading.accuracy))


def check_state(core, session, reference, event_name):
    expected = {'resetting': core.STATE_RESETTING, 'enabling': core.STATE_ENABLING, 'streaming': core.STATE_STREAMING}[reference.phase]
    require(session.state == expected, 'L3/L4/L6', 'after %s the state is %s, expected %s' % (event_name, session.state, expected))
    require(session.skipping_fragments == reference.skipping, 'L2', 'after %s skipping is %s, expected %s' % (event_name, session.skipping_fragments, reference.skipping))
    if reference.phase == 'enabling':
        require(session.reports_enabled == reference.reports_enabled, 'L4', 'after %s %d reports are enabled, expected %d' % (event_name, session.reports_enabled, reference.reports_enabled))
    written = {core.CHANNEL_EXECUTABLE: reference.reset_writes, core.CHANNEL_CONTROL: reference.feature_writes}
    require(session.write_sequence == written, 'L7', 'after %s the write sequence numbers are %r, expected %r' % (event_name, session.write_sequence, written))


def apply_event(core, session, reference, event):
    kind = event[0]
    if kind == 'time':
        reference.now += event[1]
        return
    if kind in ('write_ok', 'write_fail'):
        frame_kind, frame = reference.expected_frame()
        got = session.next_write(reference.now)
        if got is not None:
            require(len(got) >= HEADER and (got[0] | (got[1] << 8)) == len(got), 'L7', 'frame length field does not match its size: %r' % (got,))
            allowed = [expected_reset_frame(got[3])] + [expected_set_feature_frame(got[3], index) for index in range(len(REQUESTED))]
            require(got in allowed, 'L7', 'unexpected frame %r' % (got,))
        law = 'L6' if frame_kind == 'reset' or (frame is None and reference.phase == 'resetting') else 'L4'
        require(got == frame, law, 'next_write gave %r, expected %r in phase %s' % (got, frame, reference.phase))
        if kind == 'write_ok':
            session.write_done(reference.now)
            reference.written(frame_kind)
            confirmed = fingerprint(session)
            session.write_done(reference.now)
            require(fingerprint(session) == confirmed, 'L7', 'a second write_done with no frame handed out changed the session')
        check_state(core, session, reference, kind)
        return
    item = event[1]
    before = fingerprint(session)
    was_streaming = reference.phase == 'streaming'
    acted = reference.acts_on(item)
    plan = session.read_plan(item.data[:HEADER])
    require(isinstance(plan, int) and 0 <= plan <= MAX_TRANSFER_BYTES, 'L1', 'read_plan gave %r for %s' % (plan, item.name))
    if item.kind == 'junk':
        require(plan == 0, 'L1', 'read_plan gave %d for %s' % (plan, item.name))
    readings = session.on_transfer(item.data, reference.now)
    if not acted:
        require(readings == [], 'L2', '%s was acted on while it must be ignored' % item.name)
        after = fingerprint(session)
        require(after[0] == before[0] and after[2:] == before[2:], 'L2', '%s changed the session while it must be ignored' % item.name)
        check_state(core, session, reference, item.name)
        return
    if item.meaning == 'reset':
        reference.phase = 'enabling'
        reference.reports_enabled = 0
        reference.reset_written_at = None
        require(readings == [], 'L4', 'a reset notice returned readings')
        require(session.state == core.STATE_ENABLING, 'L4', 'after a reset notice the state is %s' % session.state)
    elif item.meaning == 'reports' and was_streaming:
        check_readings(readings, item.readings, item.name)
        reference.last_reading_at = reference.now
    else:
        require(not (readings and not was_streaming), 'L3', '%s returned readings in phase %s' % (item.name, reference.phase))
        check_readings(readings, [], item.name)
    check_state(core, session, reference, item.name)


def build_alphabet():
    events = [('time', ms) for ms in (100, 600, 1100, 2100)]
    events += [('write_ok',), ('write_fail',)]
    events += [('transfer', item) for item in build_transfers()]
    return events


def describe(event):
    if event[0] == 'time':
        return 'time+%d' % event[1]
    if event[0] == 'transfer':
        return event[1].name
    return event[0]


def enabling_prefix(alphabet):
    by_name = {describe(event): event for event in alphabet}
    return [by_name['write_ok'], by_name['reset_notice'], by_name['write_ok']]


def streaming_prefix(alphabet):
    by_name = {describe(event): event for event in alphabet}
    return [by_name['write_ok'], by_name['reset_notice']] + [by_name['write_ok']] * len(REQUESTED)


def exhaustive(core, alphabet, depth, prefix):
    counted = [0]

    def walk(session, reference, remaining, trail):
        for event in alphabet:
            next_session = clone_session(session)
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

    session = core.Bno08xSession(REQUESTED)
    reference = Reference()
    for event in prefix:
        apply_event(core, session, reference, event)
    walk(session, reference, depth, list(prefix))
    return counted[0]


def random_sequences(core, alphabet, total_events, sequence_length, seed):
    rng = random.Random(seed)
    done = 0
    while done < total_events:
        session = core.Bno08xSession(REQUESTED)
        reference = Reference()
        trail = []
        for _ in range(sequence_length):
            event = rng.choice(alphabet)
            trail.append(event)
            try:
                apply_event(core, session, reference, event)
            except LawViolation as violation:
                raise LawViolation('%s\n  seed %d, last events: %s' % (violation, seed, ' -> '.join(describe(e) for e in trail[-12:])))
            done += 1
    return done


def random_transfer(rng):
    shape = rng.randrange(6)
    size = rng.choice((0, 1, 2, 3, 4, 5, 9, 12, 21, 40, 276, 512, 600)) if shape < 2 else rng.randrange(0, 80)
    body = bytearray(rng.getrandbits(8) for _ in range(size))
    if shape >= 3 and size >= HEADER:
        declared = rng.choice((0, 3, 4, size, size - 1, size + 1, size + 300, 0x7FFF))
        declared = max(0, min(declared, 0x7FFF))
        body[0] = declared & 0xFF
        body[1] = (declared >> 8) | (0x80 if rng.random() < 0.5 else 0)
        body[2] = rng.choice((0, 1, 2, 3, 3, 3, 4, 5, 200))
        if shape == 5 and size >= 21:
            body[4:21] = CAPTURED_REPORT_PAYLOAD
    return bytes(body)


def fuzz(core, count, seed):
    rng = random.Random(seed)
    session = core.Bno08xSession(REQUESTED)
    now = 0
    for index in range(count):
        now += rng.choice((0, 5, 50, 700, 2500))
        roll = rng.random()
        if roll < 0.15:
            if session.next_write(now) is not None and rng.random() < 0.8:
                session.write_done(now)
            continue
        if roll < 0.2:
            session.on_transfer(bytes([5, 0x80, 1, 1, 1]), now)
            continue
        data = random_transfer(rng)
        header = data[:HEADER]
        state_before = session.state
        try:
            plan = session.read_plan(header)
            readings = session.on_transfer(data, now)
        except Exception as error:
            raise LawViolation('L1 violated: %r raised %r (seed %d, step %d)' % (data[:24], error, seed, index))
        require(isinstance(plan, int) and 0 <= plan <= MAX_TRANSFER_BYTES, 'L1', 'read_plan gave %r for %r' % (plan, header))
        short = len(header) < HEADER
        if short or (header[0] == 0xFF and header[1] == 0xFF) or (((header[1] & 0x7F) << 8) | header[0]) < HEADER:
            require(plan == 0, 'L1', 'read_plan gave %d for %r' % (plan, header))
            require(readings == [] and session.state == state_before, 'L2', 'junk %r was acted on' % (data[:8],))
        if readings:
            declared = ((data[1] & 0x7F) << 8) | data[0]
            require(state_before == core.STATE_STREAMING, 'L3', 'readings returned in state %s' % state_before)
            require(declared <= len(data) and data[2] == 3, 'L2', 'readings from a transfer that is not a whole channel-3 packet: %r' % (data[:8],))
            for reading in readings:
                require(reading.report_id in dict(REQUESTED), 'L5', 'unrequested report 0x%02x returned' % reading.report_id)
                if reading.report_id == REPORT_ID:
                    norm = sum(value * value for value in reading.values) ** 0.5
                    require(abs(norm - 1.0) <= NORM_TOLERANCE, 'L5', 'quaternion of length %.3f returned' % norm)
    return count


def main():
    parser = argparse.ArgumentParser(description='Check the BNO080 reader laws (../LAWS.md) on the real bno08x_core.py.')
    parser.add_argument('--core-dir', default=os.path.join(HERE, '..', '..', '..', 'src', 'sentinel_imu', 'sentinel_imu'), help='directory holding the bno08x_core.py to check')
    parser.add_argument('--depth', type=int, default=4, help='length of the event sequences checked exhaustively')
    parser.add_argument('--random-events', type=int, default=2000000, help='number of events in seeded random sequences')
    parser.add_argument('--fuzz', type=int, default=300000, help='number of seeded random byte transfers')
    parser.add_argument('--seed', type=int, default=20261125, help='seed for the random parts')
    args = parser.parse_args()
    core = load_core(args.core_dir)
    assert core.RESET_RETRY_MS == RESET_RETRY_MS and core.STALE_MS == STALE_MS
    assert core.MAX_TRANSFER_BYTES == MAX_TRANSFER_BYTES and core.UNIT_NORM_TOLERANCE == NORM_TOLERANCE
    alphabet = build_alphabet()
    started = time.time()
    try:
        sequences = exhaustive(core, alphabet, args.depth, [])
        sequences += exhaustive(core, alphabet, args.depth, enabling_prefix(alphabet))
        sequences += exhaustive(core, alphabet, args.depth, streaming_prefix(alphabet))
        events = random_sequences(core, alphabet, args.random_events, 400, args.seed)
        transfers = fuzz(core, args.fuzz, args.seed)
    except LawViolation as violation:
        print(violation, file=sys.stderr)
        return 1
    print('all laws hold: %d sequences of %d events from an alphabet of %d (from power-on, mid-enabling and streaming), %d random events, %d random transfers (seed %d, %.1f s)'
          % (sequences, args.depth, len(alphabet), events, transfers, args.seed, time.time() - started))
    return 0


if __name__ == '__main__':
    sys.exit(main())
