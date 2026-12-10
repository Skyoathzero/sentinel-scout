import struct
from collections import namedtuple

HEADER_BYTES = 4
MAX_TRANSFER_BYTES = 512
LENGTH_HIGH_MASK = 0x7F
CONTINUATION_FLAG = 0x80
RESERVED_LENGTH_BYTE = 0xFF

CHANNEL_EXECUTABLE = 1
CHANNEL_CONTROL = 2
CHANNEL_INPUT_REPORTS = 3

EXECUTABLE_RESET_COMMAND = 1
EXECUTABLE_RESET_COMPLETE = 1

REPORT_SET_FEATURE = 0xFD
REPORT_BASE_TIMESTAMP = 0xFB
REPORT_TIMESTAMP_REBASE = 0xFA
REPORT_ACCELEROMETER = 0x01
REPORT_GYROSCOPE = 0x02
REPORT_ROTATION_VECTOR = 0x05
REPORT_GAME_ROTATION_VECTOR = 0x08

REPORT_BYTES = {
    REPORT_BASE_TIMESTAMP: 5,
    REPORT_TIMESTAMP_REBASE: 5,
    REPORT_ACCELEROMETER: 10,
    REPORT_GYROSCOPE: 10,
    REPORT_ROTATION_VECTOR: 14,
    REPORT_GAME_ROTATION_VECTOR: 12,
}
QUATERNION_REPORTS = (REPORT_ROTATION_VECTOR, REPORT_GAME_ROTATION_VECTOR)
VECTOR_SCALE = {
    REPORT_ACCELEROMETER: 1.0 / (1 << 8),
    REPORT_GYROSCOPE: 1.0 / (1 << 9),
}
SUPPORTED_REPORTS = QUATERNION_REPORTS + tuple(VECTOR_SCALE)
REPORT_SEQUENCE_OFFSET = 1
REPORT_STATUS_OFFSET = 2
REPORT_VALUES_OFFSET = 4
ACCURACY_MASK = 0x03
QUATERNION_SCALE = 1.0 / (1 << 14)
UNIT_NORM_TOLERANCE = 0.05

SET_FEATURE_PAYLOAD_BYTES = 17
RESET_RETRY_MS = 1000
STALE_MS = 2000

STATE_RESETTING = 'resetting'
STATE_ENABLING = 'enabling'
STATE_STREAMING = 'streaming'

FRAME_RESET = 'reset'
FRAME_SET_FEATURE = 'set_feature'

Reading = namedtuple('Reading', 'report_id values accuracy sequence')


def declared_length(transfer):
    return ((transfer[1] & LENGTH_HIGH_MASK) << 8) | transfer[0]


def is_reserved_length(transfer):
    return transfer[0] == RESERVED_LENGTH_BYTE and transfer[1] == RESERVED_LENGTH_BYTE


def read_plan(header):
    if len(header) < HEADER_BYTES or is_reserved_length(header):
        return 0
    length = declared_length(header)
    if length < HEADER_BYTES:
        return 0
    return min(length, MAX_TRANSFER_BYTES)


def build_frame(channel, sequence, payload):
    length = HEADER_BYTES + len(payload)
    return bytes([length & 0xFF, (length >> 8) & LENGTH_HIGH_MASK, channel, sequence & 0xFF]) + bytes(payload)


def set_feature_payload(report_id, report_interval_us):
    payload = struct.pack('<BBBHIII', REPORT_SET_FEATURE, report_id, 0, 0, report_interval_us, 0, 0)
    assert len(payload) == SET_FEATURE_PAYLOAD_BYTES
    return payload


def decode_report(payload, offset, report_id):
    start = offset + REPORT_VALUES_OFFSET
    if report_id in QUATERNION_REPORTS:
        values = tuple(raw * QUATERNION_SCALE for raw in struct.unpack_from('<4h', payload, start))
        norm = sum(value * value for value in values) ** 0.5
        if abs(norm - 1.0) > UNIT_NORM_TOLERANCE:
            return None
    else:
        scale = VECTOR_SCALE[report_id]
        values = tuple(raw * scale for raw in struct.unpack_from('<3h', payload, start))
    return Reading(
        report_id, values,
        payload[offset + REPORT_STATUS_OFFSET] & ACCURACY_MASK,
        payload[offset + REPORT_SEQUENCE_OFFSET],
    )


def parse_reports(payload, wanted_report_ids):
    readings = []
    offset = 0
    while offset < len(payload):
        report_id = payload[offset]
        size = REPORT_BYTES.get(report_id)
        if size is None or offset + size > len(payload):
            break
        if report_id in wanted_report_ids:
            reading = decode_report(payload, offset, report_id)
            if reading is not None:
                readings.append(reading)
        offset += size
    return readings


class Bno08xSession:
    def __init__(self, requested_reports):
        self.requested_reports = tuple((report_id, interval_us) for report_id, interval_us in requested_reports)
        assert self.requested_reports
        for report_id, interval_us in self.requested_reports:
            assert report_id in SUPPORTED_REPORTS
            assert 0 < interval_us < (1 << 32)
        self.wanted_report_ids = frozenset(report_id for report_id, _ in self.requested_reports)
        assert len(self.wanted_report_ids) == len(self.requested_reports)
        self.reports_enabled = 0
        self.state = STATE_RESETTING
        self.skipping_fragments = False
        self.handed_out_frame = None
        self.reset_written_at_ms = None
        self.last_reading_at_ms = None
        self.write_sequence = {CHANNEL_EXECUTABLE: 0, CHANNEL_CONTROL: 0}
        self.resets_seen = 0
        self.packets_accepted = 0
        self.transfers_ignored = 0

    def next_write(self, now_ms):
        if self.state == STATE_STREAMING and now_ms - self.last_reading_at_ms >= STALE_MS:
            self.state = STATE_RESETTING
            self.reset_written_at_ms = None
        if self.state == STATE_RESETTING:
            if self.reset_written_at_ms is not None and now_ms - self.reset_written_at_ms < RESET_RETRY_MS:
                self.handed_out_frame = None
                return None
            self.handed_out_frame = FRAME_RESET
            return build_frame(
                CHANNEL_EXECUTABLE,
                self.write_sequence[CHANNEL_EXECUTABLE],
                bytes([EXECUTABLE_RESET_COMMAND]),
            )
        if self.state == STATE_ENABLING:
            self.handed_out_frame = FRAME_SET_FEATURE
            report_id, interval_us = self.requested_reports[self.reports_enabled]
            return build_frame(
                CHANNEL_CONTROL,
                self.write_sequence[CHANNEL_CONTROL],
                set_feature_payload(report_id, interval_us),
            )
        self.handed_out_frame = None
        return None

    def write_done(self, now_ms):
        frame = self.handed_out_frame
        self.handed_out_frame = None
        if frame == FRAME_RESET and self.state == STATE_RESETTING:
            self.reset_written_at_ms = now_ms
            self.write_sequence[CHANNEL_EXECUTABLE] += 1
        elif frame == FRAME_SET_FEATURE and self.state == STATE_ENABLING:
            self.write_sequence[CHANNEL_CONTROL] += 1
            self.reports_enabled += 1
            if self.reports_enabled == len(self.requested_reports):
                self.state = STATE_STREAMING
                self.last_reading_at_ms = now_ms

    def read_plan(self, header):
        return read_plan(header)

    def whole_packet(self, transfer):
        if len(transfer) < HEADER_BYTES or is_reserved_length(transfer):
            return None
        length = declared_length(transfer)
        if length < HEADER_BYTES:
            return None
        fits = length <= len(transfer)
        if self.skipping_fragments:
            if transfer[1] & CONTINUATION_FLAG:
                self.skipping_fragments = not fits
                return None
            self.skipping_fragments = False
        if not fits:
            self.skipping_fragments = True
            return None
        return transfer[2], bytes(transfer[HEADER_BYTES:length])

    def on_transfer(self, transfer, now_ms):
        packet = self.whole_packet(transfer)
        if packet is None:
            self.transfers_ignored += 1
            return []
        self.packets_accepted += 1
        channel, payload = packet
        if channel == CHANNEL_EXECUTABLE and payload[:1] == bytes([EXECUTABLE_RESET_COMPLETE]):
            self.state = STATE_ENABLING
            self.reports_enabled = 0
            self.handed_out_frame = None
            self.reset_written_at_ms = None
            self.resets_seen += 1
            return []
        if channel == CHANNEL_INPUT_REPORTS and self.state == STATE_STREAMING:
            readings = parse_reports(payload, self.wanted_report_ids)
            if readings:
                self.last_reading_at_ms = now_ms
            return readings
        return []
