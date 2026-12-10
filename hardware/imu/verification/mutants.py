#!/usr/bin/env python3
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCE = open(os.path.join(HERE, '..', '..', '..', 'src', 'sentinel_imu', 'sentinel_imu', 'bno08x_core.py')).read()

MUTANTS = [
    ('L1', 'read_plan trusts a header that declares more than the read limit',
     "    return min(length, MAX_TRANSFER_BYTES)", "    return length"),
    ('L1', 'a two-byte transfer is indexed past its end',
     "        if len(transfer) < HEADER_BYTES or is_reserved_length(transfer):\n            return None\n        length = declared_length(transfer)",
     "        if len(transfer) < 2 or is_reserved_length(transfer):\n            return None\n        length = declared_length(transfer)"),
    ('L2', 'a cut transfer is acted on',
     "        if not fits:\n            self.skipping_fragments = True\n            return None",
     "        if not fits:\n            self.skipping_fragments = True"),
    ('L2', 'the fragment that completes a cut packet is treated as a new packet',
     "            if transfer[1] & CONTINUATION_FLAG:\n                self.skipping_fragments = not fits\n                return None",
     "            if transfer[1] & CONTINUATION_FLAG and not fits:\n                return None"),
    ('L2', 'bytes after the declared length are parsed',
     "        return transfer[2], bytes(transfer[HEADER_BYTES:length])",
     "        return transfer[2], bytes(transfer[HEADER_BYTES:])"),
    ('L3', 'readings are accepted before the feature was enabled',
     "        if channel == CHANNEL_INPUT_REPORTS and self.state == STATE_STREAMING:",
     "        if channel == CHANNEL_INPUT_REPORTS:"),
    ('L3', 'handing out the Set Feature frame counts as written',
     "            self.handed_out_frame = FRAME_SET_FEATURE\n",
     "            self.handed_out_frame = FRAME_SET_FEATURE\n            self.state = STATE_STREAMING\n            self.last_reading_at_ms = now_ms\n"),
    ('L4', 'a reset notice while streaming is ignored',
     "        if channel == CHANNEL_EXECUTABLE and payload[:1] == bytes([EXECUTABLE_RESET_COMPLETE]):",
     "        if channel == CHANNEL_EXECUTABLE and payload[:1] == bytes([EXECUTABLE_RESET_COMPLETE]) and self.state != STATE_STREAMING:"),
    ('L3', 'streaming starts after the first of several Set Feature writes',
     "            if self.reports_enabled == len(self.requested_reports):", "            if self.reports_enabled >= 1:"),
    ('L4', 'a reset notice does not restart the list of reports to enable',
     "            self.state = STATE_ENABLING\n            self.reports_enabled = 0\n", "            self.state = STATE_ENABLING\n"),
    ('L4', 'a reset notice is accepted from any channel',
     "        if channel == CHANNEL_EXECUTABLE and payload[:1] == bytes([EXECUTABLE_RESET_COMPLETE]):",
     "        if payload[:1] == bytes([EXECUTABLE_RESET_COMPLETE]):"),
    ('L5', 'a report that runs past the payload is decoded',
     "        if size is None or offset + size > len(payload):\n            break",
     "        if size is None:\n            break\n        if offset + size > len(payload):\n            payload = payload + bytes(size)"),
    ('L5', 'an unknown report ID is skipped one byte at a time',
     "        if size is None or offset + size > len(payload):\n            break",
     "        if size is None:\n            offset += 1\n            continue\n        if offset + size > len(payload):\n            break"),
    ('L5', 'a quaternion of the wrong length is returned',
     "        if abs(norm - 1.0) > UNIT_NORM_TOLERANCE:\n            return None", "        if norm < 0:\n            return None"),
    ('L5', 'report values are read from the wrong offset',
     "REPORT_VALUES_OFFSET = 4", "REPORT_VALUES_OFFSET = 2"),
    ('L5', 'a known but unrequested report is returned',
     "        if report_id in wanted_report_ids:", "        if report_id in SUPPORTED_REPORTS:"),
    ('L5', 'the gyroscope is scaled with the accelerometer Q point',
     "    REPORT_GYROSCOPE: 1.0 / (1 << 9),", "    REPORT_GYROSCOPE: 1.0 / (1 << 8),"),
    ('L6', 'silence while streaming is never noticed',
     "        if self.state == STATE_STREAMING and now_ms - self.last_reading_at_ms >= STALE_MS:",
     "        if False and self.state == STATE_STREAMING and now_ms - self.last_reading_at_ms >= STALE_MS:"),
    ('L6', 'the reset frame is offered on every call',
     "            if self.reset_written_at_ms is not None and now_ms - self.reset_written_at_ms < RESET_RETRY_MS:",
     "            if False and self.reset_written_at_ms is not None and now_ms - self.reset_written_at_ms < RESET_RETRY_MS:"),
    ('L6', 'the reset is written once and never retried',
     "            if self.reset_written_at_ms is not None and now_ms - self.reset_written_at_ms < RESET_RETRY_MS:",
     "            if self.reset_written_at_ms is not None:"),
    ('L7', 'the frame length field leaves out the header',
     "    length = HEADER_BYTES + len(payload)", "    length = len(payload)"),
    ('L7', 'the Set Feature frame names the wrong report',
     "REPORT_SET_FEATURE, report_id, 0, 0, report_interval_us, 0, 0)", "REPORT_SET_FEATURE, REPORT_ROTATION_VECTOR, 0, 0, report_interval_us, 0, 0)"),
    ('L7', 'every Set Feature frame names the first requested report',
     "self.requested_reports[self.reports_enabled]", "self.requested_reports[0]"),
    ('L7', 'write_done with no frame handed out still counts a write',
     "        frame = self.handed_out_frame\n        self.handed_out_frame = None\n",
     "        frame = self.handed_out_frame\n        self.handed_out_frame = None\n        if frame is None:\n            self.write_sequence[CHANNEL_CONTROL] += 1\n"),
]


def main():
    all_rejected = True
    for law, what, old, new in MUTANTS:
        assert SOURCE.count(old) == 1, 'mutant target not found exactly once: ' + what
        mutant_dir = tempfile.mkdtemp()
        with open(os.path.join(mutant_dir, 'bno08x_core.py'), 'w') as handle:
            handle.write(SOURCE.replace(old, new))
        run = subprocess.run(
            [sys.executable, os.path.join(HERE, 'check_laws.py'), '--core-dir', mutant_dir,
             '--depth', '3', '--random-events', '200000', '--fuzz', '50000'],
            capture_output=True, text=True)
        shutil.rmtree(mutant_dir)
        first_line = (run.stderr.strip().splitlines() or ['(no message)'])[0]
        if run.returncode != 0:
            print('%s  rejected   %-66s -> %s' % (law, what, first_line[:120]))
        else:
            print('%s  SURVIVED   %s' % (law, what))
            all_rejected = False
    print('ALL PLANTED BUGS REJECTED' if all_rejected else 'SOME PLANTED BUGS SURVIVED')
    return 0 if all_rejected else 1


if __name__ == '__main__':
    sys.exit(main())
