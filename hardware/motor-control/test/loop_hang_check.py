#!/usr/bin/env python3
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

import staged_test

LOOP_WATCHDOG_S = 1.0
RESTART_ALLOWANCE_S = 1.5
RESTART_LIMIT_S = LOOP_WATCHDOG_S + RESTART_ALLOWANCE_S
WAIT_PAST_LIMIT_S = 2.0
TEST_REPORT_WAIT_S = 1.0
TEST_REPORT_PREFIX = 'DIAG '
ACKNOWLEDGEMENT = 'OK HANG'
BOOT_STEP_COUNT = 4
LAW_CASE = 'HANG CUT'
PLANTED_BUGS = (
    ('HANG KEEP', 'the watchdog interrupt leaves the pad high'),
    ('HANG UNWATCHED', 'the loop is not watched at all'),
)


def test_report_fields(line):
    fields = {}
    for word in line[len(TEST_REPORT_PREFIX):].split():
        name, _, value = word.partition('=')
        fields[name] = int(value)
    return fields


def read_test_report(link):
    deadline = time.monotonic() + TEST_REPORT_WAIT_S
    while True:
        line = link.read_line(deadline)
        if line is None:
            return None
        if line.startswith(TEST_REPORT_PREFIX):
            return line


def boot_the_test_build(link):
    lines, ready = staged_test.boot_lines_after_reset(link)
    if not ready or lines[-1] != staged_test.EXPECTED_BANNER:
        raise SystemExit('no "%s" after a reset on this port' % staged_test.EXPECTED_BANNER)
    if read_test_report(link) is None:
        raise SystemExit('this firmware is not the loop-hang test build (compile with -DSENTINEL_LOOP_HANG_TEST)')
    return lines


def stop_the_loop(link, command):
    link.send(command)
    sent = time.monotonic()
    deadline = sent + RESTART_LIMIT_S + WAIT_PAST_LIMIT_S
    observed = {'command': command, 'acknowledged': False, 'restarted_after_s': None,
                'boot_steps': [], 'banner': None, 'test_report': None, 'lines': []}
    while True:
        line = link.read_line(deadline)
        if line is None:
            return observed
        observed['lines'].append(line)
        if line == ACKNOWLEDGEMENT:
            observed['acknowledged'] = True
        elif line.startswith('BOOT '):
            observed['boot_steps'].append(line)
        elif line.startswith('READY '):
            observed['restarted_after_s'] = round(time.monotonic() - sent, 3)
            observed['banner'] = line
        elif line.startswith(TEST_REPORT_PREFIX) and observed['banner'] is not None:
            observed['test_report'] = test_report_fields(line)
            return observed


def ways_law_13_is_broken(observed):
    broken = []
    if not observed['acknowledged']:
        broken.append('the test build did not confirm that it stopped its loop')
    if observed['restarted_after_s'] is None:
        broken.append('no restart within %.1f s of the loop stopping' % (RESTART_LIMIT_S + WAIT_PAST_LIMIT_S))
        return broken
    if observed['restarted_after_s'] > RESTART_LIMIT_S:
        broken.append('restart took %.2f s, limit %.2f s' % (observed['restarted_after_s'], RESTART_LIMIT_S))
    if observed['banner'] != staged_test.EXPECTED_BANNER:
        broken.append('restarted as "%s"' % observed['banner'])
    steps = observed['boot_steps']
    if len(steps) != BOOT_STEP_COUNT:
        broken.append('%d boot steps instead of %d' % (len(steps), BOOT_STEP_COUNT))
    for step in steps:
        if ' stby_pad=0 ' not in step or ' in_pads=0000 ' not in step or not step.endswith(' pwm=0 0 0 0'):
            broken.append('outputs not off at "%s"' % step)
    report = observed['test_report']
    if report is None:
        broken.append('no test report after the restart')
        return broken
    if report.get('hook_ran') != 1:
        broken.append('the watchdog interrupt hook did not run')
    if report.get('probe_after_hook') != 0:
        broken.append('the pad was still high after the watchdog interrupt')
    return broken


def main():
    parser = argparse.ArgumentParser(
        description='Checks law L13 on the ESP32: a stopped main loop loses its driver enable pad after 1 s '
                    'and the controller restarts disarmed. Needs the SENTINEL_LOOP_HANG_TEST build. '
                    'Never sends ARM; a spare pad (GPIO2) stands in for STBY.')
    parser.add_argument('--port', required=True, help='serial device of the ESP32')
    parser.add_argument('--report-dir', default='loop-hang-reports')
    arguments = parser.parse_args()

    link = staged_test.SerialLink(arguments.port)
    evidence = {'utc': time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()), 'port': arguments.port,
                'restart_limit_s': RESTART_LIMIT_S, 'cases': []}
    try:
        first_boot = boot_the_test_build(link)
        evidence['boot_has_watchdog_error_line'] = any('task_wdt' in line for line in first_boot)

        observed = stop_the_loop(link, LAW_CASE)
        broken = ways_law_13_is_broken(observed)
        law_holds = not broken
        evidence['cases'].append({'observed': observed, 'broken': broken, 'planted_bug': None})
        print('L13 on the real chip (%s): %s' % (LAW_CASE, 'HOLDS' if law_holds else 'BROKEN: ' + '; '.join(broken)))
        if observed['restarted_after_s'] is not None:
            print('  restarted %.2f s after the loop stopped, test report %s'
                  % (observed['restarted_after_s'], observed['test_report']))

        every_bug_rejected = True
        for command, description in PLANTED_BUGS:
            boot_the_test_build(link)
            observed = stop_the_loop(link, command)
            broken = ways_law_13_is_broken(observed)
            every_bug_rejected = every_bug_rejected and bool(broken)
            evidence['cases'].append({'observed': observed, 'broken': broken, 'planted_bug': description})
            print('planted bug "%s" (%s): %s' % (description, command,
                                                  'REJECTED: ' + '; '.join(broken) if broken else 'NOT REJECTED'))
            if observed['test_report'] is not None:
                print('  test report %s' % observed['test_report'])
        boot_the_test_build(link)
    finally:
        link.close()

    evidence['law_holds'] = law_holds
    evidence['every_planted_bug_rejected'] = every_bug_rejected
    os.makedirs(arguments.report_dir, exist_ok=True)
    path = os.path.join(arguments.report_dir, 'loop-hang-%s.json' % evidence['utc'])
    with open(path, 'w') as stream:
        json.dump(evidence, stream, indent=1)
    print('watchdog error line in the boot log: %s' % ('yes' if evidence['boot_has_watchdog_error_line'] else 'no'))
    print('Evidence: %s' % path)
    if law_holds and every_bug_rejected:
        print('L13 HOLDS AND BOTH PLANTED BUGS WERE REJECTED')
        return 0
    print('L13 CHECK FAILED')
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
