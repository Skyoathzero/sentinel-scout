#!/usr/bin/env python3
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCE = open(os.path.join(HERE, '..', 'sentinel_tether', 'tether_core.py')).read()

MUTANTS = [
    ('T1', 'an estimate is given although no tether is installed',
     "    if not installed or slack_factor < 1.0 or not trail or pose is None:", "    if slack_factor < 1.0 or not trail or pose is None:"),
    ('T1', 'a slack factor below 1 is accepted',
     "    if not installed or slack_factor < 1.0 or not trail or pose is None:", "    if not installed or not trail or pose is None:"),
    ('T2', 'only the straight line from the last breadcrumb is counted',
     "    along_the_trail = polyline_length_m(trail) + math.hypot(pose[0] - last[0], pose[1] - last[1])",
     "    along_the_trail = math.hypot(pose[0] - last[0], pose[1] - last[1])"),
    ('T3', 'the stretch from the last breadcrumb to the robot is left out',
     "    along_the_trail = polyline_length_m(trail) + math.hypot(pose[0] - last[0], pose[1] - last[1])",
     "    along_the_trail = polyline_length_m(trail)"),
    ('T3', 'the last stretch is counted twice',
     "    along_the_trail = polyline_length_m(trail) + math.hypot(pose[0] - last[0], pose[1] - last[1])",
     "    along_the_trail = polyline_length_m(trail) + 2 * math.hypot(pose[0] - last[0], pose[1] - last[1])"),
]


def main():
    all_rejected = True
    for law, what, old, new in MUTANTS:
        assert SOURCE.count(old) == 1, 'mutant target not found exactly once: ' + what
        mutant_dir = tempfile.mkdtemp()
        with open(os.path.join(mutant_dir, 'tether_core.py'), 'w') as handle:
            handle.write(SOURCE.replace(old, new))
        run = subprocess.run([sys.executable, os.path.join(HERE, 'check_laws.py'), '--core-dir', mutant_dir, '--cases', '50000'],
                             capture_output=True, text=True)
        shutil.rmtree(mutant_dir)
        first_line = (run.stderr.strip().splitlines() or ['(no message)'])[0]
        if run.returncode == 0:
            print('%s  SURVIVED   %s' % (law, what))
            all_rejected = False
        elif first_line.split(' violated')[0] != law:
            print('%s  WRONG LAW  %-62s -> %s' % (law, what, first_line[:110]))
            all_rejected = False
        else:
            print('%s  rejected   %-62s -> %s' % (law, what, first_line[:110]))
    print('ALL %d PLANTED BUGS REJECTED BY THEIR OWN LAW' % len(MUTANTS) if all_rejected else 'SOME PLANTED BUGS WERE NOT REJECTED BY THEIR LAW')
    return 0 if all_rejected else 1


if __name__ == '__main__':
    sys.exit(main())
