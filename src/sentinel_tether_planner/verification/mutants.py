#!/usr/bin/env python3
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
HEADER = os.path.join(HERE, '..', 'include', 'sentinel_tether_planner', 'tether_rule.hpp')
SOURCE = open(HEADER).read()

MUTANTS = [
    ('P1', 'a path is judged although no tether is installed',
     "  if (!limits.installed || path.empty()) {", "  if (path.empty()) {"),
    ('P2', 'the way home is refused when the length estimate is unknown',
     "  if (goal_from_anchor <= start_from_anchor) {\n    return Verdict::ACCEPT;\n  }",
     "  if (goal_from_anchor <= start_from_anchor && estimate_known) {\n    return Verdict::ACCEPT;\n  }"),
    ('P2', 'a path that ends exactly as far out as it starts counts as outward',
     "  if (goal_from_anchor <= start_from_anchor) {", "  if (goal_from_anchor < start_from_anchor) {"),
    ('P3', 'the reach ignores the slack factor',
     "  if (goal_from_anchor * limits.slack_factor > usable_length_m(limits)) {", "  if (goal_from_anchor > usable_length_m(limits)) {"),
    ('P3', 'the reach ignores the margin',
     "  if (goal_from_anchor * limits.slack_factor > usable_length_m(limits)) {", "  if (goal_from_anchor * limits.slack_factor > limits.max_length_m) {"),
    ('P4', 'an outward path is accepted with no length estimate',
     "  if (!estimate_known) {\n    return Verdict::REFUSE_LENGTH_UNKNOWN;\n  }", "  if (!estimate_known) {\n    return Verdict::ACCEPT;\n  }"),
    ('P4', 'the length of the path is not added to what is already paid out',
     "  if (paid_out_estimate_m + limits.slack_factor * path_length_m(path) > usable_length_m(limits)) {",
     "  if (paid_out_estimate_m > usable_length_m(limits)) {"),
    ('P4', 'the path is measured as the straight line from start to goal',
     "    total += distance_m(path[index - 1], path[index]);\n  }\n  return total;",
     "    total += distance_m(path[index - 1], path[index]);\n  }\n  return path.empty() ? total : distance_m(path.front(), path.back());"),
]


def build_and_run(include_dir, cases):
    binary = os.path.join(tempfile.mkdtemp(), 'check_rule')
    compiled = subprocess.run(['c++', '-std=c++17', '-O2', '-I', include_dir, os.path.join(HERE, 'check_rule.cpp'), '-o', binary],
                              capture_output=True, text=True)
    if compiled.returncode != 0:
        return 2, compiled.stderr.strip().splitlines()[0]
    run = subprocess.run([binary, str(cases)], capture_output=True, text=True)
    shutil.rmtree(os.path.dirname(binary))
    return run.returncode, (run.stderr.strip().splitlines() or run.stdout.strip().splitlines() or ['(no message)'])[0]


def main():
    all_rejected = True
    for law, what, old, new in MUTANTS:
        assert SOURCE.count(old) == 1, 'mutant target not found exactly once: ' + what
        include_dir = tempfile.mkdtemp()
        os.makedirs(os.path.join(include_dir, 'sentinel_tether_planner'))
        with open(os.path.join(include_dir, 'sentinel_tether_planner', 'tether_rule.hpp'), 'w') as handle:
            handle.write(SOURCE.replace(old, new))
        code, first_line = build_and_run(include_dir, 400000)
        shutil.rmtree(include_dir)
        if code == 0:
            print('%s  SURVIVED   %s' % (law, what))
            all_rejected = False
        elif first_line.split(' violated')[0] != law:
            print('%s  WRONG LAW  %-70s -> %s' % (law, what, first_line[:110]))
            all_rejected = False
        else:
            print('%s  rejected   %-70s -> %s' % (law, what, first_line[:90]))
    print('ALL %d PLANTED BUGS REJECTED BY THEIR OWN LAW' % len(MUTANTS) if all_rejected else 'SOME PLANTED BUGS WERE NOT REJECTED BY THEIR LAW')
    return 0 if all_rejected else 1


if __name__ == '__main__':
    sys.exit(main())
