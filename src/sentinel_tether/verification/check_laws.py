#!/usr/bin/env python3
import argparse
import importlib.util
import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TOLERANCE_M = 1e-9


class LawViolation(Exception):
    pass


def require(condition, law, message):
    if not condition:
        raise LawViolation('%s violated: %s' % (law, message))


def load_core(core_dir):
    spec = importlib.util.spec_from_file_location('tether_core_under_check', os.path.join(core_dir, 'tether_core.py'))
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def check(core, cases, seed):
    rng = random.Random(seed)
    for _ in range(cases):
        trail = [(rng.uniform(-8, 8), rng.uniform(-8, 8)) for _ in range(rng.randint(0, 12))]
        pose = None if rng.random() < 0.15 else (rng.uniform(-8, 8), rng.uniform(-8, 8))
        installed = rng.random() < 0.7
        slack = rng.choice((0.0, 0.5, 0.99, 1.0, 1.1, 1.5))
        value = core.paid_out_estimate_m(installed, slack, trail, pose)
        if not installed or slack < 1.0 or not trail or pose is None:
            require(value is None, 'T1', 'installed=%s slack=%s trail of %d pose %r gave %r' % (installed, slack, len(trail), pose, value))
            continue
        require(value is not None and math.isfinite(value), 'T1', 'no estimate although everything is known')
        straight = math.hypot(pose[0] - trail[0][0], pose[1] - trail[0][1])
        trail_length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(trail, trail[1:]))
        require(value >= straight - TOLERANCE_M, 'T2', 'estimate %.3f m, straight line home %.3f m' % (value, straight))
        require(value >= trail_length - TOLERANCE_M, 'T2', 'estimate %.3f m, the trail alone is %.3f m' % (value, trail_length))
        with_crumb = core.paid_out_estimate_m(installed, slack, trail + [pose], pose)
        require(with_crumb is not None and abs(with_crumb - value) <= 1e-6, 'T3',
                'estimate %.6f m became %r after dropping a breadcrumb at the robot' % (value, with_crumb))
    return cases


def main():
    parser = argparse.ArgumentParser(description='Checks the tether laws T1 to T3 on the real tether core.')
    parser.add_argument('--core-dir', default=os.path.join(HERE, '..', 'sentinel_tether'))
    parser.add_argument('--cases', type=int, default=300000)
    parser.add_argument('--seed', type=int, default=20261203)
    arguments = parser.parse_args()
    try:
        checked = check(load_core(arguments.core_dir), arguments.cases, arguments.seed)
    except LawViolation as violation:
        print(violation, file=sys.stderr)
        return 1
    print('all tether laws hold: %d random trails (seed %d)' % (checked, arguments.seed))
    return 0


if __name__ == '__main__':
    sys.exit(main())
