#!/usr/bin/env python3
import argparse
import importlib.util
import itertools
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
MARGIN_MV = 200


class LawViolation(Exception):
    pass


def require(condition, law, message):
    if not condition:
        raise LawViolation('%s violated: %s' % (law, message))


def load_core(core_dir):
    spec = importlib.util.spec_from_file_location('gas_core_under_check', os.path.join(core_dir, 'gas_core.py'))
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def calibrations(core):
    for installed, calibrated, clean_air, load, ratio, curve_a, curve_b, supply in itertools.product(
            (False, True), (False, True), (0.0, -50.0, 30000.0, 90000.0), (0.0, 1000.0, 20000.0),
            (0.0, 4.4), (0.0, 1012.7), (-2.786, 0.0, 1.5), (3300, 5000)):
        yield core.Calibration(installed=installed, calibrated=calibrated, supply_mv=supply, load_resistor_ohm=load,
                               clean_air_resistance_ohm=clean_air, clean_air_ratio=ratio, curve_a=curve_a, curve_b=curve_b)


def may_measure(calibration):
    return (calibration.installed and calibration.calibrated and calibration.clean_air_resistance_ohm > 0
            and calibration.load_resistor_ohm > 0 and calibration.clean_air_ratio > 0
            and calibration.curve_a > 0 and calibration.curve_b < 0)


def check(core):
    checked = 0
    for calibration in calibrations(core):
        previous = None
        any_reading = False
        for millivolts in range(-MARGIN_MV, calibration.supply_mv + MARGIN_MV + 1):
            possible = 0 < millivolts < calibration.supply_mv
            law_at_stake = 'G1' if not may_measure(calibration) else ('G3' if possible else 'G2')
            try:
                value = core.ppm(calibration, millivolts)
            except (ArithmeticError, ValueError) as problem:
                raise LawViolation('%s violated: %d mV raised %r' % (law_at_stake, millivolts, problem))
            checked += 1
            if not may_measure(calibration):
                require(value is None, 'G1', '%r gave %r at %d mV' % (calibration, value, millivolts))
                continue
            if not possible:
                require(value is None, 'G2', '%d mV with a %d mV supply gave %r' % (millivolts, calibration.supply_mv, value))
                continue
            require(value is not None and math.isfinite(value) and value > 0, 'G3', '%d mV gave %r' % (millivolts, value))
            require(previous is None or value >= previous, 'G3',
                    '%d mV gave %r, less than %r one millivolt lower' % (millivolts, value, previous))
            previous = value
            any_reading = True
        status = core.status_text(calibration)
        require((status == 'installed=false') == (not calibration.installed), 'G4', '%r for installed=%s' % (status, calibration.installed))
        require(('calibrated=true' in status.split()) == any_reading, 'G4',
                '%r although a reading is %s' % (status, 'possible' if any_reading else 'not possible'))
    return checked


def main():
    parser = argparse.ArgumentParser(description='Checks the gas laws G1 to G4 on the real gas core.')
    parser.add_argument('--core-dir', default=os.path.join(HERE, '..', 'sentinel_gas'))
    arguments = parser.parse_args()
    try:
        checked = check(load_core(arguments.core_dir))
    except LawViolation as violation:
        print(violation, file=sys.stderr)
        return 1
    print('all gas laws hold: %d voltage and calibration pairs' % checked)
    return 0


if __name__ == '__main__':
    sys.exit(main())
