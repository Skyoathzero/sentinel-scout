#!/usr/bin/env python3
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCE = open(os.path.join(HERE, '..', 'sentinel_gas', 'gas_core.py')).read()

MUTANTS = [
    ('G1', 'a sensor that is not installed still gives readings',
     "    return (calibration.installed and calibration.calibrated and calibration.clean_air_resistance_ohm > 0.0",
     "    return (calibration.calibrated and calibration.clean_air_resistance_ohm > 0.0"),
    ('G1', 'an uncalibrated sensor still gives readings',
     "    return (calibration.installed and calibration.calibrated and calibration.clean_air_resistance_ohm > 0.0",
     "    return (calibration.installed and calibration.clean_air_resistance_ohm > 0.0"),
    ('G1', 'a rising curve is accepted',
     "            and calibration.curve_a > 0.0 and calibration.curve_b < 0.0)", "            and calibration.curve_a > 0.0)"),
    ('G2', 'a voltage at the supply rail gives a reading',
     "    return 0 < millivolts < calibration.supply_mv", "    return 0 < millivolts <= calibration.supply_mv"),
    ('G2', 'a negative voltage gives a reading',
     "    return 0 < millivolts < calibration.supply_mv", "    return millivolts != 0 and millivolts < calibration.supply_mv"),
    ('G3', 'the resistance is computed upside down, so more gas reads as less',
     "    return calibration.load_resistor_ohm * (calibration.supply_mv - millivolts) / millivolts",
     "    return calibration.load_resistor_ohm * millivolts / (calibration.supply_mv - millivolts)"),
    ('G4', 'the status claims a calibration that cannot give a reading',
     "    return 'installed=true calibrated=%s' % ('true' if can_measure(calibration) else 'false')",
     "    return 'installed=true calibrated=%s' % ('true' if calibration.calibrated else 'false')"),
    ('G4', 'the status hides an installed sensor',
     "    if not calibration.installed:\n        return 'installed=false'", "    if not calibration.calibrated:\n        return 'installed=false'"),
]


def main():
    all_rejected = True
    for law, what, old, new in MUTANTS:
        assert SOURCE.count(old) == 1, 'mutant target not found exactly once: ' + what
        mutant_dir = tempfile.mkdtemp()
        with open(os.path.join(mutant_dir, 'gas_core.py'), 'w') as handle:
            handle.write(SOURCE.replace(old, new))
        run = subprocess.run([sys.executable, os.path.join(HERE, 'check_laws.py'), '--core-dir', mutant_dir],
                             capture_output=True, text=True)
        shutil.rmtree(mutant_dir)
        first_line = (run.stderr.strip().splitlines() or ['(no message)'])[0]
        if run.returncode == 0:
            print('%s  SURVIVED   %s' % (law, what))
            all_rejected = False
        elif first_line.split(' violated')[0] != law:
            print('%s  WRONG LAW  %-66s -> %s' % (law, what, first_line[:110]))
            all_rejected = False
        else:
            print('%s  rejected   %-66s -> %s' % (law, what, first_line[:110]))
    print('ALL %d PLANTED BUGS REJECTED BY THEIR OWN LAW' % len(MUTANTS) if all_rejected else 'SOME PLANTED BUGS WERE NOT REJECTED BY THEIR LAW')
    return 0 if all_rejected else 1


if __name__ == '__main__':
    sys.exit(main())
