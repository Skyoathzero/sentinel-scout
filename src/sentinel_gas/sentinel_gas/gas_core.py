import math
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class Calibration:
    installed: bool = False
    calibrated: bool = False
    supply_mv: int = 5000
    load_resistor_ohm: float = 20000.0
    clean_air_resistance_ohm: float = 0.0
    clean_air_ratio: float = 4.4
    curve_a: float = 1012.7
    curve_b: float = -2.786


def sensor_resistance_ohm(calibration, millivolts):
    return calibration.load_resistor_ohm * (calibration.supply_mv - millivolts) / millivolts


def voltage_is_possible(calibration, millivolts):
    return 0 < millivolts < calibration.supply_mv


def can_measure(calibration):
    return (calibration.installed and calibration.calibrated and calibration.clean_air_resistance_ohm > 0.0
            and calibration.load_resistor_ohm > 0.0 and calibration.clean_air_ratio > 0.0
            and calibration.curve_a > 0.0 and calibration.curve_b < 0.0)


def ppm(calibration, millivolts) -> Optional[float]:
    if not can_measure(calibration) or not voltage_is_possible(calibration, millivolts):
        return None
    reference_ohm = calibration.clean_air_resistance_ohm / calibration.clean_air_ratio
    ratio = sensor_resistance_ohm(calibration, millivolts) / reference_ohm
    value = calibration.curve_a * math.pow(ratio, calibration.curve_b)
    return value if math.isfinite(value) else None


def status_text(calibration):
    if not calibration.installed:
        return 'installed=false'
    return 'installed=true calibrated=%s' % ('true' if can_measure(calibration) else 'false')
