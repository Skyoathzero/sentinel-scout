# sentinel_gas

Turns the MQ-4 pin voltage that the motor controller reports (`/base/mq4_millivolts`) into ppm
on `/gas/ppm`, and says on `/gas/status` whether a sensor is installed and calibrated.

**The MQ-4 is not installed** (`config/gas.yaml`: `installed: false`), so the node publishes
`installed=false` and no ppm. The pin floats and reads about 215 mV; that number is never
turned into a gas reading.

When the sensor is fitted:

1. Let it warm up in clean air for at least 24 hours the first time (see its datasheet).
2. Read `/base/mq4_millivolts` in clean air and compute the sensor resistance:
   `load_resistor_ohm × (supply_mv − millivolts) ÷ millivolts`. Write it into
   `clean_air_resistance_ohm`.
3. Check `load_resistor_ohm` against the resistor on your module and `supply_mv` against the
   voltage on its VCC pin.
4. Set `installed: true` and `calibrated: true`.

The curve constants (`curve_a` 1012.7, `curve_b` −2.786, clean-air ratio 4.4) are starting
values read off the MQ-4 datasheet's methane curve as commonly published. They have not been
checked against a known gas concentration here; treat ppm as indicative until they are.

Laws and checks: [LAWS.md](LAWS.md), `sh verification/run.sh` (all four laws hold over
5,242,752 voltage and calibration pairs; 8 planted bugs rejected, each by its own law;
label: reproduced on the real code, exhaustive over the listed calibrations).
