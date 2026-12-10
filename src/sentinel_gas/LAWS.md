# Laws for the gas reading

Written on 2026-12-03. Each law is a property of `sentinel_gas/gas_core.py`, which turns the
voltage of the MQ-4 pin into ppm. The node around it only reads parameters and topics. The file
was put on disk a few minutes after the first version of the core, in the same sitting; the
laws were what the core was written to.

| # | Law |
|---|-----|
| G1 | **No reading without a calibrated sensor.** `ppm` returns nothing unless the calibration says installed and calibrated, the clean-air resistance, the load resistor and the clean-air ratio are above 0, `curve_a` is above 0 and `curve_b` is below 0. |
| G2 | **No reading from an impossible voltage.** `ppm` returns nothing unless the voltage is above 0 and below the supply voltage. |
| G3 | **A reading is a number that follows the gas.** Whenever `ppm` returns a value it is finite and above 0, and a higher voltage never gives a lower value. |
| G4 | **The status says what is true.** The status text is `installed=false` exactly when the calibration says not installed, and says `calibrated=true` exactly when some voltage would give a reading. |

Checked by `verification/check_laws.py` over every voltage from −200 mV to supply + 200 mV
for a set of calibrations, with planted bugs in `verification/mutants.py`.
