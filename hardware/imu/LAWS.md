# Laws for the BNO080 reader core

Written before the code. Each law is a property of
[`bno08x_core.py`](../../src/sentinel_imu/sentinel_imu/bno08x_core.py), the hardware-free core
that decides what to write to the IMU, how many bytes to read, and which readings to accept.
The I2C file handling in `bno08x_i2c.py` only carries bytes for it.

Revised 2026-11-25, before the core was extended from one requested report to several
(orientation, turn rate and acceleration for `sensor_msgs/Imu`). L3, L4, L5 and L7 were
reworded for "every requested report". With one requested report each new text says exactly
what the old text said; the old wording is kept in `VERIFICATION.md`. An accepted law is never
weakened to make a check pass; if a check fails, the code changes.

Terms:

- **Transfer**: the bytes of one I2C read handed to `on_transfer()`.
- **Declared length**: bits 14:0 of the first two bytes of a transfer (header included).
- **Whole packet**: a transfer of at least 4 bytes whose declared length is at least 4, is not
  the reserved `0xFFFF`, and is no larger than the number of bytes in the transfer.
- **Reset notice**: a whole packet on channel 1 whose first payload byte is `1`.
- **Requested reports**: the ordered list of (report ID, interval) pairs the session was
  created with. Supported IDs: accelerometer `0x01`, gyroscope `0x02`, rotation vector `0x05`,
  game rotation vector `0x08`.
- **Observable point**: the moment after any call to `next_write()`, `write_done()`,
  `read_plan()` or `on_transfer()`.

| # | Law |
|---|-----|
| L1 | **Any bytes are safe.** For every byte string, `read_plan()` and `on_transfer()` return without raising. `read_plan()` returns a count between 0 and `MAX_TRANSFER_BYTES`, and returns 0 when the header is shorter than 4 bytes, is the reserved `0xFFFF`, or declares fewer than 4 bytes. |
| L2 | **Whole packets only.** `on_transfer()` acts only on a whole packet, and only on the bytes inside its declared length. A transfer that is cut short has no effect except to start skipping: every continuation fragment that follows it is ignored, up to and including the fragment that completes it, even when a fragment's bytes look like a valid packet. |
| L3 | **No reading before it was asked for.** `on_transfer()` returns readings only while the state is STREAMING. The state is STREAMING only if a reset notice was received, a Set Feature frame for every requested report was then written successfully, and no reset notice has arrived since. |
| L4 | **A reset returns to the start.** After any reset notice the state is ENABLING, whatever it was before. The next `next_write()` returns the Set Feature frame for the first requested report. Each confirmed write moves to the next requested report, in order, and no reading is returned until the last one is confirmed with `write_done()`. |
| L5 | **A reading is a complete, plausible report.** Every reading comes from one report with a requested report ID that lies entirely inside one payload on channel 3, and carries that report ID. Reports with a known but unrequested ID are skipped. Parsing walks the payload report by report using the fixed report sizes and stops at the first unknown report ID or the first report that would run past the payload. A quaternion whose length differs from 1 by more than `UNIT_NORM_TOLERANCE` is not returned. |
| L6 | **Silence is noticed.** If the state is STREAMING and no reading has been accepted for `STALE_MS`, the next `next_write()` leaves STREAMING and returns the reset frame. While RESETTING, the reset frame is offered again only after `RESET_RETRY_MS` have passed since it was last written, so a silent sensor is retried forever but never flooded. |
| L7 | **Only reset and Set Feature frames are ever written.** `next_write()` returns nothing, the reset frame (channel 1, one payload byte `1`) or a Set Feature frame (channel 2, 17 payload bytes naming one requested report and its interval). The length field of each frame equals its real size. `write_done()` without a frame handed out changes nothing. |

## How each law is checked

`verification/check_laws.py` imports the same `bno08x_core.py` that runs on the Pi and checks
L1–L7 after every step of (a) every event sequence up to a fixed depth from a fixed event
alphabet, from three start states, (b) long seeded random event sequences and (c) seeded
random byte strings. The
expected outcome of each event comes from the label the checker gives it, not from the core.
`verification/mutants.py` then plants one bug per law and requires the checker to reject each
one. `verification/run.sh` runs both. Results and remaining holes are in `VERIFICATION.md`.
