# Verification report: BNO080 reader core

Date: 2026-11-25. Code: [`bno08x_core.py`](../../src/sentinel_imu/sentinel_imu/bno08x_core.py).
Laws: `LAWS.md`. Run it yourself: `verification/run.sh` (about 1 minute).

## Result

All 7 laws hold in every check, and every planted bug was rejected.

| Law | Label | How it was checked | Planted bugs the checker rejected |
|---|---|---|---|
| L1 Any bytes are safe | reproduced on the real code (bounded) | 300,000 seeded random byte transfers plus junk transfers in every sequence | `read_plan` not capped at the read limit; a two-byte transfer indexed past its end |
| L2 Whole packets only | reproduced on the real code (bounded) | whole-session comparison after every ignored transfer | a cut transfer acted on; the completing fragment treated as a new packet; bytes after the declared length parsed |
| L3 No reading before it was asked for | reproduced on the real code (bounded) | state and reading count after every step | readings accepted in any state; handing out the Set Feature frame counted as written; streaming after the first of several Set Feature writes |
| L4 A reset returns to the start | reproduced on the real code (bounded) | state, enabled-report count and next frame after every reset notice | reset notice ignored while streaming; reset notice accepted from any channel; reset notice not restarting the report list |
| L5 A reading is a complete, plausible report | reproduced on the real code (bounded) | report ID and decoded values compared with expected ones (the quaternion with a report captured from the real sensor) | report running past the payload decoded; unknown report ID skipped byte by byte; wrong-length quaternion returned; values read from the wrong offset; unrequested report returned; gyroscope scaled with the accelerometer's Q point |
| L6 Silence is noticed | reproduced on the real code (bounded) | expected frame at every write opportunity | silence never noticed; reset offered on every call; reset never retried |
| L7 Only reset and Set Feature frames are ever written | reproduced on the real code (bounded) | frame bytes and length field at every write, sequence numbers after every step | length field without the header; wrong report named; every frame naming the first report; `write_done` with no frame counted as a write |

"Reproduced on the real code" = the checker imports the same `bno08x_core.py` that runs on the
Pi. "Bounded" = the laws were checked after every step of:

- every sequence of 4 events from a 33-event alphabet (27 transfers: whole, cut, junk, with and
  without the continuation flag; a successful and a failed write; time advances of 100 / 600 /
  1100 / 2100 ms), from power-on, from part-way through enabling and from the streaming state,
  with three requested reports (`0x08`, `0x02`, `0x01`): 3,557,763 sequences;
- 2,000,000 seeded random events in sequences of 400;
- 300,000 seeded random byte transfers.

This is exhaustive checking inside those bounds, not a mathematical proof for all possible runs.
The expected outcome of each event comes from a reference written from the laws, so a mistake
shared by the laws and the reference would not be caught.

All 24 planted bugs were rejected. The same check was also run once at depth 5
(`check_laws.py --depth 5`, 12 minutes): 117,406,179 sequences, all laws hold. Before the core
was extended, the one-report version was checked to depth 5 as well (41,022,298 sequences from
two start states, 29-event alphabet).

## Law wording changed on 2026-11-25

The core now takes a list of requested reports. Four laws were reworded before the code
changed. With one requested report the new text reduces to the old text.

| Law | Old wording | New wording |
|---|---|---|
| L3 | "...the Set Feature frame was then written successfully..." | "...a Set Feature frame for every requested report was then written successfully..." |
| L4 | "The next `next_write()` returns the Set Feature frame, and no reading is returned until that write is confirmed" | "...returns the Set Feature frame for the first requested report. Each confirmed write moves to the next requested report, in order, and no reading is returned until the last one is confirmed" |
| L5 | "Every reading comes from one report of the requested report ID..." | "...one report with a requested report ID... and carries that report ID. Reports with a known but unrequested ID are skipped." |
| L7 | "Only two frames are ever written... the Set Feature frame (...naming the requested report and interval)" | "Only reset and Set Feature frames are ever written... a Set Feature frame (...naming one requested report and its interval)" |

## One finding while checking

The first planted-bug run let one bug survive: a report cut off after its first component was
padded with zeros and decoded. The zero padding made the quaternion fail the length check, so
no reading came out and the checker saw nothing wrong. The law and the code were left as they
were; the checker's cut report now carries a first component of exactly 1.0, so zero padding
produces a plausible quaternion and the planted bug is rejected.

## Measured on the sensor (2026-11-25)

Read from the wired GY-BNO080 at `0x4b` on `i2c-0`:

- A 4-byte header read does not consume the packet. Reading again returns the same length with
  the continuation flag set, so every full read carries that flag.
- After a soft reset the sensor sent its 276-byte advertisement on channel 0, an initialise
  response on channel 2 and the reset notice (`05 80 01 01 01`) on channel 1, within 0.3 s.
- The advertisement's own report-length table lists `0x05`: 14, `0x08`: 12, `0xFB`: 5 and
  `0xFA`: 5 bytes, matching `REPORT_BYTES`.
- After the Set Feature frame for report `0x08` at 50 ms the sensor answered with a Get Feature
  response and then sent 20 reports in 1.2 s, each with a quaternion of length 1.000.
- Under the reader, `/state` reported 20.0 readings per second, accuracy 3, and
  `resets_seen: 2` at start-up (the stale power-on notice and the answer to the reader's reset).
- 2026-11-25, three reports at 20 ms under `imu_node`: `/imu/data` at 49.9 messages a second.
  At rest the gyroscope read 0.0 rad/s on all axes and the accelerometer
  (-0.11, 1.38, 9.39) m/s², length 9.49. The tilt implied by gravity (about 8.4°) agrees with
  the quaternion (about 8.3°), which confirms the accelerometer's Q8 scale; the length is
  about 3 % under 9.8, as expected of an uncalibrated accelerometer. The gyroscope's Q9 scale
  was taken from the SH-2 manual and has not been checked against a known turn.

## Open holes (not covered by any law)

1. **The I2C layer and the node** (`bno08x_i2c.py`, `imu_node.py`: opening and locking the
   bus, the poll timer, pairing each orientation with the latest turn rate and acceleration)
   have no laws. They were only run on the Pi.
2. **Sequence numbers are not checked.** A dropped or repeated packet is not detected. A
   repeated report would be accepted as a new reading.
3. **A fragment is recognised only by its continuation flag.** While skipping, the reader drops
   exactly the fragments that follow a cut transfer. If the sensor resets in the middle of that,
   the first packet after the reset is dropped too. If that packet is the reset notice, the
   reader recovers only through L6, about 2 s later.
4. **Packets larger than 512 bytes are dropped, not reassembled.** None was seen from this
   sensor; the largest was 276 bytes.
5. **Only four reports are decoded** (`0x01`, `0x02`, `0x05`, `0x08`). Any other report in a
   payload stops parsing there and drops the rest of that payload.
6. **Vector readings have no plausibility check.** A quaternion must have length 1; a turn rate
   or acceleration is accepted whatever its size.
7. **Depth.** Bugs that need more than 5 specific events in a row, outside what the random runs
   hit, are not excluded.

## Assumptions left outside the laws

- The caller passes a millisecond clock that never goes backwards.
- The caller calls `write_done()` only after the frame from the latest `next_write()` was
  written without error.
- The quaternion is in the sensor's own axes. Nothing ties it to the robot frame, and the
  sensor has not been calibrated or compared with a reference angle.
- The I2C address stays `0x4b` (or `0x4a`) and no other device shares the bus.
