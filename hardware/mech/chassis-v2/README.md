# Sentinel Scout chassis v2: print and assembly guide

Six printed parts replace the old base plate, motor mounts, standoffs and top deck. Motors,
wheels and all electronics stay the same. Outer size, wheel positions and standoff positions are
unchanged (130 x 200 mm plates, 137.6 mm wheelbase).

**Status, 11 December 2026.** The parts were printed and the rover is built on them. The assembly
model and the assembly guide show the electronics as first designed, with a hand-wired perfboard,
an emergency stop and an MQ-4 gas sensor. The rover as built uses one 4-channel TB6612FNG driver
board instead of the perfboard, and the emergency stop and gas sensor are not fitted. The
electrical schematic is not published yet.

## Print these (STL files are already in print orientation)

| File | Qty | Time (approx.) | Notes |
|---|---|---|---|
| `fit_coupon.stl` | 1 | 20 min | **Print first.** Lay the LiDAR, Orange Pi, a motor, the rocker switch and the E-stop on it. |
| `base_plate.stl` | 1 | 4 h | Flat, no supports. |
| `top_deck.stl` | 1 | 3.5 h | Flat, no supports. Posts and pads face up. |
| `motor_mount.stl` | 4 | 25 min each | As exported (flat base down), no supports. Same part for all four corners. |
| `standoff.stl` | 4 | 20 min each | Standing up, wide foot down. Add a brim if they wobble. |
| `clamp_tab.stl` | 2 | 2 min | One is a spare. |

PLA or PETG, 0.2 mm layers, 3 walls, 20–30 % infill. No supports anywhere.

## Screws (no nuts needed: the screws cut their own thread in the plastic)

| Where | Screw | Qty |
|---|---|---|
| Motor bracket to base plate, from below | M3 x 10 | 16 |
| Standoff to base plate (from below) and to top deck (from above) | M3 x 10 | 8 |
| Motor to bracket (through the wall slots) | M3 x 6 | 8 |
| Orange Pi to its posts | M3 x 8 | 4 |
| Perfboard clamp tab | M3 x 8 | 1 |
| **RPLIDAR to deck, from below** | **M2.5 x 10** | **4** |

The LiDAR's threads are M2.5: an M3 screw cannot go in. Everything else is M3.
Do not use motor screws longer than 6 mm: they would reach the gears.
Also needed: about 10 small zip ties (2.5 mm), two 20 mm velcro straps, double-sided foam tape.

## Why these should fit

- **LiDAR:** hole pattern from the Slamtec A1M8 datasheet (fig. 5-2): two holes 56 mm apart at the
  round end, two 40 mm apart at the tail, 70 mm between the rows. The LiDAR sits on 2 mm pads.
- **Orange Pi 4 Pro:** 58 x 49 mm pattern, 3.0 mm holes (manual section 1.6). M3 screws pass.
- **Motors:** two M3 face holes 17 mm apart; the bracket has slots that accept 15–19 mm.
- Holes are drawn 0.4 mm oversize (3.4 mm for M3 to pass, 2.8 mm for M3 to thread) because printed holes come out tight.
- Parts whose hole positions vary by seller (perfboard, buck, Q1 board, MQ-4, IMU, LiDAR USB adapter)
  are held by a cradle, a clamp, zip ties or foam tape instead of screws.

Still measure before the long prints: the rocker switch cutout is 19.4 x 13.2 mm (KCD1 size). A bigger
switch needs a bigger cutout in `top_deck.py`.

## Assembly order

1. Screw the four motor brackets onto the base plate from below (4 x M3 x 10 each).
2. Lay each motor in its cradle, boss through the wall hole, and fix it with 2 x M3 x 6 from outside.
3. Screw the four standoffs on from below.
4. Perfboard: slide the front edge under the two front hooks, lower the back, add the clamp tab (M3 x 8).
   Keep 4 mm free at each corner of the board when soldering.
5. Battery between the rail and the fuses, two straps through the slots. Fuses zip-tied at the right edge.
   MQ-4 on its front pad with foam tape.
6. On the top deck: LiDAR (4 x M2.5 x 10 from below, tail to the rear), Orange Pi (4 x M3 x 8), rocker
   switch, E-stop, IMU on its pad with foam tape. Under the deck: Q1 board and buck with foam tape and two zip ties each.
7. Wire the electronics, then screw the deck onto the standoffs (4 x M3 x 10).

## Files

Each part is one FreeCAD script (`base_plate.py`, `top_deck.py`, `motor_mount.py`, `standoff.py`,
`clamp_tab.py`, `fit_coupon.py`) with its dimensions at the top; shared numbers are in `chassis.py`.
`build_parts.py` rebuilds all parts; `assembly.py` builds the whole robot with every cable and all
41 screws and checks for collisions (`assembly.log`). `sentinel_assembly.step` is the whole robot and
`base_level_assembly.step` is the base level alone. `assembly-guide/index.html` is the eight-step
assembly guide with pictures, and `renders/` holds the pictures of the parts.
