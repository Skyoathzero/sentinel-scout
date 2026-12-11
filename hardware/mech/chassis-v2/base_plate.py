# Sentinel Scout base plate v2 (130 x 200 x 5 mm). Print flat, as modelled, no supports.
# Carries: 4 motor cradle brackets, 4 standoffs, the 7 x 9 cm perfboard (slide-in cradle +
# one clamp screw), the battery (rail, nubs, 2 strap slots), the inline fuses (tie slots)
# and the MQ-4 gas sensor (front pad). Every screw is M3.
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from chassis import *
import motor_mount

COLOR = (0.93, 0.45, 0.12)

# ---- perfboard cradle (robot-left) -----------------------------------------------
PB = (-78.0, -8.0, 70.0, 90.0)      # board corner x, y and size (x = toward the battery)
PB_LEDGE = 5.0                      # board underside above the plate (room for solder joints)
PB_T = 1.6
PB_PAD = 3.5                        # corner support pads: keep 4 mm free at each board corner
PB_CLAMP = (-48.0, PB[1] + PB[3] + 4.3)          # clamp boss behind the rear edge (also the rear stop)
PB_WINDOW = (-43.0, 37.0, 46.0, 60.0)            # opening under the board
# ---- battery bay (robot-right of the perfboard) ---------------------------------
BAT = (34.0, 106.0, 25.0); BAT_C = (-99.0, 43.5)
RAIL_X = (-81.0, -78.5); RAIL_H = 8.0            # shared wall between battery and perfboard
STRAP_Y = (20.0, 67.0); STRAP = (3.5, 22.0)      # slots for a 20 mm velcro strap
STRAP_X = (-118.75, -79.75)
NUBS = ((-6.0, 2.0), (32.0, 36.5), (93.8, 97.8))    # clear of the strap slots and the fuse holders
# ---- fuses (right wall) and gas sensor (front) --------------------------------------
FUSE_TIE_Y = (51.5, 83.0); FUSE_TIE_X = -116.9
MQ_C = (X0, -47.8); MQ = (32.0, 20.0); MQ_LEDGE = 3.0

def build():
    zt = PLATE_TOP
    s = slab(X_MIN, Y_MIN, X_MAX, Y_MAX, PLATE_Z, PLATE_T)
    adds, cuts = [], []
    thru = lambda x, y, d: hole(x, y, d, PLATE_Z - 1, PLATE_T + 40)

    # motor brackets and standoffs: M3 x 10 from below
    for ref, (side, ay, lab) in MOTORS.items():
        for x, y in motor_mount.foot_holes(side, ay): cuts.append(thru(x, y, M3_CLEAR))
    for x, y in POSTS: cuts.append(thru(x, y, M3_CLEAR))

    # perfboard: corner pads, front hooks (the board slides under them), side lips, rear clamp boss
    x1, y1, w, l = PB; x2, y2 = x1 + w, y1 + l; zl = zt + PB_LEDGE
    for px, py in ((x1, y1), (x2 - PB_PAD, y1), (x1, y2 - PB_PAD), (x2 - PB_PAD, y2 - PB_PAD)):
        adds.append(box(px, py, zt, PB_PAD, PB_PAD, PB_LEDGE))
    hook = [(y1 - 2.0, zt), (y1 - 0.4, zt), (y1 - 0.4, zl + 1.3), (y1 + 0.8, zl + 2.5), (y1 + 0.8, zl + 3.5), (y1 - 2.0, zl + 3.5)]
    adds.append(prism_yz(hook, RAIL_X[0], x1 + PB_PAD))                 # front-right hook
    adds.append(prism_yz(hook, x2 - PB_PAD, x2 + 2.0))                  # front-left hook
    lip_h = PB_LEDGE + PB_T + 1.5
    adds.append(box(x2 + 0.4, y1 - 2.0, zt, 1.6, 9.0, lip_h))           # left lips
    adds.append(box(x2 + 0.4, y2 - 7.0, zt, 1.6, 8.5, lip_h))
    for ya, yb in ((y1 - 2.0, 8.0), (32.0, 55.0), (79.0, y2 + 1.5)):    # rail between battery and board
        adds.append(box(RAIL_X[0], ya, zt, RAIL_X[1] - RAIL_X[0], yb - ya, RAIL_H))
    adds.append(cyl(4.0, PB_LEDGE + PB_T - 0.2, V(PB_CLAMP[0], PB_CLAMP[1], zt)))
    cuts.append(thru(PB_CLAMP[0], PB_CLAMP[1], M3_PILOT))
    cuts.append(slot(PB_WINDOW[0], PB_WINDOW[1], PB_WINDOW[2], PB_WINDOW[3], PLATE_Z - 1, PLATE_T + 2))

    # battery: strap slots and three nubs on the fuse side
    for sy in STRAP_Y:
        for sx in STRAP_X: cuts.append(slot(sx, sy, STRAP[0], STRAP[1], PLATE_Z - 1, PLATE_T + RAIL_H + 2))
    for ya, yb in NUBS: adds.append(box(-118.6, ya, zt, 1.6, yb - ya, 6.0))

    # inline fuses: a zip tie goes through the slot and around the plate edge (notch)
    for ty in FUSE_TIE_Y:
        cuts.append(slot(FUSE_TIE_X, ty, 2.6, 6.0, PLATE_Z - 1, PLATE_T + 2))
        cuts.append(box(X_MIN - 1.0, ty - 2.0, PLATE_Z - 1, 2.2, 4.0, PLATE_T + 2))

    # MQ-4 pad: two strips under the board ends, a rear lip and two short end lips (fix with foam tape)
    mx, my = MQ_C; hl, hw = MQ[0] / 2, MQ[1] / 2
    for sgn in (-1, 1):
        adds.append(box(mx + sgn * (hl - 2.0) - 2.0, Y_MIN + 1.0, zt, 4.0, (my + hw) - (Y_MIN + 1.0), MQ_LEDGE))
        adds.append(box(mx + sgn * (hl + 1.2) - 0.8, my + hw - 4.5, zt, 1.6, 6.3, MQ_LEDGE + 2.6))
    adds.append(box(mx - hl - 0.4, my + hw + 0.2, zt, MQ[0] + 0.8, 1.6, MQ_LEDGE + 2.6))

    for a in adds: s = s.fuse(a)
    s = s.cut(Part.makeCompound(cuts)).removeSplitter()
    arrow = Part.Face(Part.makePolygon([V(-105, -41, zt - 0.6), V(-95, -41, zt - 0.6), V(-100, -48.5, zt - 0.6), V(-105, -41, zt - 0.6)])).extrude(V(0, 0, 0.7))
    s = s.cut(arrow)                                                    # "front" arrow, front-right
    t = text_solid('FRONT', 3.5, 0.6, -100.0, -52.5, zt)
    if t: s = s.cut(t)
    return s.removeSplitter()

shape = build()
if __name__ == '__main__':
    export_part('base_plate', shape, COLOR, title='Base plate')
    os._exit(0)
