# Fit-test coupon (152 x 84 x 2 mm, about 20 minutes): print this BEFORE the big parts.
# Lay the real parts on it: RPLIDAR screw pattern, Orange Pi hole pattern, motor face pattern,
# rocker switch cutout and E-stop hole. If one does not fit, change that number, not the whole print.
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from chassis import *
import top_deck

THICK = 2.0
COLOR = (0.85, 0.85, 0.87)

def build_local():
    s = slab(0, 0, 152, 84, 0, THICK, r=5.0, chamfer=0.0)
    cuts = []
    th = lambda x, y, d: hole(x, y, d, -1, THICK + 2)
    lc = (34.0, 42.0)                                   # LiDAR: head centre; the tail points to +X here
    for dx, dy in top_deck.LIDAR_HOLES: cuts.append(th(lc[0] + dy, lc[1] + dx, M25_CLEAR))
    cuts.append(th(lc[0] + 8.0, lc[1], top_deck.ESTOP_HOLE_D))                     # E-stop hole
    px, py = 86.5, 17.5                                 # Orange Pi: 58 x 49
    for lx in (0.0, 58.0):
        for ly in (0.0, 49.0): cuts.append(th(px + lx, py + ly, M3_CLEAR))
    mc = (px + 29.0, py + 34.0)                         # motor face: boss hole + two slots, 17 mm pitch
    cuts.append(th(mc[0], mc[1], MB_BOSS_D))
    for sgn in (-1, 1): cuts.append(slot(mc[0] + sgn * MB_FACE_PITCH / 2, mc[1], MB_FACE_SLOT[0], MB_FACE_SLOT[1], -1, THICK + 2))
    cuts.append(cbox(px + 29.0, py + 9.0, -1, top_deck.SW1[2], top_deck.SW1[3], THICK + 2))   # rocker switch
    s = s.cut(Part.makeCompound(cuts)).removeSplitter()
    for txt, x, y in (('LIDAR', 34.0, 78.0), ('TAIL >', 62.0, 42.0), ('ESTOP', 42.0, 56.0), ('PI 58x49', 115.5, 78.0),
                      ('MOTOR', 115.5, 62.0), ('SWITCH', 115.5, 39.0)):
        t = text_solid(txt, 3.5, 0.5, x, y, THICK, rot_deg=0.0)
        if t: s = s.cut(t)
    return s.removeSplitter()

shape = build_local()
if __name__ == '__main__':
    export_part('fit_coupon', shape, COLOR, title='Fit-test coupon', order=False)
    os._exit(0)
