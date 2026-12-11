# Motor cradle bracket for a JGA25-370 gear motor. Print 4, as modelled (flat base down), no supports.
# The motor's gearbox rests in the trough; two M3 x 6 screws go through the wall slots into the
# gearbox face; four M3 x 10 screws come up through the base plate into the pilot holes.
# The part is symmetric, so the same print fits all four corners.
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from chassis import *

COLOR = (0.20, 0.21, 0.23)

def build_local():
    """origin = wall outer face, on the plate top, under the shaft. u = +X inward, v = Y, w = Z."""
    hw, t = MB_HALF_W, MB_WALL_T
    wall = box(0, -hw, 0, t, 2*hw, MB_WALL_H)
    top = [e for e in wall.Edges if all(abs(v.Point.z - MB_WALL_H) < 1e-6 for v in e.Vertexes)
           and abs(e.Vertexes[0].Point.y - e.Vertexes[-1].Point.y) < 1e-6]      # the two top edges along u
    wall = wall.makeFillet(6.0, top)
    block = box(t, -hw, 0, MB_BLOCK_L, 2*hw, MB_BLOCK_H)
    s = wall.fuse(block)
    cuts = [cyl(MB_TROUGH_D / 2, MB_BLOCK_L + 2, V(t, 0, AXLE_H), V(1, 0, 0)),          # gearbox trough
            cyl(MB_BOSS_D / 2, t + 2, V(-1, 0, AXLE_H), V(1, 0, 0))]                    # gearbox boss + shaft
    sl, sh = MB_FACE_SLOT
    for sgn in (-1, 1):                                                                  # face-screw slots
        vc = sgn * MB_FACE_PITCH / 2
        r = sh / 2
        cuts.append(cyl(r, t + 2, V(-1, vc - (sl/2 - r), AXLE_H), V(1, 0, 0)))
        cuts.append(cyl(r, t + 2, V(-1, vc + (sl/2 - r), AXLE_H), V(1, 0, 0)))
        cuts.append(box(-1, vc - (sl/2 - r), AXLE_H - r, t + 2, sl - 2*r, sh))
    for u in MB_FOOT_U:                                                                  # pilot holes for M3 from below
        for sgn in (-1, 1):
            cuts.append(cyl(M3_PILOT / 2, MB_BLOCK_H + 2, V(u, sgn * MB_FOOT_V, -1)))
    s = s.cut(Part.makeCompound(cuts)).removeSplitter()
    return s

def place(side, axle_y):
    """bracket for one corner. side +1 = robot left (+X edge), -1 = robot right."""
    s = build_local()
    if side > 0:
        s.rotate(V(0, 0, 0), V(0, 0, 1), 180)
        s.translate(V(X_MAX, axle_y, PLATE_TOP))
    else:
        s.translate(V(X_MIN, axle_y, PLATE_TOP))
    return bake(s)

def foot_holes(side, axle_y):
    """(x, y) of the four base-plate screws of one bracket"""
    return [((X_MAX - u) if side > 0 else (X_MIN + u), axle_y + sgn * MB_FOOT_V) for u in MB_FOOT_U for sgn in (-1, 1)]

shape = build_local()
if __name__ == '__main__':
    export_part('motor_mount', shape, COLOR, qty=4, title='Motor cradle bracket')
    os._exit(0)
