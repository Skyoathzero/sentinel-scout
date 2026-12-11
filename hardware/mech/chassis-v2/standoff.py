# 50 mm standoff between the base plate and the top deck. Print 4, standing up (flange down), no supports.
# An M3 x 10 screw goes into each end and cuts its own thread in the pilot hole.
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from chassis import *

BODY_D = 10.0
FLANGE_D, FLANGE_H = 14.0, 3.0       # wide foot: stands firmly on the bed and on the base plate
PILOT_DEPTH = 14.0
COLOR = (0.20, 0.21, 0.23)

def build_local():
    """origin = centre of the foot, on the base plate top"""
    s = cyl(BODY_D / 2, POST_L, V(0, 0, 0)).fuse(cyl(FLANGE_D / 2, FLANGE_H, V(0, 0, 0)))
    s = s.fuse(Part.makeCone(FLANGE_D / 2, BODY_D / 2, 2.0, V(0, 0, FLANGE_H)))      # 45 degree blend, prints clean
    s = s.cut(cyl(M3_PILOT / 2, PILOT_DEPTH, V(0, 0, -0.01))).cut(cyl(M3_PILOT / 2, PILOT_DEPTH + 0.01, V(0, 0, POST_L - PILOT_DEPTH)))
    s = s.removeSplitter()
    top = [e for e in s.Edges if hasattr(e.Curve, 'Radius') and abs(e.Curve.Radius - BODY_D / 2) < 1e-6
           and abs(e.Vertexes[0].Point.z - POST_L) < 1e-6]
    if top: s = s.makeChamfer(0.6, top)
    return s

def place(x, y):
    s = build_local(); s.translate(V(x, y, PLATE_TOP)); return bake(s)

shape = build_local()
if __name__ == '__main__':
    export_part('standoff', shape, COLOR, qty=4, title='Standoff 50 mm')
    os._exit(0)
