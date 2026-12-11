# Clamp tab: holds the perfboard's rear edge down on its cradle. Print 2 (one spare), flat.
# An M3 x 8 screw goes through the tab into the boss behind the board.
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from chassis import *

LENGTH, WIDTH, THICK = 14.0, 8.0, 2.5
HOLE_FROM_END = 4.0
COLOR = (0.20, 0.21, 0.23)

def build_local():
    """origin = screw hole centre, underside; the tab reaches toward -Y"""
    s = slot(0, HOLE_FROM_END - LENGTH / 2, WIDTH, LENGTH, 0, THICK)
    return s.cut(cyl(M3_CLEAR / 2, THICK + 2, V(0, 0, -1))).removeSplitter()

def place(x, y, z):
    s = build_local(); s.translate(V(x, y, z)); return bake(s)

shape = build_local()
if __name__ == '__main__':
    export_part('clamp_tab', shape, COLOR, qty=2, title='Clamp tab')
    os._exit(0)
