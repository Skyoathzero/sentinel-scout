# Sentinel Scout top deck v2 (130 x 200 x 4 mm). Print flat, as modelled, no supports.
# On top: RPLIDAR A1M8 (front), IMU pad, Orange Pi 4 Pro on printed posts (rear), SW1 rocker,
# 16 mm E-stop. Underneath (zip ties through slots, the underside stays flat): Q1 board, 5 V buck.
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from chassis import *

COLOR = (0.93, 0.45, 0.12)

# ---- RPLIDAR A1M8: Slamtec datasheet fig. 5-2. 4 x M2.5, measured from the scan-head centre.
# Round end (front): 28 mm ahead of the centre, 56 mm apart. Tail (motor end, rear): 42 mm behind, 40 mm apart.
LIDAR_C = (X0, -20.3)
LIDAR_HOLES = [(-28.0, -28.0), (28.0, -28.0), (-20.0, 42.0), (20.0, 42.0)]
LIDAR_PAD = (8.0, 2.0)                 # raised pads: the body clears the deck by 2 mm
LIDAR_FOOT_LEN = 96.74
# ---- Orange Pi 4 Pro: PCB 89 x 56, four 3.0 mm holes (manual 1.6), 58 x 49 pattern, 3.5 mm from the
# edges at the end away from the USB ports. USB end faces +X (left), USB-C edge faces the front.
OPI_L, OPI_W = 89.0, 56.0
OPI_X0, OPI_Y0 = -114.0, 85.0
OPI_HOLES_ABS = [(OPI_X0 + lx, OPI_Y0 + ly) for lx in (3.5, 61.5) for ly in (3.5, 52.5)]
OPI_POST = (7.0, 6.0)                  # printed posts: M3 x 8 from above cuts its own thread
# ---- switches, cable slots ----------------------------------------------------------
SW1 = (-120.0, 32.0, 19.4, 13.2)       # KCD1 rocker cutout (19 x 13 nominal): MEASURE YOUR SWITCH
SW1_RECESS = (26.0, 20.0, 2.0)         # the panel is thinned to 2 mm here so the snap tabs can grip
ESTOP = (-30.0, 62.0); ESTOP_HOLE_D = 16.3
SLOTS = [(-100.0, 70.0, 18.0, 9.0),    # B: buck output (under the deck) up to the Orange Pi USB-C
         (-15.0, 88.0, 9.0, 18.0)]     # C: ESP32 USB cable up to the Orange Pi
# ---- IMU (BNO080 breakout): flat pad, foam tape; slot behind it for header pins that point down
IMU = (X0, 54.0); IMU_PAD = (30.0, 16.0, 1.0); IMU_SLOT = (27.0, 4.5)
# ---- boards held by zip ties ------------------------------------------------------------
Q1_BOARD = (-120.0, 2.0)               # 20 x 26 board under the deck
BUCK = (-121.0, 101.0)                 # 26 x 54 buck under the deck (output end to the front)
USB_ADAPTER = (-20.0, 30.0)            # LiDAR USB adapter on top
EDGE_TIES = [(-108.5, -4.0), (-108.5, 8.0), (-106.5, 98.0), (-106.5, 122.0)]   # slot + notch on the right edge
ADAPTER_TIES = [(USB_ADAPTER[0], USB_ADAPTER[1] - 12.5), (USB_ADAPTER[0], USB_ADAPTER[1] + 12.5)]

def build():
    zt = DECK_TOP
    s = slab(X_MIN, Y_MIN, X_MAX, Y_MAX, DECK_Z, DECK_T)
    adds, cuts = [], []
    thru = lambda x, y, d: hole(x, y, d, DECK_Z - 1, DECK_T + 20)
    for x, y in POSTS: cuts.append(thru(x, y, M3_CLEAR))
    for dx, dy in LIDAR_HOLES:
        adds.append(cyl(LIDAR_PAD[0] / 2, LIDAR_PAD[1], V(LIDAR_C[0] + dx, LIDAR_C[1] + dy, zt)))
        cuts.append(thru(LIDAR_C[0] + dx, LIDAR_C[1] + dy, M25_CLEAR))
    for x, y in OPI_HOLES_ABS:
        adds.append(cyl(OPI_POST[0] / 2, OPI_POST[1], V(x, y, zt)))
        cuts.append(thru(x, y, M3_PILOT))
    adds.append(cbox(IMU[0], IMU[1], zt, *IMU_PAD))
    cuts.append(slot(IMU[0], IMU[1] + IMU_PAD[1] / 2 + IMU_SLOT[1] / 2 + 0.2, IMU_SLOT[0], IMU_SLOT[1], DECK_Z - 1, DECK_T + 2))
    x, y, lx, wy = SW1
    cuts.append(cbox(x, y, DECK_Z - 1, lx, wy, DECK_T + 2))
    cuts.append(cbox(x, y, DECK_Z + SW1_RECESS[2], SW1_RECESS[0], SW1_RECESS[1], DECK_T))
    cuts.append(thru(ESTOP[0], ESTOP[1], ESTOP_HOLE_D))
    for x, y, lx, wy in SLOTS: cuts.append(slot(x, y, lx, wy, DECK_Z - 1, DECK_T + 2))
    cuts.append(slot(OPI_X0 + 32.5, OPI_Y0 + 28.0, 40.0, 30.0, DECK_Z - 1, DECK_T + 2))       # window under the Pi
    for x, y in EDGE_TIES:
        cuts.append(slot(x, y, 2.6, 6.0, DECK_Z - 1, DECK_T + 2))
        cuts.append(box(X_MIN - 1.0, y - 2.0, DECK_Z - 1, 2.2, 4.0, DECK_T + 2))
    for x, y in ADAPTER_TIES: cuts.append(slot(x, y, 6.0, 2.6, DECK_Z - 1, DECK_T + 2))
    for a in adds: s = s.fuse(a)
    s = s.cut(Part.makeCompound(cuts)).removeSplitter()
    # engraved labels (0.6 mm deep, readable from behind the robot)
    arrow = Part.Face(Part.makePolygon([V(-27, -42, zt - 0.6), V(-17, -42, zt - 0.6), V(-22, -50, zt - 0.6), V(-27, -42, zt - 0.6)])).extrude(V(0, 0, 0.7))
    s = s.cut(arrow)
    for txt, size, x, y in (('FRONT', 4.0, -22.0, -36.5), ('POWER', 3.5, -120.0, 47.0), ('E-STOP', 3.5, -31.0, 79.5),
                            ('IMU', 3.5, -93.5, 54.0), ('SENTINEL SCOUT', 3.0, -22.5, 4.0)):
        t = text_solid(txt, size, 0.6, x, y, zt)
        if t: s = s.cut(t)
    return s.removeSplitter()

shape = build()
if __name__ == '__main__':
    export_part('top_deck', shape, COLOR, title='Top deck')
    os._exit(0)
