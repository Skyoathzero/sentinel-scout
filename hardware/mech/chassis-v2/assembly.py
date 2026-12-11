# Sentinel Scout full assembly, rev 5 electronics on the v2 printed chassis
# (base_plate, motor_mount x4, standoff x4, top_deck, clamp_tab), 4x JGA25-370 + 65 mm
# wheels, every off-board part and cable from the rev 5 schematic, and every screw.
# Frame (Onshape, kept): mm, Z up, robot front = -Y, robot left = +X.
# Run with the GUI offscreen so the STEP keeps colours:
#   QT_QPA_PLATFORM=offscreen /Applications/FreeCAD.app/Contents/MacOS/FreeCAD mech/assembly.py
import os, sys, math
import FreeCAD as App, Part
from FreeCAD import Vector as V

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
LOG = open(os.path.join(HERE, 'assembly.log'), 'w')
def log(*a): LOG.write(' '.join(str(x) for x in a) + '\n'); LOG.flush()

# ---- frame & key dimensions ------------------------------------------------------
from chassis import (X0, Y0, X_MIN, X_MAX, PLATE_TOP, PLATE_Z, AXLE_Z, AXLE_Y_REAR, AXLE_Y_FRONT,
                     DECK_Z, DECK_T, DECK_TOP, POSTS, MOTORS, MB_WALL_T, MB_FACE_PITCH)
import base_plate, motor_mount, standoff, top_deck, clamp_tab
BRACKET_T = MB_WALL_T
BRACKET_FACE_LOW = X_MIN + BRACKET_T      # gearbox face = inner face of the right-hand bracket wall
GEAR_D, GEAR_L = 25.0, 19.0
CAN_D, CAN_L = 24.4, 31.0
ENC_PCB_D, ENC_PCB_T = 25.0, 1.6
ENC_CAP_D, ENC_CAP_L = 20.0, 9.0
SHAFT_D, SHAFT_L = 4.0, 12.0
BOSS_D = 7.0
WHEEL_D, WHEEL_W, HUB_D = 65.0, 26.0, 44.0
WHEEL_GAP = 4.0                     # room for the motor face screw heads
COUPLER_D, COUPLER_L = 10.0, 16.0

# ---- colours ------------------------------------------------------------------------
PETG = (0.93, 0.45, 0.12); PETG_DARK = (0.75, 0.33, 0.08); PETG_GREY = (0.30, 0.31, 0.33)
ALU = (0.78, 0.79, 0.81); BRASS = (0.82, 0.66, 0.30); GEAR = (0.85, 0.72, 0.38)
RUBBER = (0.08, 0.08, 0.09); HUB = (0.95, 0.80, 0.15)
PCB_GREEN = (0.08, 0.40, 0.18); PCB_BLACK = (0.10, 0.10, 0.12); PCB_RED = (0.70, 0.08, 0.10)
PCB_BLUE = (0.10, 0.28, 0.70); FR4 = (0.80, 0.66, 0.38); SHIELD = (0.70, 0.70, 0.72)
LIPO = (0.15, 0.30, 0.70); BLACK = (0.05, 0.05, 0.06); LIDAR_GREY = (0.20, 0.22, 0.25)
CYAN = (0.05, 0.75, 0.90); YELLOW_CAP = (0.95, 0.75, 0.10); TERM_GREEN = (0.10, 0.55, 0.25)
RES = (0.80, 0.70, 0.55); ESTOP_RED = (0.85, 0.05, 0.05); ESTOP_YEL = (0.98, 0.80, 0.05)
W_RED = (0.85, 0.08, 0.06); W_BLACK = (0.12, 0.12, 0.12); W_USB = (0.55, 0.57, 0.60)
W_WHITE = (0.95, 0.95, 0.95); W_YEL = (0.95, 0.85, 0.10); W_GRN = (0.10, 0.65, 0.20); W_BLU = (0.10, 0.35, 0.90)
W_ORANGE = (0.98, 0.55, 0.05); W_TEAL = (0.0, 0.65, 0.65)
XH_WHITE = (0.93, 0.92, 0.86); TERM_BLUE = (0.15, 0.35, 0.80); COPPER = (0.85, 0.50, 0.25)

doc = App.newDocument('sentinel_assembly')
PARTS = []          # (object, colour, solid_for_checks)
def add(name, shape, color, check=True):
    o = doc.addObject('Part::Feature', name); o.Shape = shape
    PARTS.append((o, color, check)); return shape
def box(x0, y0, z0, dx, dy, dz): return Part.makeBox(dx, dy, dz, V(x0, y0, z0))
def cbox(cx, cy, z0, dx, dy, dz): return box(cx - dx/2, cy - dy/2, z0, dx, dy, dz)
def cyl(r, h, p, d=V(0, 0, 1)): return Part.makeCylinder(r, h, p, d)
def step(name):
    s = Part.read(os.path.join(HERE, name + '.step'))
    return s

# ---- printed chassis v2 ---------------------------------------------------------------
add('BasePlate', base_plate.shape, PETG)
for ref, (side, y, lab) in MOTORS.items():
    add(f'MotorMount_{lab}', motor_mount.place(side, y), PETG_GREY)
for i, (x, y) in enumerate(POSTS):
    add('Standoff_%d' % (i + 1), standoff.place(x, y), PETG_GREY)
add('TopDeck', top_deck.shape, PETG)

# ---- motors, couplers, wheels ---------------------------------------------------------
motor_end = {}; wheel_x = {}; enc_x = {}
for ref, (side, y, lab) in MOTORS.items():
    d = -side
    face = BRACKET_FACE_LOW if side < 0 else 2*X0 - BRACKET_FACE_LOW
    ax = lambda off: V(face + d*off, y, AXLE_Z)
    D = V(d, 0, 0)
    add(f'{ref}_{lab}_Gearbox', cyl(GEAR_D/2, GEAR_L, ax(0), D), GEAR)
    add(f'{ref}_{lab}_Motor', cyl(CAN_D/2, CAN_L, ax(GEAR_L), D), ALU)
    add(f'{ref}_{lab}_EncoderPCB', cyl(ENC_PCB_D/2, ENC_PCB_T, ax(GEAR_L + CAN_L), D), PCB_GREEN)
    add(f'{ref}_{lab}_EncoderCap', cyl(ENC_CAP_D/2, ENC_CAP_L, ax(GEAR_L + CAN_L + ENC_PCB_T), D), BLACK)
    motor_end[ref] = face + d*(GEAR_L + CAN_L + ENC_PCB_T + ENC_CAP_L)
    enc_x[ref] = face + d*(GEAR_L + CAN_L + ENC_PCB_T/2)
    add(f'{ref}_{lab}_EncHeader', cbox(enc_x[ref], y, AXLE_Z + ENC_PCB_D/2 - 1.0, 2.5, 15.0, 6.0), BLACK, check=False)
    add(f'{ref}_{lab}_XH6_Plug', cbox(enc_x[ref], y, AXLE_Z + ENC_PCB_D/2 + 2.0, 5.0, 16.0, 7.0), XH_WHITE, check=False)
    add(f'{ref}_{lab}_Shaft', cyl(BOSS_D/2 - 0.2, BRACKET_T, ax(0), -D).fuse(cyl(SHAFT_D/2, SHAFT_L, ax(0), -D)), ALU, check=False)
    outer = face - d*BRACKET_T
    add(f'{ref}_{lab}_Coupler', cyl(COUPLER_D/2, COUPLER_L, V(outer - d*1.0, y, AXLE_Z), -D), BRASS, check=False)
    w_in = outer - d*WHEEL_GAP; wheel_x[ref] = w_in - d*WHEEL_W/2
    tyre = cyl(WHEEL_D/2, WHEEL_W, V(w_in, y, AXLE_Z), -D).cut(cyl(HUB_D/2, WHEEL_W + 2, V(w_in + d, y, AXLE_Z), -D))
    try: tyre = tyre.makeFillet(3.0, [e for e in tyre.Edges if hasattr(e.Curve, 'Radius') and abs(e.Curve.Radius - WHEEL_D/2) < 0.01])
    except Exception as ex: log('fillet skipped', ex)
    hub = cyl(HUB_D/2, WHEEL_W - 4, V(w_in - d*2, y, AXLE_Z), -D).cut(cyl(COUPLER_D/2 - 0.01, WHEEL_W, V(w_in + d, y, AXLE_Z), -D))
    for k in range(5):
        a = 2*math.pi*k/5
        hub = hub.cut(cyl(5.5, WHEEL_W, V(w_in + d, y + 13*math.cos(a), AXLE_Z + 13*math.sin(a)), -D))
    add(f'{ref}_{lab}_Tyre', tyre, RUBBER, check=False)
    add(f'{ref}_{lab}_Hub', hub, HUB, check=False)

# ---- BASE PLATE, robot-right: battery, GND strip, inline fuses ------------------------
BAT = (34.0, 106.0, 25.0); BAT_C = (-99.0, 43.5); BAT_Z = PLATE_TOP + 0.5    # on the plate (thin foam pad)
BAT_TOP = BAT_Z + BAT[2]
add('BT1_LiPo_3S_2200', cbox(BAT_C[0], BAT_C[1], BAT_Z, *BAT), LIPO)
for yy in base_plate.STRAP_Y:
    add('BT1_Strap', cbox(BAT_C[0], yy, BAT_Z + BAT[2], 40.0, 20.0, 1.2), BLACK, check=False)
# XT60: male on the battery lead (left half) mated into the robot-side female (right half)
XT = V(BAT_C[0], -2.0, BAT_TOP)
add('BT1_XT60_Male', cbox(XT.x + 8.0, XT.y, XT.z, 16.0, 15.8, 8.1), YELLOW_CAP, check=False)
add('BT1_XT60_Female', cbox(XT.x - 8.0, XT.y, XT.z, 16.0, 15.8, 8.1), (0.88, 0.70, 0.05), check=False)
XT_P, XT_N = V(XT.x - 16.0, XT.y - 3.6, XT.z + 4.05), V(XT.x - 16.0, XT.y + 3.6, XT.z + 4.05)   # robot-side solder cups
XT_BP, XT_BN = V(XT.x + 16.0, XT.y - 3.6, XT.z + 4.05), V(XT.x + 16.0, XT.y + 3.6, XT.z + 4.05) # battery-lead side

# TB1 = Wago 221-415 (5-way lever connector) taped on the battery's front end, wire entries to the front
WG = V(-95.0, 20.0, BAT_TOP + 1.2)
add('TB1_Wago_221_415', cbox(WG.x, WG.y, WG.z, 30.0, 18.6, 8.1), (0.85, 0.87, 0.88))
WAGO = {}
for k in range(1, 6):
    x = WG.x + (k - 3) * 6.0
    add('TB1_Wago_Lever', cbox(x, WG.y + 3.0, WG.z + 8.1, 4.5, 10.0, 1.6), W_ORANGE, check=False)
    WAGO[k] = V(x, WG.y - 9.3, WG.z + 3.5)

# inline blade fuse holders lie on the plate along the right wall, input end to the front
FUSE_L = 26.0; FZ = PLATE_TOP + 5.0
FUSES = {'F1': ((-129.5, 50.0), '15A', (0.20, 0.45, 0.95)), 'F4': ((-122.0, 50.0), '5A', (0.85, 0.70, 0.45)),
         'F2': ((-129.5, 80.0), '7A5', (0.55, 0.30, 0.15)), 'F3': ((-122.0, 80.0), '7A5', (0.55, 0.30, 0.15))}
FIN, FOUT = {}, {}
for n, ((fx_, fy_), v, col) in FUSES.items():
    add(f'{n}_Holder_{v}', cbox(fx_, fy_, PLATE_TOP, 7.5, FUSE_L, 10.0), BLACK)
    add(f'{n}_Blade_{v}', cbox(fx_, fy_, PLATE_TOP + 10.0, 5.0, 11.0, 3.0), col, check=False)
    FIN[n], FOUT[n] = V(fx_, fy_ - FUSE_L/2, FZ), V(fx_, fy_ + FUSE_L/2, FZ)

# ---- BASE PLATE, robot-left: 7 x 9 cm perfboard (modules in female headers) ------------
PB = base_plate.PB; PB_Z = PLATE_TOP + base_plate.PB_LEDGE; PBT = PB_Z + base_plate.PB_T
add('Perfboard_7x9', box(PB[0], PB[1], PB_Z, PB[2], PB[3], 1.6), FR4)
PBC = base_plate.PB_CLAMP                                # the board slides under the front hooks; one clamp at the rear
CLAMP_Z = PLATE_TOP + base_plate.PB_LEDGE + base_plate.PB_T - 0.2
add('ClampTab', clamp_tab.place(PBC[0], PBC[1], CLAMP_Z), PETG_GREY, check=False)
HDR = 8.5; BRD = PBT + HDR
# screw terminals: J4/J6 front edge, J5 rear edge (left), J7 right edge, J1 rear edge (right).
TERM_H = 10.0
TERM_D = 7.5
def terminal(name, c, n, axis, face, z0=None, h=TERM_H, color=TERM_GREEN, hang=False, app=5.0):
    """n-pin 5.08 mm side-entry screw terminal (KF301 style). face = '+x' '-x' '+y' '-y' (wire holes).
    Returns, per pin, (hole point, approach point 5 mm out of the hole)."""
    z0 = PBT if z0 is None else z0
    L = n * 5.08
    dx, dy = (L, TERM_D) if axis == 'x' else (TERM_D, L)
    zb = z0 - h if hang else z0
    add(name, cbox(c[0], c[1], zb, dx, dy, h), color, check=False)
    fdx, fdy = {'+x': (1, 0), '-x': (-1, 0), '+y': (0, 1), '-y': (0, -1)}[face]
    zh = zb + h * 0.35 if not hang else zb + h * 0.65
    pts = {}
    for k in range(1, n + 1):
        off = (k - (n + 1) / 2) * 5.08
        px, py = (c[0] + off, c[1]) if axis == 'x' else (c[0], c[1] + off)
        add(name + '_Screw', cyl(1.4, 0.6, V(px, py, zb + h if not hang else zb - 0.6)), ALU, check=False)
        hx, hy = px + fdx * TERM_D / 2, py + fdy * TERM_D / 2
        add(name + '_Hole', cbox(hx - fdx * 0.4, hy - fdy * 0.4, zh - 1.6, 3.2 if fdx == 0 else 0.8, 3.2 if fdy == 0 else 0.8, 3.2), BLACK, check=False)
        pts[k] = (V(hx, hy, zh), V(hx + fdx * app, hy + fdy * app, zh))
    return pts
J4 = terminal('J4_Motor_M1', (-27.0, -4.0), 6, 'x', '-y')
J6 = terminal('J6_Motor_M3', (-59.0, -4.0), 6, 'x', '-y')
J5 = terminal('J5_Motor_M2', (-23.25, 78.0), 6, 'x', '+y')
J7 = terminal('J7_Motor_M4', (-74.0, 55.25), 6, 'y', '+x')
J1 = terminal('J1_Power_In', (-67.85, 78.0), 4, 'x', '+y')
DUP_H = 14.0                                                       # Dupont housing height on 2.54 mm pins
add('J8_MQ4_Header', cbox(-14.0, 60.0, PBT, 5.08, 2.54, 2.5), BLACK, check=False)
add('J8_Dupont_2p', cbox(-14.0, 60.0, PBT + 2.5, 5.08, 2.54, DUP_H), BLACK, check=False)
J8 = {1: V(-15.27, 60.0, PBT + 2.5 + DUP_H), 2: V(-12.73, 60.0, PBT + 2.5 + DUP_H)}
add('J9_EStop_Header', cbox(-14.0, 68.0, PBT, 5.08, 2.54, 2.5), BLACK, check=False)
add('J9_Dupont_2p', cbox(-14.0, 68.0, PBT + 2.5, 5.08, 2.54, DUP_H), BLACK, check=False)
J9 = {1: V(-15.27, 68.0, PBT + 2.5 + DUP_H), 2: V(-12.73, 68.0, PBT + 2.5 + DUP_H)}
# modules
ESP = (-45.0, 48.25)
add('U1_ESP32_Headers', cbox(ESP[0]-11.4, ESP[1], PBT, 2.5, 38.0, HDR).fuse(cbox(ESP[0]+11.4, ESP[1], PBT, 2.5, 38.0, HDR)), BLACK, check=False)
add('U1_ESP32_DevKit_PCB', cbox(ESP[0], ESP[1], BRD, 28.3, 51.5, 1.6), PCB_BLACK)
add('U1_ESP32_Module', cbox(ESP[0], ESP[1] - 14.0, BRD + 1.6, 18.0, 20.0, 3.2), SHIELD)
USB_ESP = V(ESP[0], ESP[1] + 24.0, BRD + 1.6)
add('J10_ESP32_microUSB', cbox(USB_ESP.x, USB_ESP.y, USB_ESP.z, 8.0, 5.0, 3.0), SHIELD, check=False)
add('Plug_microUSB_ESP32', cbox(USB_ESP.x, USB_ESP.y + 6.5, USB_ESP.z - 1.5, 10.5, 9.0, 6.0), BLACK, check=False)
USB_ESP_CABLE = V(USB_ESP.x, USB_ESP.y + 11.0, USB_ESP.z + 1.5)
DRV = {'U2': (-23.0, 11.65), 'U3': (-63.0, 11.65)}
for ref, (cx, cy) in DRV.items():
    add(f'{ref}_TB6612_Headers', cbox(cx-8.9, cy, PBT, 2.5, 20.3, HDR).fuse(cbox(cx+8.9, cy, PBT, 2.5, 20.3, HDR)), BLACK, check=False)
    add(f'{ref}_TB6612_PCB', cbox(cx, cy, BRD, 20.3, 20.3, 1.6), PCB_RED)
    add(f'{ref}_TB6612_IC', cbox(cx, cy, BRD + 1.6, 6.5, 8.0, 1.2), BLACK, check=False)
add('C1_1000uF', cyl(5.0, 20.0, V(-38.0, 7.0, PBT)), PCB_BLUE)
add('C2_1000uF', cyl(5.0, 20.0, V(-48.0, 7.0, PBT)), PCB_BLUE)
for n, (x, y) in {'C5': (-10.5, 2.5), 'C6': (-10.0, 71.0), 'C7': (-75.5, 2.5), 'C8': (-68.0, 72.0), 'C3': (-38.0, 16.5), 'C4': (-48.0, 16.5), 'C9': (-14.0, 50.0), 'C11': (-24.0, 66.0)}.items():
    add(f'{n}_100nF', cbox(x, y, PBT, 5.0, 2.5, 5.0), YELLOW_CAP, check=False)
RESISTORS = {'R7': (-22.0, 26.0), 'R8': (-22.0, 30.0), 'R9': (-22.0, 34.0), 'R10': (-22.0, 38.0),
             'R3': (-14.0, 26.0), 'R4': (-14.0, 30.0),
             'R15': (-14.0, 42.0), 'R16': (-22.0, 42.0), 'R2': (-22.0, 58.0),
             'R11': (-68.0, 26.0), 'R12': (-68.0, 30.0), 'R13': (-68.0, 34.0), 'R14': (-68.0, 38.0)}
for n, (x, y) in RESISTORS.items():
    add(f'{n}_Resistor', cbox(x, y, PBT, 6.3, 2.5, 2.5), RES, check=False)

# MQ-4 gas sensor on the front edge (left of centre), sensor can up, header facing the board
GAS_Z = PLATE_TOP + base_plate.MQ_LEDGE
MQ4 = V(base_plate.MQ_C[0], base_plate.MQ_C[1], GAS_Z)
add('U8_MQ4_PCB', cbox(MQ4.x, MQ4.y, MQ4.z, 32.0, 20.0, 1.6), PCB_BLUE)
add('U8_MQ4_Sensor', cyl(10.0, 16.0, MQ4 + V(0, 0, 1.6)), ALU)
add('U8_MQ4_Mesh', cyl(8.0, 1.0, MQ4 + V(0, 0, 17.6)), (0.35, 0.35, 0.38), check=False)
add('U8_MQ4_Header', cbox(MQ4.x + 14.7, MQ4.y, MQ4.z + 1.6, 2.54, 10.16, 2.5), BLACK, check=False)
add('U8_MQ4_Dupont_4p', cbox(MQ4.x + 14.7, MQ4.y, MQ4.z + 4.1, 2.54, 10.16, DUP_H), BLACK, check=False)
MQ_PIN = {nm: V(MQ4.x + 14.7, MQ4.y + off, MQ4.z + 4.1 + DUP_H) for nm, off in (('VCC', -3.81), ('GND', -1.27), ('AO', 3.81))}

# ---- TOP DECK: LiDAR, IMU, Orange Pi, SW1; under it Q1 board, buck; E-stop wing ----------
# RPLIDAR A1M8 (datasheet fig. 5-2): feet on the deck pads, head 70 mm, 51 mm tall, tail to the rear
lc = V(top_deck.LIDAR_C[0], top_deck.LIDAR_C[1], DECK_TOP + top_deck.LIDAR_PAD[1])
L_BASE_H, L_TOP = 22.0, 51.0
lidar_base = cyl(35.0, L_BASE_H, lc).fuse(box(lc.x - 22.0, lc.y, lc.z, 44.0, 45.5, L_BASE_H)).fuse(cyl(16.1, L_BASE_H, lc + V(0, 45.5, 0)))
for dx, dy in top_deck.LIDAR_HOLES: lidar_base = lidar_base.fuse(cyl(4.0, L_BASE_H, lc + V(dx, dy, 0)))
add('U6_RPLiDAR_A1M8_Base', lidar_base.removeSplitter(), LIDAR_GREY)
add('U6_RPLiDAR_A1M8_Neck', cyl(20.0, 9.5, lc + V(0, 0, L_BASE_H)), LIDAR_GREY, check=False)
add('U6_RPLiDAR_A1M8_Head', cyl(35.0, L_TOP - 31.5 - 3, lc + V(0, 0, 31.5)), BLACK)
SCAN_Z = lc.z + 41.0
add('U6_RPLiDAR_ScanWindow', cyl(35.2, 3.0, V(lc.x, lc.y, SCAN_Z - 1.5)), CYAN, check=False)
add('U6_RPLiDAR_Cap', cyl(32.0, 3.0, lc + V(0, 0, L_TOP - 3)), LIDAR_GREY, check=False)
ADP_Z = DECK_TOP + 1.0                                   # adapter board on foam tape, zip-tied
ua = top_deck.USB_ADAPTER
add('U6_LiDAR_USB_Adapter', cbox(ua[0], ua[1], ADP_Z, 24.0, 20.0, 1.6), PCB_BLACK)
add('Plug_microUSB_LiDAR', cbox(ua[0], ua[1] + 13.5, ADP_Z + 1.6, 10.5, 9.0, 6.0), BLACK, check=False)
add('U6_LiDAR_Cable_Plug', cbox(ua[0] - 8.0, ua[1] + 4.0, ADP_Z + 1.6, 7.5, 5.0, 5.0), XH_WHITE, check=False)

ox, oy = top_deck.OPI_X0, top_deck.OPI_Y0; OPI_Z = DECK_TOP + 6.0; OPT = OPI_Z + 1.6
add('U5_OrangePi4Pro_PCB', box(ox, oy, OPI_Z, top_deck.OPI_L, top_deck.OPI_W, 1.6), PCB_BLUE)
add('U5_OrangePi4Pro_Heatsink', cbox(ox + 45.0, oy + 28.0, OPT, 30.0, 30.0, 10.0), ALU)
PX0 = ox + top_deck.OPI_L - 21.0
add('U5_Ethernet', box(PX0, oy + 1.0, OPT, 23.5, 16.0, 13.5), SHIELD)
add('U5_USB3_USB2_Stack', box(PX0 + 6.0, oy + 20.0, OPT, 17.5, 15.0, 16.0), SHIELD)
add('U5_USB2_x2_Stack', box(PX0 + 6.0, oy + 38.0, OPT, 17.5, 15.0, 16.0), SHIELD)
add('U5_40pin_Header', box(ox + 7.0, oy + 50.0, OPT, 51.0, 5.0, 8.5), BLACK, check=False)
TYPEC = V(ox + 14.0, oy, OPT + 1.6)
add('U5_USB_C_Power', cbox(TYPEC.x, oy + 3.5, OPT, 9.0, 7.0, 3.3), SHIELD, check=False)
OPI_TOP = OPT + 16.0
add('Plug_USB_C_Power', cbox(TYPEC.x, oy - 6.0, OPT - 0.5, 9.0, 12.0, 5.0), BLACK, check=False)
PORT_X = PX0 + 6.0 + 17.5
PLUG_LO_Z, PLUG_HI_Z = OPT + 4.5, OPT + 12.5
add('Plug_USB_A_LiDAR', box(PORT_X - 2.0, oy + 21.5, PLUG_LO_Z - 3.0, 13.5, 12.0, 6.0), BLACK, check=False)
add('Plug_USB_A_ESP32', box(PORT_X - 2.0, oy + 21.5, PLUG_HI_Z - 3.0, 13.5, 12.0, 6.0), BLACK, check=False)
PLUG_EXIT_Y = oy + 21.5

sw = top_deck.SW1
add('SW1_Rocker_15A', cbox(sw[0], sw[1], DECK_TOP, sw[2] + 2, sw[3] + 2, 2.0).fuse(cbox(sw[0], sw[1], DECK_TOP + 2, sw[2] - 2, sw[3] - 2, 6.0)).fuse(cbox(sw[0], sw[1], DECK_Z - 18, sw[2], sw[3], 18.0)), PCB_RED)
for dys in (-4, 4): add('SW1_Spade', cbox(sw[0], sw[1] + dys, DECK_Z - 30, 7.5, 3.5, 12.0), (0.85, 0.10, 0.10), check=False)   # tabs along Y, clear of the battery
SW_IN, SW_OUT = V(sw[0], sw[1] + 4, DECK_Z - 30), V(sw[0], sw[1] - 4, DECK_Z - 30)
qb = top_deck.Q1_BOARD; QB_Z = DECK_Z - 1.0 - 1.6      # foam tape + two zip ties through the deck slots
add('Q1_Board_Perfboard', cbox(qb[0], qb[1], QB_Z, 20.0, 26.0, 1.6), FR4)
add('Q1_IRF4905_TO220', cbox(qb[0] + 4, qb[1] + 2, QB_Z - 4.5, 10.0, 15.0, 4.5), BLACK)
add('D1_Zener_12V', cbox(qb[0] - 7, qb[1] - 10, QB_Z - 2.0, 2.0, 4.0, 2.0), (0.6, 0.15, 0.1), check=False)
add('R1_10k', cbox(qb[0] + 2, qb[1] - 10, QB_Z - 2.0, 6.0, 2.0, 2.0), RES, check=False)
QT = terminal('Q1_Terminal_5p', (qb[0] - 6.25, qb[1]), 5, 'y', '-x', z0=QB_Z, h=8.0, color=TERM_BLUE, hang=True, app=4.0)
Q_GND, Q_IN, Q_OUT_F2, Q_OUT_F3, Q_OUT_F4 = (QT[k] for k in range(1, 6))

bk = top_deck.BUCK; BK_Z = DECK_Z - 1.0 - 1.6                      # buck under the deck: foam tape + two zip ties
add('U4_Buck_PCB', cbox(bk[0], bk[1], BK_Z, 26.0, 54.0, 1.6), PCB_BLUE)
add('U4_Buck_Inductor', cbox(bk[0], bk[1] + 6, BK_Z - 8.0, 13.0, 13.0, 8.0), BLACK, check=False)
add('U4_Buck_Heatsink', cbox(bk[0] + 3, bk[1] - 12, BK_Z - 10.0, 16.0, 12.0, 10.0), ALU, check=False)
BKI = terminal('U4_Terminal_IN', (bk[0] + 8.0, bk[1] + 20.0), 2, 'y', '+x', z0=BK_Z, h=8.0, color=TERM_BLUE, hang=True)
BKO = terminal('U4_Terminal_OUT', (bk[0] + 8.0, bk[1] - 23.0), 2, 'y', '+x', z0=BK_Z, h=8.0, color=TERM_BLUE, hang=True)
BK_IN_N, BK_IN_P = BKI[1], BKI[2]
BK_OUT_P, BK_OUT_N = BKO[1], BKO[2]

# E-stop SW2: 16 mm latching mushroom on the deck's left side, body hangs over the perfboard.
# It opens the STBY wire (J9): both drivers switch off, the Pi and the ESP32 stay on.
ES = V(top_deck.ESTOP[0], top_deck.ESTOP[1], DECK_TOP)
add('SW2_EStop_LegendRing', cyl(13.0, 0.8, ES), ESTOP_YEL, check=False)
add('SW2_EStop_Collar', cyl(9.0, 5.0, ES + V(0, 0, 0.8)), BLACK)
add('SW2_EStop_Mushroom', cyl(13.0, 10.0, ES + V(0, 0, 5.8)), ESTOP_RED)
add('SW2_EStop_Body', cyl(9.0, 24.0, V(ES.x, ES.y, DECK_Z - 24.0)), PETG_GREY)
ES_A, ES_B = V(ES.x - 4.0, ES.y, DECK_Z - 24.0), V(ES.x + 4.0, ES.y, DECK_Z - 24.0)   # solder lugs underneath
for p in (ES_A, ES_B): add('SW2_Lug', cbox(p.x, p.y, p.z - 3.0, 2.0, 3.0, 3.0), BRASS, check=False)

im = top_deck.IMU; IMU_Z = DECK_TOP + top_deck.IMU_PAD[2] + 1.0     # on the pad, foam tape
add('U7_IMU_BNO080_PCB', cbox(im[0], im[1], IMU_Z, 25.4, 15.0, 1.6), (0.25, 0.10, 0.45))
add('U7_IMU_BNO080_Chip', cbox(im[0], im[1], IMU_Z + 1.6, 5.2, 3.8, 1.1), BLACK, check=False)
add('U7_IMU_Header', cbox(im[0], im[1] + 6.2, IMU_Z + 1.6, 10.16, 2.54, 2.5), BLACK, check=False)
add('U7_IMU_Dupont_4p', cbox(im[0], im[1] + 6.2, IMU_Z + 4.1, 10.16, 2.54, DUP_H), BLACK, check=False)
for k, (tx, ty) in enumerate(top_deck.EDGE_TIES):          # ties around the right deck edge hold the Q1 board and the buck
    add('ZipTie_deck_%d' % k, box(X_MIN - 1.0, ty - 1.3, DECK_Z - 14.0, tx - X_MIN + 1.0, 2.6, 1.0).fuse(box(X_MIN - 1.0, ty - 1.3, DECK_Z - 14.0, 1.0, 2.6, 19.0)).fuse(box(tx - 0.5, ty - 1.3, DECK_Z - 14.0, 1.0, 2.6, 19.0)).fuse(box(X_MIN - 1.0, ty - 1.3, DECK_TOP, tx - X_MIN + 1.0, 2.6, 1.0)), BLACK, check=False)
def opi_pin(n):
    return V(ox + 7.0 + 1.27 + 2.54 * ((n - 1) // 2), oy + 50.0 + (1.27 if n % 2 else 3.81), OPT + 8.5 + DUP_H - 6.0)
for n_ in (1, 3, 5, 9):
    pp_ = opi_pin(n_); add('U5_Dupont_1p', cbox(pp_.x, pp_.y, OPT + 8.5 - 6.0, 2.54, 2.54, DUP_H), BLACK, check=False)

# ---- wiring -------------------------------------------------------------------------------
# Rules: one lane per harness, cables parallel and evenly spaced, rounded bends (>= 3x
# diameter), tied where they leave a lane. 16 AWG power, 20/22 AWG motor + signal, USB.
WIRES = []
def _segments(P, r):
    parts = [cyl(r, (b - a).Length, a, b - a) for a, b in zip(P, P[1:]) if (b - a).Length > 1e-6]
    allp = parts + [Part.makeSphere(r, p) for p in P]
    try:
        s = allp[0].multiFuse(allp[1:]).removeSplitter()
        if s.Solids: return s
    except Exception: pass
    return Part.makeCompound(allp)
def wire(name, pts, dia, color, bend=None):
    r = dia / 2; bend = bend or max(3.0 * dia, 5.0)
    P = []
    for p in pts:
        p = V(*p) if not isinstance(p, App.Vector) else V(p)
        if not P or (p - P[-1]).Length > 1e-4: P.append(p)
    edges = []; cur = P[0]
    for i in range(1, len(P) - 1):
        a, c, b = P[i-1], P[i], P[i+1]
        d1, d2 = c - a, b - c
        u1, u2 = V(d1).normalize(), V(d2).normalize()
        if (u1 - u2).Length < 1e-3: continue
        t = min(bend, 0.45 * d1.Length, 0.45 * d2.Length)
        p1, p2 = c - u1 * t, c + u2 * t
        if (p1 - cur).Length > 1e-4: edges.append(Part.LineSegment(cur, p1).toShape())
        bz = Part.BezierCurve(); bz.setPoles([p1, c, p2]); edges.append(bz.toShape()); cur = p2
    edges.append(Part.LineSegment(cur, P[-1]).toShape())
    try:
        path = Part.Wire(edges)
        e0 = edges[0]
        prof = Part.Wire(Part.makeCircle(r, e0.valueAt(e0.FirstParameter), e0.tangentAt(e0.FirstParameter)))
        shape = path.makePipeShell([prof], True, True)
        shape = Part.Solid(shape) if shape.ShapeType == 'Shell' else shape
        if not shape.isValid() or shape.Volume < 1e-3: raise ValueError('bad pipe')
        shape = shape.fuse([Part.makeSphere(r, P[0]), Part.makeSphere(r, P[-1])]).removeSplitter()
        if len(shape.Solids) == 1: shape = shape.Solids[0]
    except Exception as ex:
        log('  pipe fallback for', name, ex); shape = _segments(P, r)
    if shape.isNull() or not shape.Solids: log('  EMPTY wire', name); return
    add('Wire_' + name, shape, color, check=False)
    WIRES.append((name, shape))
def tie(name, p, axis, bundle_r):
    p = V(*p); ax = V(*axis).normalize()
    ring = cyl(bundle_r + 1.0, 2.5, p - ax * 1.25, ax).cut(cyl(bundle_r, 2.5, p - ax * 1.25, ax))
    add('ZipTie_' + name, ring, BLACK, check=False)

AWG16, AWG20, AWG22, USB, SHEATH = 3.0, 2.0, 1.4, 4.0, 3.6
WALL_X = [-133.0, -130.0, -127.0, -124.0]          # right-wall lane: four parallel tracks
LANE_Z = 30.0                                       # wall lane height (above fuses and GND strip)
REAR_Y, REAR_Z = 98.0, 42.0                         # rear trunk: behind the battery, over the rear motors

def into(tp, rise=0.0):
    """end a wire in a terminal hole: (above/below the approach point) -> approach point -> hole"""
    hole, app = tp
    return ([app + V(0, 0, rise)] if rise else []) + [app, hole]
def outof(tp, rise=0.0): return list(reversed(into(tp, rise)))
def up(tp, dz): return (tp[0] + V(0, 0, dz), tp[1] + V(0, 0, dz))   # second wire in the same screw

# 0) Battery leads -> XT60 male (battery side of the mated pair)
for nm, tgt, col, xo in (('plus', XT_BP, W_RED, -86.0), ('minus', XT_BN, W_BLACK, -90.0)):
    wire(f'BT1_lead_{nm}', [(xo, -11.2, 33.0), (xo, -12.0, 37.0), (-80.0, tgt.y, 41.0), (tgt.x + 3.0, tgt.y, tgt.z), tgt], AWG16, col)
# 1) XT60 female -> F1 -> SW1 (deck, spade) -> Q1 board; battery - -> Wago
wire('BT1_plus_to_F1', [XT_P, XT_P + V(-4, 0, 0), (WALL_X[2] + 2, XT_P.y, 36.0), (WALL_X[2], -2.0, LANE_Z), (WALL_X[2], 30, LANE_Z), (FIN['F1'].x, 33, FZ + 6), FIN['F1']], AWG16, W_RED)
wire('BT1_minus_to_Wago', [XT_N, XT_N + V(-4, 0, 0), (-119.0, WAGO[1].y - 3.1, WAGO[1].z), (WAGO[1].x, WAGO[1].y - 3.1, WAGO[1].z), WAGO[1]], AWG16, W_BLACK)
wire('F1_to_SW1', [FOUT['F1'], (FOUT['F1'].x, FOUT['F1'].y + 4, FZ + 6), (WALL_X[0], 68, LANE_Z + 14), (WALL_X[0], 40, LANE_Z + 14), (SW_IN.x, SW_IN.y + 2, SW_IN.z - 3), SW_IN], AWG16, W_RED)
wire('SW1_to_Q1', [SW_OUT, SW_OUT + V(0, -1.5, -3), (-124.0, 24, 28.0), (-133.0, 10, 44.0), (Q_IN[1].x, Q_IN[1].y, 47.0)] + into(Q_IN), AWG16, W_RED)
# 2) Q1 terminal (+BAT) -> F2 / F3 -> J1 pins 1 / 2
wire('Q1_to_F2', outof(Q_OUT_F2) + [(Q_OUT_F2[1].x, Q_OUT_F2[1].y, 44.0), (-131.0, 40, 30.0), (-131.0, 58, 26.0), (FIN['F2'].x, 65, 24.0), (FIN['F2'].x, 65, FZ), FIN['F2']], AWG16, W_RED)
wire('Q1_to_F3', outof(Q_OUT_F3) + [(Q_OUT_F3[1].x, Q_OUT_F3[1].y, 42.0), (-128.0, 24, 32.0), (-123.0, 40, 28.0), (-123.0, 58, 25.0), (FIN['F3'].x, 65, 24.0), (FIN['F3'].x, 65, FZ), FIN['F3']], AWG16, W_RED)
for n, pin, k in (('F2', 1, 0), ('F3', 2, 1)):
    hx = J1[pin][0].x
    wire(f'{n}_to_J1_pin{pin}', [FOUT[n], (FOUT[n].x, FOUT[n].y + 3, FZ + 3), (FOUT[n].x, REAR_Y - 1.5 + 3*k, REAR_Z - 8), (-110, REAR_Y - 1.5 + 3*k, REAR_Z + 3*k),
                                  (hx, REAR_Y - 1.5 + 3*k, REAR_Z + 3*k)] + into(J1[pin], 6.0), AWG16, W_RED)
# 3) +BAT branches: Q1 -> F4 -> buck input; Q1 -> J1 pin 4 (thin sense wire, same screw)
wire('Q1_to_F4', outof(Q_OUT_F4) + [(Q_OUT_F4[1].x, Q_OUT_F4[1].y, 41.0), (-126.0, 24, 31.0), (FIN['F4'].x, 28, LANE_Z - 4), (FIN['F4'].x, FIN['F4'].y - 5, FZ + 4), FIN['F4']], AWG16, W_RED)
wire('F4_to_buck', [FOUT['F4'], (FOUT['F4'].x, FOUT['F4'].y + 5, FZ + 6), (FOUT['F4'].x + 2, 70, REAR_Z - 2), (-104.0, 96, REAR_Z), (-102.0, BK_IN_P[1].y, 47.0)] + into(BK_IN_P), AWG16, W_RED)
q4 = up(Q_OUT_F4, 1.6)
wire('Q1_to_J1_pin4', outof(q4) + [(q4[1].x, q4[1].y, 47.5), (-129.0, 24, 38.0), (WALL_X[3], 40, 36.0), (WALL_X[3] + 1, REAR_Y - 6, REAR_Z - 8),
                       (-110, REAR_Y + 4.5, REAR_Z + 6), (J1[4][0].x, REAR_Y + 4.5, REAR_Z + 6)] + into(J1[4], 6.0), AWG22, W_YEL)
# 4) GND into the Wago: from J1 pin 3, buck IN-, Q1 board
def wago_out(k, dz=0.0):     # leave a Wago hole, turn up and back over the Wago toward the rear
    w = WAGO[k]
    return [w, (w.x, w.y - 3.1, w.z), (w.x, w.y - 3.6, w.z + 6 + dz), (w.x, WG.y + 12, w.z + 10 + dz)]
wire('Wago_to_J1_pin3', wago_out(2) + [(WAGO[2].x, 90, REAR_Z + 4), (-104, REAR_Y + 1.5, REAR_Z + 1.5),
                        (J1[3][0].x, REAR_Y + 1.5, REAR_Z + 1.5)] + into(J1[3], 6.0), AWG16, W_BLACK)
wire('Wago_to_buck_minus', wago_out(3, 1.5) + [(WAGO[3].x, 100, 46.0), (-102.0, BK_IN_N[1].y, 47.0)] + into(BK_IN_N), AWG16, W_BLACK)
w4 = WAGO[4]
wire('Wago_to_Q1_GND', [w4, (w4.x, w4.y - 3.1, w4.z), (w4.x, w4.y - 3.1, 48.0), (-112.0, -14.0, 47.0), (Q_GND[1].x, -14.0, 47.0), (Q_GND[1].x, Q_GND[1].y, 49.0)] + into(Q_GND), AWG22, W_BLACK)
tie('wago_lead', (-102, WG.y + 6, WG.z + 11), (0, 1, 0), 3.5)
tie('right_wall_a', (-131.0, 46, 28.5), (0, 1, 0), 3.0)
tie('right_wall_b', (-118.5, 66, REAR_Z - 4), (0, 1, 0), 3.0)
tie('rear_trunk', (-95, REAR_Y + 1.5, REAR_Z + 2), (1, 0, 0), 5.5)
tie('rear_trunk_2', (-80, REAR_Y + 1.5, REAR_Z + 2), (1, 0, 0), 5.5)
# 5) Buck OUT -> USB-C pigtail -> Orange Pi (up through slot B); buck 5V -> MQ-4 VCC (Dupont)
sb = top_deck.SLOTS[0]
MERGE = V(-102.0, sb[1] + 0.5, 50.0)
wire('Buck_out_plus', outof(BK_OUT_P) + [MERGE + V(0, 0.8, 0)], AWG20, W_RED)
wire('Buck_out_minus', outof(BK_OUT_N) + [(BK_OUT_N[1].x, BK_OUT_N[1].y - 3, 50.5), MERGE + V(0, -0.8, 0)], AWG20, W_BLACK)
wire('Buck_USB_C_to_OPi', [MERGE, (sb[0], sb[1], 52.0), (sb[0], sb[1], DECK_TOP + 2.5), (TYPEC.x, sb[1] + 3, TYPEC.z), (TYPEC.x, oy - 12.0, TYPEC.z)], USB, BLACK)
b5 = up(BK_OUT_P, -1.6)
wire('Buck_5V_to_MQ4_VCC', outof(b5) + [(-101.0, 76, 54.0), (-90.0, 66, 56.5), (-81.0, 60, 56.5), (-81.0, -30, 56.5), (-64.0, -40, 46),
                           MQ_PIN['VCC'] + V(0, 0, 5), MQ_PIN['VCC']], AWG22, W_ORANGE)
# 6) MQ-4 AO / GND (Dupont) -> J8 Dupont on the perfboard (over the front-left motor)
for nm, pin, col, k in (('AO', 1, W_TEAL, 0), ('GND', 2, W_BLACK, 1)):
    p = MQ_PIN[nm]; q = J8[pin]
    lx = -10.5 - 1.6*k
    wire(f'MQ4_{nm}_to_J8', [p, p + V(0, 0, 5), (-36.0, -40.0, 46 + 1.5*k), (lx, -30.0, 46 + 1.5*k), (lx, 50.0, 40.0), (q.x, q.y - 3, q.z + 5), q + V(0, 0, 2), q], AWG22, col, bend=3.0)
tie('mq4_lead', (-11.3, 10.0, 44.6), (0, 1, 0), 2.6)
# 7) E-stop lugs -> J9 Dupont (under the body, then across)
for nm, p, q in (('1', ES_A, J9[1]), ('2', ES_B, J9[2])):
    wire(f'SW2_to_J9_pin{nm}', [V(p.x, p.y, 33.5), V(p.x, p.y, 32.0), V(p.x, 74.0, 33.0), V(q.x, q.y, 37.5), q], AWG22, (0.95, 0.30, 0.65), bend=2.5)
# 8) Data: LiDAR cable -> adapter plug; adapter micro-USB plug -> Orange Pi USB 3.0; ESP32 micro-USB plug -> Pi USB 2.0
wire('LiDAR_to_USB_adapter', [(-35.5, 38, lc.z + 3), (-33, 38, DECK_TOP + 11.5), (ua[0] - 8.0, ua[1] + 4.0, ADP_Z + 8.5), (ua[0] - 8.0, ua[1] + 4.0, ADP_Z + 6.6)], AWG22 * 1.5, BLACK)
wire('USB_adapter_to_OPi', [(ua[0], ua[1] + 18.0, ADP_Z + 4.6), (ua[0], ua[1] + 23.0, DECK_TOP + 2.5), (-12, 60, DECK_TOP + 2.5),
                            (-12, 98, DECK_TOP + 2.5), (-12, PLUG_EXIT_Y - 4, PLUG_LO_Z), (-12, PLUG_EXIT_Y, PLUG_LO_Z)], USB, W_USB)
sc = top_deck.SLOTS[1]
wire('ESP32_USB_to_OPi', [USB_ESP_CABLE, USB_ESP_CABLE + V(0, 4, 2), (USB_ESP.x, 90, 40), (USB_ESP.x, 95, 54), (sc[0], sc[1], 56),
                          (sc[0], sc[1], DECK_TOP + 2.5), (-18, 98, DECK_TOP + 2.5), (-18, PLUG_EXIT_Y - 5, PLUG_HI_Z), (-18, PLUG_EXIT_Y, PLUG_HI_Z)], USB, W_USB)
tie('usb_left_edge', (-15, 70, DECK_TOP + 2.5), (0, 1, 0), 5.5)
# 9) IMU Dupont -> Orange Pi 40-pin, single Dupont housings on pins 1 (3V3), 3 (SDA), 5 (SCL), 9 (GND)
for k, (pin, col, nm) in enumerate([(1, W_RED, '3V3'), (3, W_BLU, 'SDA'), (5, W_YEL, 'SCL'), (9, W_BLACK, 'GND')]):
    x0 = im[0] - 3.81 + 2.54 * k; lx = -91.0 + 1.4 * k; pp = opi_pin(pin); zt = IMU_Z + 4.1 + DUP_H
    wire(f'IMU_{nm}_to_OPi_pin{pin}', [(x0, im[1] + 6.2, zt), (x0, im[1] + 6.2, zt + 3), (x0, im[1] + 12, zt + 3), (lx, 78, OPT + 4.5),
                                        (lx, 88, OPT + 4.5), (lx, 126, OPT + 4.5), (pp.x, 131, pp.z + 6), (pp.x, pp.y, pp.z + 6), pp], AWG22, col, bend=3.0)
tie('imu_lead', (-88.9, 105, OPT + 4.5), (0, 1, 0), 3.2)

# 10) Motor cables: JST XH 6-pin plug on the encoder header -> one sheathed cable over the
#     motor -> split near the terminal; each core enters its own side hole of the KF301
#     (1 M- white, 2 GND black, 3 ENC A yellow, 4 ENC B green, 5 3V3 blue, 6 M+ red).
CORES = [(AWG20, W_WHITE, 'Mminus'), (AWG22, W_BLACK, 'GND'), (AWG22, W_YEL, 'A'), (AWG22, W_GRN, 'B'), (AWG22, W_BLU, '3V3'), (AWG20, W_RED, 'Mplus')]
CAB_Z = 52.0
TERMS = {'M1': (J4, '-y'), 'M3': (J6, '-y'), 'M2': (J5, '+y'), 'M4': (J7, '+x')}
for ref, (side, y, lab) in MOTORS.items():
    pins, face = TERMS[ref]
    xc = enc_x[ref]; zc = AXLE_Z + ENC_PCB_D/2 + 9.0          # top of the XH plug
    mid = (pins[3][0] + pins[4][0]) * 0.5
    if face == '-y':
        B = V(mid.x, -15.5, 44.0)
        sheath = [(xc, y, zc), (xc, y, CAB_Z), (mid.x, y, CAB_Z), (mid.x, -19.0, CAB_Z), B]
        tie(f'{ref}_{lab}', ((xc + mid.x) / 2, y, CAB_Z), (1, 0, 0), SHEATH / 2)
        core = lambda h, o: [B + V(o, 0, 0), (h.x, -11.0, 32.0), (h.x, -11.0, h.z), h]
    elif face == '+y':
        B = V(mid.x, 90.0, 44.0)
        sheath = [(xc, y, zc), (xc, y, CAB_Z), (mid.x, y, CAB_Z), (mid.x, 96.0, CAB_Z), B]
        tie(f'{ref}_{lab}', ((xc + mid.x) / 2, y, CAB_Z), (1, 0, 0), SHEATH / 2)
        core = lambda h, o: [B + V(o, 0, 0), (h.x, 85.5, 32.0), (h.x, 85.5, h.z), h]
    else:                                             # J7: holes face the board centre (+X)
        B = V(-63.0, 74.0, 44.0)
        sheath = [(xc, y, zc), (xc, y, CAB_Z), (-63.0, 95.0, CAB_Z), (-63.0, 80.0, CAB_Z), B]
        tie(f'{ref}_{lab}', (-63.0, 87.0, CAB_Z), (0, 1, 0), SHEATH / 2)
        core = lambda h, o: [B + V(0, o, 0), (-65.5, h.y, 32.0), (-66.5, h.y, h.z), h]
    wire(f'{ref}_{lab}_cable', sheath, SHEATH, BLACK)
    for k, (dia, col, nm) in enumerate(CORES):
        wire(f'{ref}_{lab}_{nm}', core(pins[k + 1][0], (k - 2.5) * 0.64), dia, col, bend=2.5)

# ---- every screw (M3 except the four M2.5 LiDAR screws) -------------------------------------
SCREWS = []
def screw(name, p, d, L, dia=3.0, head_d=5.6, head_h=2.0):
    """p = point under the head, d = direction the shank points"""
    p = V(*p) if not isinstance(p, App.Vector) else p; d = V(*d).normalize()
    s = cyl(dia / 2 - 0.2, L, p, d).fuse(cyl(head_d / 2, head_h, p - d * head_h, d))
    add('Screw_' + name, s, ALU, check=False); SCREWS.append((name, s))
for ref, (side, y, lab) in MOTORS.items():
    for k, (fx_, fy_) in enumerate(motor_mount.foot_holes(side, y)):
        screw(f'Foot_{lab}_{k}_M3x10', (fx_, fy_, PLATE_Z), (0, 0, 1), 10)
    xo = X_MIN if side < 0 else X_MAX
    for sgn in (-1, 1):
        screw(f'Motor_{lab}_{"ab"[sgn > 0]}_M3x6', (xo, y + sgn * MB_FACE_PITCH / 2, AXLE_Z), (-side, 0, 0), 6)
for i, (x, y) in enumerate(POSTS):
    screw(f'PostBase_{i}_M3x10', (x, y, PLATE_Z), (0, 0, 1), 10)
    screw(f'Deck_{i}_M3x10', (x, y, DECK_TOP), (0, 0, -1), 10)
screw('Clamp_M3x8', (PBC[0], PBC[1], CLAMP_Z + clamp_tab.THICK), (0, 0, -1), 8)
for i, (x, y) in enumerate(top_deck.OPI_HOLES_ABS):
    screw(f'Pi_{i}_M3x8', (x, y, OPT), (0, 0, -1), 8)
for i, (dx, dy) in enumerate(top_deck.LIDAR_HOLES):
    screw(f'LiDAR_{i}_M2.5x10'.replace('.', '_'), (lc.x + dx, lc.y + dy, DECK_Z), (0, 0, 1), 10, dia=2.5, head_d=4.5, head_h=1.8)

doc.recompute()
for o, col, chk in PARTS:
    try: o.ViewObject.ShapeColor = col
    except Exception: pass

# ---- fit checks -------------------------------------------------------------------------
log('== key numbers (mm)')
log('wheelbase %.1f, track (wheel centres) %.1f' % (AXLE_Y_REAR - AXLE_Y_FRONT, wheel_x['M1'] - wheel_x['M3']))
log('lidar scan plane z %.1f, Orange Pi top z %.1f, E-stop top z %.1f' % (SCAN_Z, OPI_TOP, ES.z + 15.8))
log('== interferences between solid parts (volume > 1 mm3)')
solids = [(o.Name, o.Shape) for o, c, chk in PARTS if chk]
n = 0
for i in range(len(solids)):
    for j in range(i + 1, len(solids)):
        a, b = solids[i], solids[j]
        if not a[1].BoundBox.intersect(b[1].BoundBox): continue
        try: v = a[1].common(b[1]).Volume
        except Exception as ex: log('  check failed', a[0], b[0], ex); continue
        if v > 1.0: log('  %s x %s : %.1f mm3' % (a[0], b[0], v)); n += 1
log('interferences found:', n)
log('== cables passing through solid parts (> 3 mm3; a few mm3 is a cable end touching its terminal)')
nw = 0
for wname, wshape in WIRES:
    for sname, sshape in solids:
        try:
            if not wshape.BoundBox.intersect(sshape.BoundBox): continue
        except Exception as ex: log('  bbox fail', wname, sname, ex); continue
        try: v = sum(ws.common(sshape).Volume for ws in wshape.Solids)
        except Exception: continue
        if v > 3.0: log('  %s x %s : %.1f mm3' % (wname, sname, v)); nw += 1
log('cable clashes:', nw)
log('== screws: anything a screw runs into, other than the part it threads into')
SCREW_OK = {'Motor_': ('_Gearbox',), 'LiDAR_': ('U6_RPLiDAR_A1M8_Base',), 'Pi_': ('U5_OrangePi4Pro_PCB',)}
ns = 0
for sname, sshape in SCREWS:
    for pname, pshape in solids:
        if any(sname.startswith(k) and any(tag in pname for tag in v) for k, v in SCREW_OK.items()): continue
        try:
            if not sshape.BoundBox.intersect(pshape.BoundBox): continue
            v = sshape.common(pshape).Volume
        except Exception as ex: log('  screw check failed', sname, pname, ex); continue
        if v > 0.5: log('  %s x %s : %.1f mm3' % (sname, pname, v)); ns += 1
log('screws: %d modelled, %d clashes' % (len(SCREWS), ns))
bb = Part.makeCompound([o.Shape for o, c, chk in PARTS if not o.Shape.isNull()]).BoundBox
log('assembly box %.1f x %.1f x %.1f' % (bb.XLength, bb.YLength, bb.ZLength))

doc.saveAs(os.path.join(HERE, 'sentinel_assembly.FCStd'))
GROUND_Z = AXLE_Z - WHEEL_D / 2
for o, c, chk in PARTS:
    o.Placement = App.Placement(V(-X0, -Y0, -GROUND_Z), App.Rotation())
doc.recompute()
import ImportGui
ImportGui.export([o for o, c, chk in PARTS], os.path.join(HERE, 'sentinel_assembly.step'))
log('exported', len(PARTS), 'objects')

# ---- base level only: plate and what sits on it (no deck, no wheels, no deck cables) -------
DECK_PREFIX = ('TopDeck', 'U5_', 'U6_', 'U7_', 'SW1', 'SW2', 'Q1_', 'D1_', 'R1_', 'U4_', 'Plug_', 'ZipTie_usb', 'ZipTie_imu', 'ZipTie_deck',
               'Screw_Deck', 'Screw_Pi', 'Screw_LiDAR')
DECK_WIRES = ('F1_to_SW1', 'SW1_to_Q1', 'Q1_to_F', 'Q1_to_J1', 'F4_to_buck', 'Wago_to_buck', 'Wago_to_Q1', 'SW2_to_J9', 'Buck_5V',
              'Buck_', 'ESP32_USB', 'LiDAR_', 'USB_adapter', 'IMU_')
def on_base(o):
    n = o.Name
    if n.startswith(DECK_PREFIX): return False
    if any(k in n for k in ('_Tyre', '_Hub', '_Coupler')): return False
    if n.startswith('Wire_') and n[5:].startswith(DECK_WIRES): return False
    return True
base_objs = [o for o, c, chk in PARTS if on_base(o)]
ImportGui.export(base_objs, os.path.join(HERE, 'base_level_assembly.step'))
log('base level: exported', len(base_objs), 'objects')
# ---- close-ups for checking connections (placements are already shifted: plate centre at X=Y=0)
def in_box(o, x1, x2, y1, y2, zmax):
    b = o.Shape.BoundBox
    cx, cy = (b.XMin + b.XMax) / 2 + X0, (b.YMin + b.YMax) / 2 + Y0       # back to the build frame
    return x1 <= cx <= x2 and y1 <= cy <= y2 and b.ZMin + GROUND_Z <= zmax and not o.Name.startswith(('TopDeck', 'Standoff'))
for nm, box_ in (('detail_perfboard', (-80, -6, -20, 96, 58)), ('detail_power', (-136, -78, -20, 140, 62))):
    objs = [o for o, c, chk in PARTS if in_box(o, *box_)]
    ImportGui.export(objs, os.path.join(HERE, nm + '.step')); log(nm, len(objs), 'objects')
# ---- build stages for the assembly guide (cumulative, base level; then the deck on its own) ----
import re
def stage_of(o):
    n = o.Name
    if any(k in n for k in ('_Tyre', '_Hub', '_Coupler')) or n.startswith('Screw_Deck'): return 8
    if not on_base(o): return 7
    if n.startswith(('BasePlate', 'MotorMount', 'Screw_Foot')): return 1
    if n.startswith('Screw_Motor') or (re.match(r'M[1-4]_', n) and 'XH6' not in n): return 2
    if n.startswith(('Standoff', 'Screw_PostBase')): return 3
    if n.startswith(('Wire_', 'ZipTie_')) or 'XH6' in n or 'Dupont' in n: return 6
    if n.startswith(('Perfboard', 'ClampTab', 'Screw_Clamp', 'U1_', 'U2_', 'U3_', 'J')) or re.match(r'[CR]\d+_', n): return 4
    if n.startswith(('BT1_', 'TB1_', 'U8_')) or re.match(r'F\d_', n): return 5
    return 6
stages = {}
for o, c, chk in PARTS: stages.setdefault(stage_of(o), []).append(o)
for k in range(1, 7):
    objs = [o for s in range(1, k + 1) for o in stages.get(s, [])]
    ImportGui.export(objs, os.path.join(HERE, 'build_step%d.step' % k)); log('build_step%d' % k, len(objs), 'objects')
ImportGui.export(stages.get(7, []), os.path.join(HERE, 'build_step7.step')); log('build_step7 (deck)', len(stages.get(7, [])), 'objects')
LOG.close()
os._exit(0)
