# Sentinel Scout chassis v2: shared dimensions and helpers for every printed part.
# Frame (kept from the original Onshape parts): mm, Z up, robot front = -Y, robot left = +X.
import os, math
import Part, FreeCAD as App
from FreeCAD import Vector as V

HERE = os.path.dirname(os.path.abspath(__file__))

# ---- outline and levels ---------------------------------------------------------
X_MIN, X_MAX = -135.054, -5.054          # 130 mm wide
Y_MIN, Y_MAX = -56.485, 143.515          # 200 mm long
X0, Y0 = (X_MIN + X_MAX) / 2, (Y_MIN + Y_MAX) / 2
CORNER_R = 8.0
PLATE_TOP, PLATE_T = 10.0, 5.0           # base plate: Z 5..10
PLATE_Z = PLATE_TOP - PLATE_T
DECK_Z, DECK_T = 60.0, 4.0               # top deck: Z 60..64
DECK_TOP = DECK_Z + DECK_T
POST_L = DECK_Z - PLATE_TOP              # 50 mm standoffs
POSTS = [(X_MIN + 9.5, Y_MAX - 9.5), (X_MAX - 9.5, Y_MAX - 9.5), (X_MIN + 9.5, Y_MIN + 9.5), (X_MAX - 9.5, Y_MIN + 9.5)]

# ---- drivetrain (JGA25-370, 65 mm wheels) --------------------------------------
AXLE_H = 15.0                            # shaft centre above the plate top
AXLE_Z = PLATE_TOP + AXLE_H
AXLE_Y_FRONT, AXLE_Y_REAR = Y0 - 68.8, Y0 + 68.8          # 137.6 mm wheelbase (as the original)
MOTORS = {'M1': (+1, AXLE_Y_FRONT, 'FL'), 'M2': (+1, AXLE_Y_REAR, 'RL'),
          'M3': (-1, AXLE_Y_FRONT, 'FR'), 'M4': (-1, AXLE_Y_REAR, 'RR')}   # side +1 = robot left (+X)

# ---- holes sized for FDM printing (holes print about 0.2 mm tight) --------------
M3_CLEAR = 3.4          # M3 screw passes freely
M3_PILOT = 2.8          # M3 screw cuts its own thread in the plastic
M25_CLEAR = 3.0         # M2.5 screw passes freely (RPLIDAR only)

# ---- motor cradle bracket (local frame: u inward along the shaft, v along Y, w up from the plate)
MB_WALL_T = 3.0
MB_HALF_W = 14.0
MB_WALL_H = 30.0
MB_BLOCK_L = 24.0
MB_BLOCK_H = 9.0
MB_TROUGH_D = 25.6      # Ø25 gearbox + 0.6
MB_BOSS_D = 7.6         # Ø7 gearbox boss + 0.6
MB_FACE_PITCH = 17.0    # JGA25 face holes: 2 x M3, 17 mm apart (slots accept 15..19)
MB_FACE_SLOT = (5.0, 3.4)
MB_FOOT_U = (9.0, 21.0)
MB_FOOT_V = 10.25

# ---- helpers -----------------------------------------------------------------------
def box(x0, y0, z0, dx, dy, dz): return Part.makeBox(dx, dy, dz, V(x0, y0, z0))
def cbox(cx, cy, z0, dx, dy, dz): return box(cx - dx/2, cy - dy/2, z0, dx, dy, dz)
def cyl(r, h, p, d=V(0, 0, 1)): return Part.makeCylinder(r, h, V(*p) if not isinstance(p, App.Vector) else p, d)
def hole(x, y, d, z0, h): return cyl(d / 2, h, V(x, y, z0))

def slot(x, y, lx, wy, z, h):
    """rounded slot centred at (x, y), lx long in X and wy in Y"""
    r = min(lx, wy) / 2
    if abs(lx - wy) < 1e-6: return cyl(r, h, V(x, y, z))
    if lx > wy:
        a, b = V(x - lx/2 + r, y, z), V(x + lx/2 - r, y, z)
        mid = box(a.x, y - r, z, b.x - a.x, 2*r, h)
    else:
        a, b = V(x, y - wy/2 + r, z), V(x, y + wy/2 - r, z)
        mid = box(x - r, a.y, z, 2*r, b.y - a.y, h)
    return cyl(r, h, a).fuse(cyl(r, h, b)).fuse(mid)

def slab(x1, y1, x2, y2, z, t, r=CORNER_R, chamfer=0.8):
    """plate with rounded corners and a chamfered top edge"""
    s = Part.makeBox(x2 - x1, y2 - y1, t, V(x1, y1, z))
    if r > 0:
        s = s.makeFillet(r, [e for e in s.Edges if abs(e.Vertexes[0].Point.z - e.Vertexes[-1].Point.z) > t - 0.01])
    if chamfer > 0:
        top = [e for e in s.Edges if all(abs(v.Point.z - (z + t)) < 1e-6 for v in e.Vertexes)]
        s = s.makeChamfer(chamfer, top)
    return s

def prism_yz(pts, x1, x2):
    """extrude a polygon given in (y, z) along X from x1 to x2"""
    w = Part.makePolygon([V(x1, y, z) for y, z in pts] + [V(x1, pts[0][0], pts[0][1])])
    return Part.Face(w).extrude(V(x2 - x1, 0, 0))

FONT = '/System/Library/Fonts/Supplemental/Arial Bold.ttf'
def text_solid(txt, size, depth, x, y, z_top, rot_deg=180.0):
    """letters as a solid to cut from a top face (0 = reads along +X; 180 = readable from behind the robot).
    (x, y) is the centre of the text. Returns None if the font is not available."""
    try:
        chars = Part.makeWireString(txt, FONT, size, 0)
        faces = []
        for ch in chars:
            if ch: faces.append(Part.makeFace(ch, 'Part::FaceMakerBullseye'))
        if not faces: return None
        c = Part.makeCompound(faces)
        bb = c.BoundBox
        c.translate(V(-(bb.XMin + bb.XMax) / 2, -(bb.YMin + bb.YMax) / 2, 0))
        c.rotate(V(0, 0, 0), V(0, 0, 1), rot_deg)
        c.translate(V(x, y, z_top - depth))
        return c.extrude(V(0, 0, depth + 0.01))
    except Exception:
        return None

def bake(s):
    """turn a shape's placement (from translate / rotate) into real geometry, so moving the
    document object later cannot lose it"""
    m = s.Placement.toMatrix()
    s.Placement = App.Placement()
    s.transformShape(m, True)
    return s

def measure(shape):
    bb = shape.BoundBox
    dims = sorted([bb.XLength, bb.YLength, bb.ZLength], reverse=True)
    return {'volume_cm3': round(shape.Volume / 1000, 1), 'area_cm2': round(shape.Area / 100, 1),
            'size_x_mm': round(dims[0], 1), 'size_y_mm': round(dims[1], 1), 'size_z_mm': round(dims[2], 1)}

def export_part(name, shape, color, qty=1, title=None, order=True):
    """Validate, then write <name>.FCStd, <name>.step (coloured when the GUI is up), <name>.stl
    (moved so its lowest corner is the origin: the print orientation) and <name>.fab.json."""
    import json
    assert shape.isValid(), name + ' is not a valid solid'
    assert len(shape.Solids) == 1, name + ' must be one solid, got %d' % len(shape.Solids)
    doc = App.newDocument(name)
    o = doc.addObject('Part::Feature', name); o.Shape = shape
    doc.recompute()
    step = os.path.join(HERE, name + '.step')
    try:
        o.ViewObject.ShapeColor = color
        import ImportGui; ImportGui.export([o], step)
    except Exception:
        shape.exportStep(step)
    doc.saveAs(os.path.join(HERE, name + '.FCStd'))
    import MeshPart
    bb = shape.BoundBox
    flat = shape.copy(); flat.translate(V(-bb.XMin, -bb.YMin, -bb.ZMin))
    MeshPart.meshFromShape(Shape=flat, LinearDeflection=0.05, AngularDeflection=0.2).write(os.path.join(HERE, name + '.stl'))
    m = measure(shape)
    fab = {'kind': '3dp', 'name': title or name, 'source': name + '.step', 'qty': qty,
           'options': {'process': 'fdm', 'material': 'pla', 'color': 'black'}, 'features': m}
    if not order: fab['order'] = False
    json.dump(fab, open(os.path.join(HERE, name + '.fab.json'), 'w'), indent=1)
    open(os.path.join(HERE, name + '.log'), 'w').write('%s valid=%s solids=%d %s\n' % (name, shape.isValid(), len(shape.Solids), m))
    App.closeDocument(doc.Name)
    return m
