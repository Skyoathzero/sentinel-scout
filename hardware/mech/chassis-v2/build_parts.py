# Builds every printed part in one FreeCAD session (STEP with colours, STL in print orientation,
# FCStd, fab.json, log). Run: QT_QPA_PLATFORM=offscreen FreeCAD mech/build_parts.py
import os, sys, traceback
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
out = open(os.path.join(HERE, 'build_parts.log'), 'w')
try:
    from chassis import export_part
    import base_plate, top_deck, motor_mount, standoff, clamp_tab, fit_coupon
    for name, mod, qty, title, order in (('base_plate', base_plate, 1, 'Base plate', True), ('top_deck', top_deck, 1, 'Top deck', True),
                                         ('motor_mount', motor_mount, 4, 'Motor cradle bracket', True), ('standoff', standoff, 4, 'Standoff 50 mm', True),
                                         ('clamp_tab', clamp_tab, 2, 'Clamp tab', True), ('fit_coupon', fit_coupon, 1, 'Fit-test coupon', False)):
        m = export_part(name, mod.shape, mod.COLOR, qty=qty, title=title, order=order)
        out.write('%s ok %s\n' % (name, m)); out.flush()
except Exception:
    out.write(traceback.format_exc())
out.close()
os._exit(0)
