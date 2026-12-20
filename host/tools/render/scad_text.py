"""The CSG tree's text for OpenSCAD: its numbers, polygons, polyhedra and axes, in millimetres.

    scad_text.polyhedron(tris)                   # a closed mesh as one `polyhedron(...)`
    scad_text.extruded(body, a, b, axis)         # a 2-d body's text stood along an axis
"""


def num(x):
    """Format float in mm cleanly for OpenSCAD output."""
    return ('%.4f' % float(x)).rstrip('0').rstrip('.') or '0'


def pts(points, scale=1e3):
    """A 2-d polygon's corners as OpenSCAD lists them, scaled to mm."""
    return '[' + ', '.join('[%s, %s]' % (num(scale * p[0]), num(scale * p[1])) for p in points) + ']'


def indented(txt, spaces=2):
    """`txt` a level deeper, its empty lines left."""
    pad = ' ' * spaces
    return '\n'.join(pad + ln if ln else ln for ln in txt.splitlines())


def polyhedron(tris, scale=1e3):
    """Compile arbitrary closed mesh `tris` into an OpenSCAD `polyhedron(points=..., faces=...)` in mm."""
    import numpy as np
    if not tris:
        return 'union() {}'
    arr = scale * np.array([t for t, _c in tris], float)
    corners, inv = np.unique(np.round(arr.reshape(-1, 3), 5), axis=0, return_inverse=True)
    faces = inv.reshape(-1, 3)
    p_str = ', '.join('[%s, %s, %s]' % (num(x), num(y), num(z)) for x, y, z in corners)
    f_str = ', '.join('[%d, %d, %d]' % (int(a), int(b), int(c)) for a, b, c in faces)
    return 'polyhedron(points=[%s], faces=[%s]);' % (p_str, f_str)


def turned(body, axis):
    """Orient Z-aligned OpenSCAD block onto `axis`."""
    if axis == 0:
        return 'rotate([0, 90, 0]) rotate([0, 0, 90]) {\n%s\n}' % indented(body)
    if axis == 1:
        return 'rotate([-90, 0, 0]) rotate([0, 0, -90]) {\n%s\n}' % indented(body)
    return body


def extruded(body, a, b, axis):
    """Orient Z-extruded OpenSCAD block onto `axis` over `[a, b]` m."""
    lo, hi = min(a, b), max(a, b)
    ext = 'linear_extrude(height=%s) {\n%s\n}' % (num(1e3 * (hi - lo)), indented(body))
    if axis < 2:
        t = '[%s, 0, 0]' if axis == 0 else '[0, %s, 0]'
        return ('translate(' + t + ') %s') % (num(1e3 * lo), turned(ext, axis))
    return 'translate([0, 0, %s]) {\n%s\n}' % (num(1e3 * lo), indented(ext))
