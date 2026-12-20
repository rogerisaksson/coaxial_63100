"""Auxiliary overlay, thermal tinting, and actuator-wire layers for `coaxial.graphics.gynoid`."""
from coaxial.graphics import mechanism
from coaxial.graphics.callouts import line, packed
from coaxial.graphics.lit import paint, project
from coaxial.graphics.raster import DOTS_X, DOTS_Y
from machine.rig import ansi

MARK = (((0, 0), '\u253c'), ((-1, 0), '\u2500'), ((-2, 0), '\u2500'), ((1, 0), '\u2500'),
        ((2, 0), '\u2500'), ((0, -1), '\u2502'), ((0, 1), '\u2502'))


def marked(overlay, mark, m, cam, centre, travel, width, *, height, np):
    """Stamp a 3D target crosshair `mark` onto `overlay` at its projected Braille cell."""
    point, ink = mark
    at = np.asarray(point, float) - (travel[0], 0.0, travel[1])
    sx, sy, w = project(at[None, :], m, cam, centre)
    if w[0] <= 0.0:
        return overlay
    out = dict(overlay or {})
    col, row = int(sx[0] // DOTS_X), int(sy[0] // DOTS_Y)
    for (dc, dr), char in MARK:
        if 0 <= row + dr < height and 0 <= col + dc < width:
            out[(row + dr, col + dc)] = (ord(char), packed(ink, None))
    return out


def heated(who, heat):
    """Return `who.materials` tinted with per-joint thermal colors when `heat` is non-empty."""
    if not heat:
        return who.materials
    mats = who.materials.copy()
    for joint, celsius in heat.items():
        if joint not in who.drums:
            continue
        worn, i = paint(ansi.thermal_rgb(celsius)), who.drums[joint]
        mats[slice(*who.spans[i])] = worn
        for part, corners in who.patches.get(joint, ()):
            mats[who.spans[part][0] + corners] = worn
    return mats


def wired(who, frames, root, m, fine, centre, np):
    """Rasterize actuator wire layers (`see='actuators'`) into `(depth, rgb, layers)`."""
    depth = np.zeros((int(fine['height']), int(fine['width'])))
    rgb, layers = np.zeros(depth.shape + (3,)), mechanism.wires(who.parts, frames)
    low = 0.0 if root is not None else min(min(a[:, 1].min(), b[:, 1].min()) for a, b, _ink in layers)
    out = []
    for a, b, ink in layers:
        ax, ay, aw = project(a - (0.0, low, 0.0), m, fine, centre)
        bx, by, bw = project(b - (0.0, low, 0.0), m, fine, centre)
        dots = np.zeros(depth.shape, bool)
        for k in np.flatnonzero((aw > 0.0) & (bw > 0.0)):
            line(dots, (ax[k], ay[k]), (bx[k], by[k]))
        out.append((dots, ink))
    return depth, rgb, out
