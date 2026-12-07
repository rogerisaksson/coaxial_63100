"""Face plate surface laws z(x, y) in canonical mm, each plate with its fitted grid."""
import math

from tools.render import face_cranium as fc, face_hull as fhull


def eval_cranio_z(ax, fy):
    ax, fy, s = abs(float(ax)), float(fy), fc._sstep
    z0 = fhull.eval_side_midline_z(min(206.0, max(105.0, fy)))
    rx = 52.0 - 3.2 * s(172.0, 202.0, fy)
    drop = 44.6 + 3.0 * s(166.0, 196.0, fy) + 3.2 * s(156.0, 140.0, fy)
    lat = 4.2 * s(41.0, 53.5, ax) * s(134.0, 148.0, fy) * s(185.5, 172.5, fy)
    return z0 - drop * ((ax / rx) ** 2.16) - lat


_eval_wing_z = eval_cranio_z


def _orbital_bridge_pull_mm(ax, fy):
    yf = 137.0 - 0.5 * ((137.0 - float(fy)) + math.hypot(137.0 - float(fy), 3.4))
    u = (yf - 103.5) / 28.0 - (abs(float(ax)) - 10.5) / 18.5
    return 10.4 * ((0.5 * (u + math.hypot(u, 0.18))) ** 1.45)


def _lacrimal_recess_mm(ax, fy):
    fa, yf = abs(float(ax)), float(fy)
    orb = math.exp(-(((fa - 18.5) / 12.0) ** 2 + ((yf - 138.2) / 12.0) ** 2))
    return 1.8 * orb + _orbital_bridge_pull_mm(fa, yf)


def _eval_brow_z(x, y):
    ax, fy = abs(float(x)), float(y)
    arch = 2.1 * math.exp(-(((ax - 23.0) / 18.0) ** 2 + ((fy - 158.5) / 8.0) ** 2))
    hood = 2.1 * math.exp(-(((ax - 22.0) / 14.0) ** 2 + ((fy - 145.0) / 6.5) ** 2))
    mlac = 0.22 * _orbital_bridge_pull_mm(ax, fy) * fc._sstep(155.0, 144.0, fy)
    return eval_cranio_z(ax, fy) + arch - hood - mlac


def _eval_midface_z(ax, fy):
    z0 = 67.00 + 0.05 * (fy - 125.0) - 0.11 * max(0.0, fy - 142.0)
    rx = 52.0 + 0.8 * fc._sstep(122.0, 142.0, fy)
    return z0 - 52.5 * ((ax / rx) ** 2.40) - _lacrimal_recess_mm(ax, fy)


def _eval_icheek_z(x, y):
    """The midface law, receding beside the nose from the mouth seam up under the eye: 1.0 mm at the mouth seam
    (y 100, where the cheek stands 0.64 mm over the mouth), 1.6 mm under the eye (y 135), gone above the eye by y 165
    and toward the outer cheek's seam by |x| 26."""
    ax, fy, s = abs(float(x)), float(y), fc._sstep
    return _eval_midface_z(ax, fy) - s(26.0, 12.0, ax) * (1.0 + 0.6 * s(100.0, 135.0, fy)) * s(165.0, 148.0, fy)


def _eval_ocheek_z(x, y):
    ax, fy, s = abs(float(x)), float(y), fc._sstep
    wb = s(137.0, 148.0, fy) * s(31.0, 43.0, ax)
    ey = 0.16 * s(138.0, 145.5, fy) * s(150.5, 146.5, fy) * s(34.5, 27.5, ax)
    lat = (1.0 - wb) * 6.0 * s(41.0, 53.5, ax) * s(112.0, 126.0, fy)
    return _eval_midface_z(ax, fy) * (1.0 - wb) + _eval_brow_z(ax, fy) * wb - ey - 1.9 * s(50.0, 59.0, ax) * s(134.0, 152.0, fy) - lat


#: The diamond's keystone: the half-width (mm), centre row and half-height of the rhombus its tent rises over.
KEY_X, KEY_Y, KEY_H = 13.5, 178.5, 14.5


def nose_ridge_z(fy):
    """Height of the nose's ridge at height `fy`: the crest from the bridge, bowed in between the tip and the eyes as the
    head's midline profile bows from its chord, up to its root, which ends flat on the forehead, at the diamond's
    own height at the keystone's tip."""
    tip, zm, ya, yb = KEY_Y - KEY_H, fhull.eval_side_midline_z, 113.2, 133.2
    fb = min(yb, max(ya, fy))
    bow = zm(fb) - zm(ya) - (zm(yb) - zm(ya)) * (fb - ya) / (yb - ya)
    zg, zl = 67.4 + (plate_z('forehead-diamond')(0.0, tip) - 67.4) * fc._sstep(137.5, tip, fy), 67.4 + 12.8 * (133.2 - fy) / 20.7 + bow
    return zg + 0.5 * ((zl - zg) + math.hypot(zl - zg, 0.72))


def _eval_diamond_z(x, y):
    """The cranium under the keystone's tent."""
    fy = float(y)
    return eval_cranio_z(x, fy) + 0.30 + 0.70 * max(0.0, 1.0 - abs(float(x)) / KEY_X - abs(fy - KEY_Y) / KEY_H)


def plate_z(pid):
    """Surface z(x, y) mm of the plates on panel grid `pid`: their law plus the fitted grid offset."""
    law = {'face-brows': _eval_brow_z, 'face-inner-cheeks': _eval_icheek_z, 'face-outer-cheeks': _eval_ocheek_z, 'forehead-wings': eval_cranio_z,
           'forehead-diamond': _eval_diamond_z}[pid]
    return lambda x, y: law(x, y) + fhull.panel_offset(pid, float(x), float(y))
