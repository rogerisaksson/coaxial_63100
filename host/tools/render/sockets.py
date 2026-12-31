"""A tube's socket printed standing up its tube: its mouth's stresses, the least collar that holds.

    sockets.collared(ld, r, thick, bore[, clip])   # mm: the least collar a mouth holds `ld` with
    sockets.mouth(collar, ld, r, thick, bore)      # (principal, along the tube) MPa at the mouth

A tube's foot or head is printed standing up its tube (`prints.py`, the user's rule), so the bending its mouth
carries runs across its layers: the spigot in the tube and the collar round it are held to the printed polymer's
allowable in principal stress and to ACROSS of it along the tube (`knee_loads.ACROSS`). The thigh's top socket, the
knuckle's, carries the hip's moments and may not pass the knuckle's outer face on the arm's pad: its collar is cut
flat there where it would.
"""
import functools
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import knee_loads as kl  # noqa: E402

#: The most collar a socket's mouth is given, mm (`collared`); the cells a cut collar's section is read on, mm.
COLLARS, CUT_MM = 24, 0.2
#: A limb's spigot's surface in from its tube's outside - the stock's wall and the bond's line -, m, and the least wall
#: the cables' bore leaves it, m.
SPIGOT_IN_M, BORE_WALL_M = 0.0012, 1e-3 * kl.WALL


def bored(tube, bore_r):
    """How far off a limb's tube's axis, `tube` m round, its cables' bore of `bore_r` stands, m: as far as the spigot's
    least wall lets it, onto the swing's neutral axis."""
    return tube - SPIGOT_IN_M - bore_r - BORE_WALL_M


def stock_wall(r):
    """A stock tube's wall, mm, `r` mm round (`materials.toml`'s [tubes]): the least wall where its size is none."""
    from machine.body import mechatronics
    stock = {round(float(d), 1): float(w) for d, w in mechatronics.materials()['tubes']['stock']}
    return 1e3 * stock.get(round(2.0 * r, 1), float(mechatronics.materials()['min_wall_m']))


def mouth(collar, ld, r, thick, bore, clip=None):
    """(the most principal stress, the most stress along the tube) MPa at a tube's mouth in its printed spigot and
    `collar` mm round it (none at 0), all of `ld` at once: the tube `r` mm round, `thick` its wall, the spigot's
    cable bore `bore` mm across as far off its axis as the least wall lets it, on the swing's neutral axis; the
    collar cut flat `clip` mm off the axis across the swing (a print's face it may not pass), where given."""
    if clip is not None and r + kl.BOND + collar > clip:
        return _cut_mouth(collar, ld, r, thick, bore, clip)
    rs, rb = r - thick - kl.BOND, bore / 2.0
    discs = [(rs, 0.0, 1.0), (rb, -(rs - rb - kl.WALL), -1.0)]
    discs += [(r + kl.BOND + collar, 0.0, 1.0), (r + kl.BOND, 0.0, -1.0)] if collar else []
    area = sum(s * math.pi * q * q for q, _x, s in discs)
    xc = sum(s * math.pi * q * q * x for q, x, s in discs) / area
    ix = sum(s * math.pi * q ** 4 / 4.0 for q, _x, s in discs)
    iz = sum(s * (math.pi * q ** 4 / 4.0 + math.pi * q * q * (x - xc) ** 2) for q, x, s in discs)
    c = max(q for q, _x, s in discs if s > 0)
    shear, most, along = ld['torsion'] * c / (ix + iz), 0.0, 0.0
    for t in (math.radians(d) for d in range(360)):
        normal = ld['swing'] * c * math.sin(t) / ix + ld['lateral'] * (c * math.cos(t) - xc) / iz + ld['axial'] / area
        most, along = max(most, normal / 2.0 + math.hypot(normal / 2.0, shear)), max(along, normal)
    return most, along


def _cut_mouth(collar, ld, r, thick, bore, clip):
    """`mouth` of a collar cut flat at `clip`, its section read on CUT_MM cells: the swing's and the lateral's
    bending both whole at once each way, through the cut section's own second moments and their product."""
    import numpy as np
    rs, rb, out = r - thick - kl.BOND, bore / 2.0, r + kl.BOND + collar
    e = rs - rb - kl.WALL
    g = np.mgrid[-out:out:CUT_MM, -out:out:CUT_MM].reshape(2, -1).T + 0.5 * CUT_MM   # (across the swing, along it)
    rho = np.hypot(g[:, 0], g[:, 1])
    ring = (rho >= r + kl.BOND) & (rho <= out) & (g[:, 0] <= clip)
    p = g[((rho <= rs) & (np.hypot(g[:, 0] + e, g[:, 1]) > rb)) | ring]
    cell = CUT_MM ** 2
    area, q = len(p) * cell, p - p.mean(axis=0)
    ix, iz, ixz = (q[:, 1] ** 2).sum() * cell, (q[:, 0] ** 2).sum() * cell, (q[:, 0] * q[:, 1]).sum() * cell
    along = 0.0
    for sign in ((1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)):   # sigma = g . (x, z), its moment -(lateral, swing)
        grad = np.linalg.solve(np.array(((ixz, ix), (-iz, -ixz))), (-sign[0] * ld['swing'], sign[1] * ld['lateral']))
        along = max(along, ld['axial'] / area + float(np.abs(q @ grad).max()))
    shear = ld['torsion'] * float(np.linalg.norm(q, axis=1).max()) / (ix + iz)
    return along / 2.0 + math.hypot(along / 2.0, shear), along


def collared(ld, r, thick, bore, clip=None):
    """The least collar, mm, a tube's socket holds `ld` with at its mouth (`mouth`, cut at `clip` where given): its
    principal stress within the printed polymer's allowable and its stress along the tube within ACROSS of it - a
    socket is printed standing up its tube (`prints.py`), so the mouth's bending runs across its layers. COLLARS at
    the most."""
    from machine.body import structural
    allow = structural.PAHT_CF[2]
    lines = range(round(kl.BEARING / kl.LINE), int(COLLARS / kl.LINE) + 1)
    for w in [0] + [round(kl.LINE * n, 6) for n in lines]:
        most, along = mouth(w, ld, r, thick, bore, clip)
        if most <= allow and along <= kl.ACROSS * allow:
            return w
    return COLLARS


def knuckle_face():
    """The knuckle's outer face on the arm's pad, m off the thigh's tube's axis toward the pad: no collar passes it."""
    from tools.render import hip_laid as hl, knee_clamped as kc
    return hl.stacks()['pitch']['gear'][1] + hl.arm_x() - hl.PAD_M - kc.laid()['bone']


@functools.lru_cache(maxsize=None)
def knuckle_collar():
    """The collar round the thigh's tube's mouth in the knuckle, m: the least that holds the hip's moments at the
    margin (`loads` - the most the thigh's top bears: its moment falls from the hip toward the foot) by both of
    `knee_loads.collared`'s rules - printed standing up its tube, its bending across its layers -, its spigot solid,
    the collar cut flat at the knuckle's outer face where it would pass it (`knuckle_face`)."""
    from tools.render import hip_laid as hl
    got = hl.loads()
    (_fx, fy, _fz), (mx, my, mz) = got['force'], got['moment']
    r = kl.tube('knee')[0]                               # the thigh's tube
    ld = {'swing': abs(mx), 'lateral': abs(mz), 'torsion': abs(my), 'axial': abs(fy)}
    return 1e-3 * collared(ld, r, stock_wall(r), 0.0, 1e3 * knuckle_face())
