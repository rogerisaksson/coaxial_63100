"""What lies down the robot's back as drawn: honeycomb plates that lap, and a shoulder blade a side.

    parts = back_plates.parts()                      # [(name, '*', (), offset, 0.0, mesh)], none where the build tells none
    back_plates.posed(parts, placed, frames)         # each one's (turn, spot) filled into `frames`

Where each lies is `machine.body.lapped`'s, the model's own sum, compiled. A mesh here is the plate as it is printed, standing
(`tools/render/prints.py`). docs/findings/back.md
"""
import functools

from coaxial.graphics.guard_slab import FILL, Arc
from coaxial.graphics.guards import cells
from coaxial.graphics.livery import BOARD, FRAME
from coaxial.graphics.shapes import joined
from machine.body import guards, lapped

#: How wide a plate's rim is, and how far under the rim's face its honeycomb ends, m: run into the rim, it is hid.
RIM_M, UNDER_M = 0.5 * 0.007, 0.00025


def _shelled(np, loops, round_=False):
    """The triangles of the shells through `loops` (n, k, m): n bodies of k loops of m points each, a loop's points one after the other about
    the body, seen from outside; its last loop closed on its first where `round_`."""
    first, then = loops, np.roll(loops, -1, axis=1)
    if not round_:
        first, then = first[:, :-1], then[:, :-1]
    a, b, c, d = first, np.roll(first, -1, axis=2), np.roll(then, -1, axis=2), then
    return np.concatenate([np.stack([a, c, b], -1), np.stack([a, d, c], -1)], axis=2).reshape(-1, 3)


def _capped(np, m):
    """The triangles that fill a loop of `m` points told from its outline's end on, in strips straight up it: exact on what is bent about
    its height alone."""
    i = np.arange(m // 2)
    j, down, on = i + 1, (m - i) % m, m - i - 1
    tris = np.concatenate([np.stack([i, j, on], 1), np.stack([i, on, down], 1)])
    return tris[(tris[:, 0] != tris[:, 1]) & (tris[:, 1] != tris[:, 2]) & (tris[:, 0] != tris[:, 2])]


def plate(tall, wide, around, taper=0.0):
    """A plate's mesh as it is printed, closed bodies one on the other: a skin half its thickness, a rim round it and a honeycomb on it;
    `tall` and `wide`, bent `around`, m, its head `taper` wider than its middle. The middle of its head is the origin, its face behind, the
    way -z."""
    from coaxial.model.blocks import numpy as np
    thick = lapped.LAPPED['thick_m']
    slab, skin = Arc(tall, wide, around, (lapped.LAPPED['power'], taper)), 0.5 * thick
    m = len(slab.u)
    whole, window = (slab.yh, slab.ah), (slab.yh - RIM_M, slab.ah - RIM_M / around)

    def loop(box, off):
        tall, wide = box
        heights, angles = slab.bent(0.0, tall, wide, slab.u, slab.v)
        return slab.skinned(heights, angles, off)
    cy, ca, ry, ra = cells(slab, 0.0, *window)
    rings = np.stack([slab.hexed(cy, ca, s * ry, s * ra, off).reshape(-1, 6, 3)
                      for s, off in ((1.0, skin), (1.0, thick - UNDER_M), (1.0 / FILL, thick - UNDER_M), (1.0 / FILL, skin))], 1)
    caps = _capped(np, m)
    bodies = [(np.vstack([loop(whole, 0.0), loop(whole, skin)]), np.vstack([_shelled(np, np.arange(2 * m).reshape(1, 2, m)), caps, caps[:, ::-1] + m]), FRAME),
              (np.vstack([loop(whole, skin), loop(whole, thick), loop(window, thick), loop(window, skin)]),
               _shelled(np, np.arange(4 * m).reshape(1, 4, m), True), FRAME),
              (rings.reshape(-1, 3), _shelled(np, np.arange(24 * len(cy)).reshape(-1, 4, 6), True), BOARD)]
    corners, triangles, uv, inks = joined([(at, tris, np.zeros((len(at), 2)), np.full(len(at), ink)) for at, tris, ink in bodies])
    return corners + (0.0, -tall / 2.0, around), triangles, uv, inks


def parts():
    """The plates as parts of the robot's, a run's lowest first, and the shoulder blades, their frames a frame's own (`posed`)."""
    return [(row.name, '*', (), (0.0, 0.0, 0.0), 0.0, plate(row.tall, row.wide, row.round, row.taper)) for row in lapped.ROWS]


@functools.cache
def _compiled():
    """(`lapped.hung` in C, numpy's own till that is built, the array the segments are told in)."""
    from coaxial.model.blocks import numpy as np
    from tools.cores import bodied
    return bodied.on_args(lapped.hung, 'lapped_hung', (0,)), np.empty((len(lapped.BORNE), 3, 4))


def ahead():
    """The C of `hung` built and held now."""
    laid, stood = _compiled()
    stood[:] = guards.upright(lapped.BORNE)
    laid.wait(stood)


def hung(placed):
    """{name: (turn, spot)} of every plate and blade, the segments as `placed` {segment: (turn, spot)}."""
    laid, stood = _compiled()
    for own, seg in zip(stood, lapped.BORNE):
        own[:, :3], own[:, 3] = placed[seg]
    return {row.name: (frame[:, :3], frame[:, 3]) for row, frame in zip(lapped.ROWS, laid(stood).copy())}


def posed(parts_, placed, frames):
    """Fill the (turn, spot) of every plate and blade of `parts_` into `frames`, the segments as they are `placed`."""
    at = {part[0]: i for i, part in enumerate(parts_) if part[0].startswith(lapped.NAME)}
    for name, frame in (hung(placed) if at else {}).items():
        frames[at[name]] = frame
