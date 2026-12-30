"""What room things afford the robot (affordance_funnel_calculus.lisp): a seat, a bed, a chair's back.

    affordance.sits(box, things)     # a seat: its top in the text's window, SEAT_M2 of it clear above
    affordance.lies(box, things)     # a bed: its top under the text's, its long side BED_M or more, clear above
    affordance.backed(box, things)   # a chair: a back of its kind on its edge, no longer, reaching the robot's lumbar

A thing is a box (kind, centre, half sizes, turn, its slot, clear) as the robot's registry holds them
(`machine.eyes.registry`), its eyes' or the stand-in's alike - `clear` whether the space over its top
is seen clear: a seat or a bed is such a surface, a structure's top unknown is neither; the windows are the
text's `evaluate-situational-affordances` kernels on its SDF slabs (`configure-foliated-sdf-bands`), the
robot's lumbar's height over a seat its figure's.
"""
import functools
import itertools
import math
import operator
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.body import figure
from machine.texts import kernel

_KERNELS = {k['affordance']: k for k in kernel.node('evaluate-situational-affordances', 'affordances')['morphological-kernels']}
_SLABS = [s.args['z-window-mm'] for s in kernel.node('configure-foliated-sdf-bands', 'sdf-bands')['slabs']]
#: A seat's top over the floor, m, and the least of it clear above, m^2; a bed's top at most and its long
#: side at least, m; over a seat the mid-pelvic and high-thoracic slabs clear, over a bed the high one, m.
SEAT_M = tuple(1e-3 * z for z in _KERNELS[':sit-on-fixture']['elevation-window-z-mm'])
SEAT_M2 = 1e-6 * _KERNELS[':sit-on-fixture']['min-polygon-area-mm2']
BED_M_WIN = tuple(1e-3 * z for z in _KERNELS[':lie-supine-on-fixture']['elevation-window-z-mm'])
BED_TOP_M = BED_M_WIN[1]
BED_M = 1e-3 * _KERNELS[':lie-supine-on-fixture']['min-major-axis-length-mm']
BED_M2 = BED_M * 2.0 * figure.ASIDE
SEAT_CLEAR, BED_CLEAR = (1e-3 * _SLABS[1][0], 1e-3 * _SLABS[2][1]), (0.0, 1e-3 * _SLABS[2][1])
#: The robot's lumbar's height over its seat, sat upright, m: the torso's first dorsal point
#: (`figure.BODY`, the observer's `dorsal-supine-continuum`) over its ischial capsules' underside - a
#: seat's back reaching it is a backrest; a stair's riser under it is none.
LUMBAR_M = (next(seg for seg in figure.SEGMENTS if seg[0] == 'torso')[3][1]
            + next(c for c in figure.BODY if c[0] == 'torso')[2][1] - (figure.SEAT_Y - figure.SEAT_R))
#: A rectangle's half extents along any axes reach its circle's radius at most: the rectangle round it on them, so
#: much of that radius its own circle's.
ROOT2 = math.sqrt(2.0)
#: A footprint's four corners by the signs of its half sizes along its two axes.
CORNERS = np.array([[sx, sz] for sx in (-1, 1) for sz in (-1, 1)])


class Boxes(list):

    """Boxes with their centres, half sizes and turns (n, 3), (n, 3), (n, 3, 3) as arrays beside them (`arrays`,
    `things.Things`' rows of them): `clear` reads every one over a box at once."""

    arrays: tuple


def top(box):
    """A box's top over the floor, m."""
    return float(box[1][1]) + float(box[2][1])


def bottom(box):
    return float(box[1][1]) - float(box[2][1])


def surface(box):
    """Whether the space over a box's top is seen clear: its word where it has one, a plain box's yes."""
    return len(box) < 6 or float(box[5]) > 0.0


#: Each box's footprint kept by the box itself while it is one (`footprint`), PRINTS of them at most.
_PRINTS: dict = {}
PRINTS = 512


def _frozen(box):
    """Whether a box is tuples of numbers all through - its centre, half sizes and turn never written in place."""
    return (type(box) is tuple and type(box[1]) is tuple and type(box[2]) is tuple and type(box[3]) is tuple
            and all(type(r) is not list and not isinstance(r, np.ndarray) for r in box[3]))


def footprint(box):
    """(its centre (2,), its floor axes (2, 2) a row each, its half sizes along them (2,)) of a box, read only: a
    box of tuples alone (`_frozen`) the same object pass to pass, its footprint laid once - sat or lain, the robot's
    errand asked a footprint 5.4 times a pass at 5.1 us each."""
    kept = _PRINTS.get(id(box))
    if kept is not None and kept[0] is box:
        return kept[1]
    c, h, R = box[1], box[2], np.asarray(box[3], float).reshape(3, 3)
    got = (np.array([c[0], c[2]], float), np.array([[R[0][0], R[2][0]], [R[0][2], R[2][2]]]),
           np.array([h[0], h[2]], float))
    for a in got:
        a.flags.writeable = False
    if not _frozen(box):
        return got
    if len(_PRINTS) >= PRINTS:
        _PRINTS.clear()
    _PRINTS[id(box)] = (box, got)
    return got


def distance(box, at):
    """m from `at` (x, z) to a box's footprint, 0 within it."""
    c, axes, h = footprint(box)
    return float(libm.hypot(*np.maximum(np.abs(blas.mm(axes, np.asarray(at, float) - c)) - h, 0.0)))


def support(box, heading):
    """The half extent of a box's footprint along `heading` (rad, (sin, cos) along x, z): its edge's
    distance from its centre that way."""
    _c, axes, h = footprint(box)
    return float(blas.mm(np.abs(blas.mm(axes, np.array([libm.sin(heading), libm.cos(heading)]))), h))


def within(box, other, fb=None):
    """`other`'s footprint in `box`'s floor frame - `box`'s `fb` where told (`footprint`) -: (its reach either way
    along each of box's axes (2, 2))."""
    c, axes, _h = fb or footprint(box)
    oc, oaxes, oh = footprint(other)
    corners = oc + blas.mm(CORNERS * oh, oaxes)
    local = blas.mm(corners - c, axes.T)
    return np.column_stack([local.min(axis=0), local.max(axis=0)])


def covered(box, other, fb=None):
    """The area of `box`'s footprint under `other`'s, m^2 (`other`'s as the rectangle round it in `box`'s
    frame) - `box`'s footprint `fb` where told: `clear` lays it once for all, three a pair were the same."""
    fb = fb or footprint(box)
    h = fb[2]
    reach = within(box, other, fb)
    sides = np.minimum(reach[:, 1], h) - np.maximum(reach[:, 0], -h)
    return float(np.prod(np.maximum(sides, 0.0)))


def clear(box, things, slab):
    """The area of `box`'s top clear of `things` whose bottoms lie in `slab` (lo, hi) over it, m^2: one whose
    footprint's circle misses `box`'s covers none of it - `covered` reads the rectangle round it in `box`'s frame,
    within ROOT2 of its circle -, 0.0 its sum's same bits unread: 87 of 108 over the robot's lodge's beds, their every
    thing's `covered` 5.1 ms a look as a thing moved renews them (`furniture_boxes.afforded_boxes`), its seats' 10.2 ms.
    Boxes with their arrays (`Boxes`) all at once (`covers`), the same bits: a bed awake under the robot's renewed it
    each look, 14 % of the robot's lying."""
    fb = footprint(box)
    c, _axes, h = fb
    lo, hi, reach = top(box) + slab[0], top(box) + slab[1], math.hypot(h[0], h[1])
    if getattr(things, 'arrays', None) is None:
        over = [t for t in things if t is not box and lo <= bottom(t) <= hi and math.hypot(
            float(t[1][0]) - c[0], float(t[1][2]) - c[1]) <= reach + ROOT2 * math.hypot(t[2][0], t[2][2]) + 1e-9]
        return float(4.0 * h[0] * h[1]) - sum(covered(box, t, fb) for t in over)
    core = cored()
    if core is not None:
        other = np.fromiter(map(operator.is_not, things, itertools.repeat(box)), bool, len(things))
        return core.clear(things.arrays, other, fb, lo, hi, reach, ROOT2)
    return float(4.0 * h[0] * h[1]) - sum(covers(box, things, fb, (lo, hi), reach).tolist())


@functools.cache
def cored():
    """A look's telling in C (`tools.cores.afford`: `clear` on its arrays, `furniture_boxes._near`), None where no host
    compiler builds it - `covers` and `furniture_boxes.near_twin` then, the same bits: a bed creeping under the robot
    re-told each look in numpy, the robot's lying's 6-7 %."""
    from tools.cores.build import find_cc
    if find_cc() is None:
        return None
    from tools.cores import afford
    return afford


def ensure():
    """A look's core (`cored`) found and loaded now, as the robot is laid (`bank.ENSURED`), not in the pass of
    the robot's first look at a thing."""
    return cored()


def covers(box, things, fb, slab, reach):
    """(k,) `covered` of `box`'s footprint `fb` (its circle's radius `reach`) under each of `things` (`Boxes`) whose
    bottoms lie in `slab` (lo, hi) and whose circles meet its, in their order, at once: each one's corners by its axes
    and their reach along `box`'s the same products as `within`'s, a thing at a time (numpy's stacked matmul), its
    circle's test numpy's - one it misses covers none, 0.0 its sum's bits either way."""
    centre, half, R = things.arrays
    c, axes, h = fb
    bottoms = centre[:, 1] - half[:, 1]
    near = (libm.hypot(centre[:, 0] - c[0], centre[:, 2] - c[1])
            <= reach + ROOT2 * libm.hypot(half[:, 0], half[:, 2]) + 1e-9)
    others = np.fromiter((t is not box for t in things), bool, len(things))
    k = np.flatnonzero((bottoms >= slab[0]) & (bottoms <= slab[1]) & near & others)
    oaxes = np.ascontiguousarray(R[k][:, ::2, ::2].transpose(0, 2, 1))
    local = blas.mm(centre[k][:, None, ::2] + blas.mm(CORNERS * half[k][:, None, ::2], oaxes) - c, axes.T)
    side = np.maximum(np.minimum(local.max(axis=1), h) - np.maximum(local.min(axis=1), -h), 0.0)
    return side[:, 0] * side[:, 1]


def sits(box, things):
    """Whether `box` seats the robot among `things`: its top in SEAT_M, SEAT_M2 of it clear above."""
    return surface(box) and SEAT_M[0] <= top(box) <= SEAT_M[1] and clear(box, things, SEAT_CLEAR) >= SEAT_M2


def lies(box, things):
    """Whether `box` beds the robot among `things`: its top in BED_M_WIN, its long side BED_M or more, its width
    the robot's shoulders' (`figure.ASIDE`) or more, BED_M2 of it clear above - its footprint laid past its
    top's window alone, which most of the robot's things are not in."""
    if not (surface(box) and BED_M_WIN[0] <= top(box) <= BED_TOP_M):
        return False
    h = footprint(box)[2]
    return 2.0 * float(h.max()) >= BED_M and float(h.min()) >= figure.ASIDE and clear(box, things, BED_CLEAR) >= BED_M2


def _stands(box, things):
    """[(how far off its edge, the piece, its reach in the seat's frame (`within`))] of each piece of `things` that stands
    as seat `box`'s back (`back_of`)."""
    from machine.eyes.voxels import CELL_M
    _c, _axes, h = footprint(box)
    lumbar, out = top(box) + LUMBAR_M, []
    for t in things:
        if t is box or t[0] != box[0] or not (top(t) >= lumbar and bottom(t) <= top(box) + CELL_M + 1e-9):
            continue
        reach = within(box, t)
        gap = math.hypot(*(np.maximum(reach[:, 0] - h, 0.0) + np.maximum(-h - reach[:, 1], 0.0)))
        if gap <= CELL_M + 1e-9:
            out.append((gap, t, reach))
    return out


def back_of(box, things):
    """The back of a seat `box` among `things`: one of its kind reaching LUMBAR_M over the seat's top, its
    bottom no more than a cell (`voxels.CELL_M`) over that top - held within a cell of it, a chair painted
    whole had none: its back and rear legs one structure off the floor -, at its edge within a cell of its
    footprint: the text's backrest, the slab over its edge occupied (`:verify-high-thoracic-slab-occupancy`), its
    length none of it - a chair's back is one structure with its rear legs, 0.80 m on a 0.50 m seat, a low chair's
    with the wall it stands against, 1.02 m -; of such the nearest its edge, what stands at it - the loft's block a
    cell off the chair's seat was one too; none: None."""
    stood = _stands(box, things)
    return min(stood, key=lambda s: s[0])[1] if stood else None


def backed(box, things):
    """Whether a seat `box` has a back among `things` (`back_of`)."""
    return back_of(box, things) is not None


def door(box, _things):
    """Whether `box` is a door: its kind's."""
    return box[0] == 'door'


def _held(spans, half):
    """The share of a side reaching `half` either way of its middle that the `spans` along it ((from, to), ..) cover."""
    held, end = 0.0, -half
    for lo, hi in sorted(spans):
        held += max(min(hi, half) - max(lo, end), 0.0)
        end = max(end, min(hi, half))
    return held / max(2.0 * half, 1e-9)


def faced(box, things):
    """The heading a seat `box` faces among `things`, rad (`se2`'s, (sin, cos) along x, z): the outward normal of its
    side across from its back - the side the slab over which its back's pieces (`_stands`) hold the most of between
    them, the text's `:verify-high-thoracic-slab-occupancy`: a look tells a back in as many pieces as it shows, and the
    one nearest the edge, half a back at a corner, turned a chair a quarter round by a hundredth of its half side; None
    without a back."""
    from machine.eyes.voxels import CELL_M
    reaches = [reach.tolist() for _gap, _t, reach in _stands(box, things)]
    if not reaches:
        return None
    _c, axes, h = footprint(box)
    (first, second), (out, wide) = axes, h.tolist()
    held = [(_held([along for (lo, hi), along in pieces if (hi if s > 0.0 else -lo) >= edge - CELL_M], half), s, axis)
            for axis, edge, half, pieces in ((first, out, wide, reaches), (second, wide, out, [(z, x) for x, z in reaches]))
            for s in (1.0, -1.0)]
    _most, s, axis = max(held, key=lambda side: side[0])
    return libm.arctan2(-s * float(axis[0]), -s * float(axis[1]))


def faces(box, _things):
    """The headings of a box's four sides' outward normals, rad: its footprint's axes either way."""
    _c, axes, _h = footprint(box)
    return tuple(libm.arctan2(s * float(a[0]), s * float(a[1])) for a in axes for s in (1.0, -1.0))


def fronts(box, things):
    """The headings a seat `box` is sat on from, rad: the one it faces (`faced`), any side without a back."""
    f = faced(box, things)
    return faces(box, things) if f is None else (f,)


def sides(box, _things):
    """The headings of a box's long sides' outward normals, rad: a bed's sat on, a door's walked through."""
    _c, axes, h = footprint(box)
    a = axes[int(np.argmin(h))]
    return (libm.arctan2(float(a[0]), float(a[1])), libm.arctan2(-float(a[0]), -float(a[1])))


def ends(box, _things):
    """The headings of a box's short sides' outward normals, rad: a bed's ends, sat on to lie along it."""
    _c, axes, h = footprint(box)
    a = axes[int(np.argmax(h))]
    return (libm.arctan2(float(a[0]), float(a[1])), libm.arctan2(-float(a[0]), -float(a[1])))