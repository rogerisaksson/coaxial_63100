"""The robot's map's boxes as its things: a tuple each, their arrays kept beside them.

    rows = things.things(registry.boxed(slots))     # (kind, centre, half, R, slot, clear, swell, (vx, vz)) each
    things.patched(rows, moved, told)               # the rows a look moved told anew, the others the same tuples
    things.keyed(rows)                              # what they afford hangs on this alone
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np


def things(boxed):
    """`registry.boxed`'s parts as the robot's things (`Things`): a tuple each, its arrays kept beside them; with no floor
    velocities in them, none in the things."""
    kinds, centre, half, R, taken, clear, swell, *vel = boxed
    rows = zip(kinds, _tuples(centre), _tuples(half), _tuples(R), taken, clear, swell,
               *((tuple(map(float, v)) for v in vels) for vels in vel))
    laid = Things(rows)
    laid.arrays = (centre, half, R)
    return laid


def patched(things, rows, told):
    """`things` (`things`' laid) with rows `rows` `told` anew - their centres, half sizes, turns, clears, swells and
    optional floor velocities -, their kinds and slots as they were: `things(boxed)` of the whole look to the bit."""
    centre, half, R, clear, swell, *vel = told
    c, h, r = (a.copy() for a in things.arrays)
    c[rows], h[rows], r[rows] = centre, half, R
    laid = Things(things)
    for k, cr, hr, rr, cl, sw, *vr in zip(rows, _tuples(centre), _tuples(half), _tuples(R), clear, swell, *vel):
        laid[k] = (laid[k][0], cr, hr, rr, laid[k][4], cl, sw, *(tuple(map(float, v)) for v in vr))
    laid.arrays = (c, h, r)
    return laid


def keyed(things):
    """`things`' key for what they afford (`sprung.named`): each one's kind, slot, centre and its half sizes across
    the floor to the centimetre - a registry's (`Things`) off its arrays at once, numpy's rounding either way."""
    if getattr(things, 'arrays', None) is None:
        return tuple((t[0], t[4], round(t[1][0], 2), round(t[1][1], 2), round(t[1][2], 2), round(t[2][0], 2),
                      round(t[2][2], 2)) for t in things)
    centre, half, _R = things.arrays
    rounded = np.round(np.concatenate([centre, half[:, [0, 2]]], axis=1), 2).tolist()
    return tuple((t[0], t[4], *r) for t, r in zip(things, rounded))


class Things(list):

    """`registry.boxes`'s things, their centres, half sizes and rotations kept as arrays beside them (`schema.room`); a
    plain list pickled - the robot's page is sent the things, not the arrays: their numbers Python's floats, the same
    values, its state's pickle 1.35 -> 0.21 ms."""

    #: (centres, half sizes, rotations) as `things` laid them.
    arrays: tuple

    def __reduce__(self):
        return list, (list(self),)


def _tuples(a):
    """`a`'s rows as nested tuples of native Python floats, avoiding numpy scalar pickle overhead."""
    return map(tuple, a.tolist()) if a.ndim == 2 else (tuple(map(tuple, r)) for r in a.tolist())
