"""The robot's map's boxes as its things: a tuple each, their arrays kept beside them.

    rows = things.things(registry.boxed(slots))     # (kind, centre, half, R, slot, clear, swell, (vx, vz)) each, in C
    things.things_twin(registry.boxed(slots))       # the same in Python alone, to the bit
    things.patched(rows, moved, told)               # the rows a look moved told anew, the others the same tuples
"""
import functools


@functools.lru_cache(maxsize=None)
def _in_c():
    """A map's boxes laid as things in C (`tools.cores.quick.looks`), None where its extension is not built here."""
    from tools.cores import quick
    return quick.looks()[1]


def things(boxed):
    """`things_twin` of `registry.boxed`'s parts, its tuples laid in C (quick_looks.c) where the parts are as `boxed`
    lays them - lists of their count, float64 arrays, a floor velocity a tuple of floats -, the twin's own where not:
    the same things, each number Python's float of the same bits. Laid by Python, the lodge's 70 boxes were 291 us of a
    look's 1247 in its process."""
    in_c = _in_c()
    rows = in_c(*boxed) if in_c is not None and len(boxed) in (7, 8) else None
    if rows is None:
        return things_twin(boxed)
    laid = Things(rows)
    laid.arrays = tuple(boxed[1:4])
    return laid


def things_twin(boxed):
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
