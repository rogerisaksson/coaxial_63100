"""A print worn down by its stress: what bears least goes till the rest bears just what is asked.

    got = worn_out.down(c, 1.15, log)       # {'gone': (across, deep) bool, 'margin', 'grams', 'first': (margin, grams) before}

`topo.optimise` finds the stiffest shape a share of the room can make, and a print's peaks are no matter to stiffness: shaped so to 45 % of what was
free the thigh's arm went from 480 g to 311 and from a margin of x1.34 to x0.46. Here each round's own stress says what goes: every column up the
bed by the worst that any load does to any voxel of it, the least first, a round's worth at a time. A round that leaves some spot bearing too much
is taken back there, and that spot is let be. What stands is laid by the same rules as it is drawn (`windows_found.cleared`), so the shape read
is one that prints. A print that bears less than `aim` whole is not let bear less than WEAKER of what it did.
"""
from typing import Any

from tools.render import knee_topo as kt, topo

#: How much of what is free goes in a round, a share; the most rounds; the least share of its own margin a print is worn to that never bore what is
#: asked; how far round a spot that bore too much nothing more goes, and how far round it what went last comes back, mm.
WORN, ROUNDS, WEAKER, HELD_MM, ROUND_MM = 0.05, 60, 0.96, 6.0, 16.0
#: How far a column's stress is spread over those beside it, mm; how near each load is solved, a share of it: the reading is made on the solid.
SPREAD_MM, NEAR = 3.0, 1e-3


def _spread(score, room, h):
    """A plane's `score` spread over SPREAD_MM of its `room`."""
    import numpy as np
    from scipy import ndimage
    blur = lambda field: ndimage.gaussian_filter(field, SPREAD_MM / h)
    return np.where(room, blur(np.where(room, score, 0.0)) / np.maximum(blur(room.astype(float)), 1e-9), 0.0)


def _left(score, mine, volume, most):
    """What of the plane's columns `mine` goes for `most` of their `volume` to stand: those of the least `score`."""
    import numpy as np
    order = np.argsort(-score[mine], kind='stable')
    stands = np.cumsum(volume[mine][order]) <= most
    gone = np.zeros(mine.shape, bool)
    spots = np.argwhere(mine)[order[~stands]]
    gone[tuple(spots.T)] = True
    return gone


def reader(c):
    """What reads the case `c` with some of its columns gone (across, deep): (its margin, the column where it is least, each column's worst)."""
    import numpy as np
    from tools.render import case_read
    got, h = case_read.opened(c), c['h']
    plane, room = (got.cells[:, 0], got.cells[:, 2]), c['room'].any(axis=1)

    def read(gone):
        stands = got.part & ~gone[plane][:, None]
        share = case_read.borne(got, case_read.kept(got, stands, topo.VOID), stands, NEAR)
        worst, column = int(np.argmax(np.where(got.seen, share, 0.0))), np.zeros(room.shape)
        np.maximum.at(column, plane, share)
        return 1.0 / float(share[worst]), (int(plane[0][worst]), int(plane[1][worst])), _spread(column, room & ~gone, h)
    return read


def volumes(c):
    """(across, deep): how much of each column of the case `c` is print, voxels."""
    return (c['part'].mean(axis=3) if 'part' in c else c['room'].astype(float)).sum(axis=1)


def near(spot, reach, shape, h):
    """The columns of a plane `shape` within `reach` mm of the column `spot`, `h` mm a side."""
    import numpy as np
    across, deep = np.indices(shape)
    return np.hypot(across - spot[0], deep - spot[1]) * h <= reach


def _back(new, score, spot, h):
    """What of a round's `new` columns stays after all where it left the column `spot` bearing too much: those by it, or where it bears more from
    afar the half that bore the most."""
    import numpy as np
    beside = new & near(spot, ROUND_MM, new.shape, h)
    return beside if beside.any() else new & (score >= np.median(score[new]))


def down(c, aim, log=None) -> dict[str, Any]:
    """The case `c` worn down to `aim` times its loads."""
    import numpy as np
    from tools.render import windows_found
    read, h, room, volume = reader(c), c['h'], c['room'].any(axis=1), volumes(c)
    firm, gram = c['kept'].any(axis=1), h ** 3 * 1e-9 * kt.DENSITY * 1e3
    ours = float(volume[room & ~firm].sum())
    gone, share = np.zeros(room.shape, bool), 1.0
    first, _spot, score = read(gone)
    margin, most, whole = first, first, float(volume.sum()) * gram
    for step in range(ROUNDS):
        share = max(share - WORN, 0.0)
        mine = room & ~firm & ~gone
        stands = max(share * ours - float(volume[firm & room & ~c['kept'].any(axis=1)].sum()), 0.0)
        next_ = gone | (windows_found.cleared(gone | _left(score, mine, volume, stands), firm, room, h) & room)
        same = bool((next_ == gone).all())
        if not mine.any() or (same and share == 0.0):
            break
        if same:                                         # no window fits in so little yet
            continue
        got, spot, now = read(next_)
        goal = min(aim, WEAKER * most)                   # a corner that went took its peak with it: what is won so is not spent below `aim`
        if log:
            log('  round %2d: %.0f g, x%.2f%s' % (step, float(volume[~next_].sum()) * gram, got, '' if got >= goal else ', taken back'))
        if got >= goal:
            gone, margin, most, score = next_, got, max(most, got), 0.5 * (now + score)
            continue
        firm = firm | _back(next_ & ~gone, score, spot, h) | (room & ~gone & near(spot, HELD_MM, room.shape, h))
        share = min(share + WORN, 1.0)
    return {'gone': gone, 'margin': margin, 'grams': float(volume[~gone].sum()) * gram, 'first': (first, whole)}
