"""What the robot's clothes are cut and sewn with: its measures, flat panels of threads, seams.

    far = cloth_cut.support(points, height)               # how far out the robot stands each way at a height
    cloth_cut.girth(points, height)                       # and a tape round it there, m
    sheet = cloth_cut.Sewn()
    sheet.panel('front', numbers, flat, part)             # a grid of corners, each where it lies on the flat cloth
    cut = sheet.cut_out('jeans', held, 'pelvis')          # a `Cut`

    cut.corners, cut.triangles                            # the garment sewn, laid about the robot at rest, the pelvis at the origin
    cut.threads, cut.lengths                              # its warp and its weft, a pair of corners each, and how long each is cut
    cut.pieces, cut.parts, cut.levels                     # a triangle's panel, what it dresses, its corners' rows and columns there
    cut.pins, cut.on                                      # the corners held - a collar, a waistband - and the segment they ride
    cut.hoops                                             # [(corners, segment)]: the closed rows, each round a segment's bone

Woven cloth, no stretch: a thread is as long as on the flat panel, whatever the body under it, so what is over hangs in folds.
Two panels meet in shared corners. The robot's jeans are `cloth_jeans`, its tee `cloth_tee`; laid about the robot (`about`) a row
stands off the mechanism by what the panels are wider than it.
"""
import collections
import math
from typing import Any

#: A garment as cut: its name, its corners in the world (n, 3), its triangles, the panel and the part of the robot each is of, the
#: row and the column its corners stand in there (m, 3, 2), its threads and their lengths, the corners held, the segment they
#: ride, its rows that go round a segment's bone, and how far out from its hang the arm was, deg.
Cut = collections.namedtuple('Cut', 'name corners triangles pieces parts levels threads lengths pins on hoops spread')

#: From one corner of the cloth to the next, m; the ways a round of the mechanism is told in, from its left toward ahead.
PITCH_M, WAYS = 0.05, 72


def numpy():
    """NumPy, imported where a garment is cut."""
    from coaxial.model.blocks import numpy as np
    return np


def _ways():
    np = numpy()
    turn = np.arange(WAYS) * 2.0 * math.pi / WAYS
    return np.stack([np.cos(turn), np.sin(turn)], 1)


def support(points, height, middle=0.0, within=0.02):
    """(WAYS): how far out from the upright through x `middle` the hull of the `points` within `within` of `height` stands each way."""
    np = numpy()
    near = points[np.abs(points[:, 1] - height) < within]
    assert len(near), 'nothing of the robot at %.3f m' % height
    return ((near[:, [0, 2]] - (middle, 0.0)) @ _ways().T).max(axis=0)


def girth(points, height, middle=0.0):
    """How far round the `points` are at `height`, m: the length of a tape drawn about them."""
    return float(support(points, height, middle).mean() * 2.0 * math.pi)


def about(far, length, places, first, turn):
    """(len(places), 2): where the `places`, m along a round `length` long, stand when it is laid evenly about the mechanism that
    reaches `far` each way: `length` is a hull's girth and 2 pi times how far off it the round stands. Told from the way
    `first` (rad, from the left toward ahead) on, `turn` 1 that way or -1."""
    np = numpy()
    out = far + (length / (2.0 * math.pi) - far.mean())
    ways = _ways()
    slope = (np.roll(out, -1) - np.roll(out, 1)) * WAYS / (4.0 * math.pi)
    at = ways * out[:, None] + np.stack([-ways[:, 1], ways[:, 0]], 1) * slope[:, None]
    at = np.vstack([at, at[:1]])
    along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(at, axis=0).T))])
    start = np.interp(first % (2.0 * math.pi), np.arange(WAYS + 1) * 2.0 * math.pi / WAYS, along)
    place = (start + turn * np.asarray(places) * along[-1] / length) % along[-1]
    return np.stack([np.interp(place, along, at[:, k]) for k in (0, 1)], 1)


class Sewn:

    """Panels as they are sewn: corners in the world, a panel a grid of them, a seam the corners two panels share."""

    def __init__(self):
        self.corners: list[Any] = []
        self.threads: dict[tuple[int, int], list[float]] = {}
        self.triangles: list[Any] = []
        self.pieces: list[str] = []
        self.parts: list[str] = []
        self.levels: list[Any] = []
        self.hoops: list[Any] = []

    def corner(self, place):
        """The number of a corner laid at `place`."""
        self.corners.append(place)
        return len(self.corners) - 1

    def panel(self, piece, numbers, flat, part, out=1):
        """The panel `piece`: `numbers` (rows, columns) its corners, `flat` (rows, columns, 2) where each lies on the cloth, m;
        `part(row)` the segment the cells over a row dress. `out` -1 where its columns run the other way about the robot."""
        np = numpy()
        rows, columns = flat.shape[:2]
        for i, j in np.ndindex(rows, columns):
            for a, b in ((i + 1, j), (i, j + 1)):
                if a < rows and b < columns:
                    ends = tuple(sorted((numbers[i][j], numbers[a][b])))
                    self.threads.setdefault(ends, []).append(float(np.linalg.norm(flat[a, b] - flat[i, j])))
        for i, j in np.ndindex(rows - 1, columns - 1):
            cell = {'a': (i, j), 'b': (i, j + 1), 'c': (i + 1, j), 'd': (i + 1, j + 1)}
            for way in ('abc', 'bdc') if out > 0 else ('acb', 'bcd'):
                at = [cell[corner] for corner in way]
                triangle = tuple(numbers[r][c] for r, c in at)
                if len(set(triangle)) == 3:
                    self.triangles.append(triangle)
                    self.levels.append(at)
                    self.pieces.append(piece)
                    self.parts.append(part(i))

    def cut_out(self, name, pins, on, spread=0.0):
        """The `Cut`: a thread two panels share as long as the mean of what each is cut to; a corner a seam made another's left
        out."""
        np = numpy()
        triangles, threads = np.array(self.triangles), sorted(self.threads)
        used = np.unique(triangles)
        number = np.full(len(self.corners), -1, np.int32)
        number[used] = np.arange(len(used))
        return Cut(name, np.array(self.corners, float)[used], number[triangles], np.array(self.pieces), np.array(self.parts),
                   np.array(self.levels, float), number[np.array(threads)],
                   np.array([np.mean(self.threads[ends]) for ends in threads]), number[np.array(sorted(set(pins)))], on,
                   [(number[np.array(row)], seg) for row, seg in self.hoops], spread)
