"""What the robot's clothes are cut and sewn with: its measures, flat panels of threads, seams.

    far = cloth_cut.support(points, height)               # how far out the robot stands each way at a height
    cloth_cut.girth(points, height)                       # and a tape round it there, m
    sheet = cloth_cut.Sewn()
    sheet.panel('front', numbers, flat, part)             # a grid of corners, each where it lies on the flat cloth
    cut = sheet.cut_out('jeans', held, 'pelvis')          # a `Cut`

    cut.corners, cut.triangles                            # the garment sewn, laid about the robot at rest, the pelvis at the origin
    cut.threads, cut.lengths                              # its warp and its weft, a pair of corners each, and how long each is cut
    cut.slants, cut.slanted                               # what holds its cells across, and how long each is cut
    cut.panels                                            # its flat pieces (`Panel`)
    cut.pins, cut.on                                      # the corners held - a collar, a waistband - and the segment they ride
    cut.hoops                                             # [(corners, segment)]: the closed rows, each round a segment's bone

Woven cloth, no stretch: a thread is as long as on the flat panel, whatever the body under it, so what is over hangs in folds.
Two panels meet in shared corners. The robot's jeans are `cloth_jeans`, its tee `cloth_tee`; laid about the robot (`about`) a row
stands off the mechanism by what the panels are wider than it.
"""
import collections
import math
from typing import Any

#: A garment as cut: its name, its corners in the world (n, 3), its triangles, its `Panel`s, its threads and their lengths, the
#: slants its cells are held across by and theirs, the corners held, the segment they ride, its rows that go round a segment's
#: bone, and how far out from its hang the arm was, deg.
Cut = collections.namedtuple('Cut', 'name corners triangles panels threads lengths slants slanted pins on hoops spread')
#: A panel of it: which, its corners' numbers (rows, columns), where each lies on the flat cloth, m (rows, columns, 2), the part of
#: the robot the cells over each row dress, and 1 where its columns run from the right to the left as seen from outside, else -1.
Panel = collections.namedtuple('Panel', 'piece numbers flat parts out')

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


def tape(points, start, end, middle):
    """How long a tape is from `start` to `end`, drawn tight over the outside of `points` (n, 2) - a section of the robot -, on the side
    of the line between the two that `middle` is not on."""
    from scipy.spatial import ConvexHull
    np = numpy()
    ends = np.array([start, end], float)
    way = ends[1] - ends[0]
    side = way[0] * (points[:, 1] - start[1]) - way[1] * (points[:, 0] - start[0])
    inner = way[0] * (middle[1] - start[1]) - way[1] * (middle[0] - start[0])
    held = np.vstack([ends, points[side * inner < 0.0]])
    ring = held[ConvexHull(held).vertices]
    return float(np.linalg.norm(ring - np.roll(ring, 1, axis=0), axis=1).sum() - np.linalg.norm(way))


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
        self.slants: dict[tuple[int, int], list[float]] = {}
        self.triangles: list[Any] = []
        self.panels: list[Any] = []
        self.hoops: list[Any] = []

    def corner(self, place):
        """The number of a corner laid at `place`."""
        self.corners.append(place)
        return len(self.corners) - 1

    @staticmethod
    def _held(lines, ends, way):
        """The line between two corners' numbers, `ends`, told how long it is on a flat panel: `way` across it."""
        lines.setdefault((min(ends), max(ends)), []).append(math.hypot(*way))

    def panel(self, piece, numbers, flat, part, out=1, shaped: Any = None):
        """The panel `piece`: `numbers` (rows, columns) its corners, `flat` (rows, columns, 2) where each lies on the cloth, m;
        `part(row)` the segment the cells over a row dress. `out` -1 where its columns run the other way about the robot. Woven cloth is cut flat, and its threads
        are as long as there; one knitted to its shape never was: `shaped` (rows, columns, 3) is that shape, and its threads are as long as on it."""
        np, long = numpy(), flat if shaped is None else shaped
        rows, columns = flat.shape[:2]
        for i, j in np.ndindex(rows, columns):
            for a, b in ((i + 1, j), (i, j + 1)):
                if a < rows and b < columns:
                    self._held(self.threads, (numbers[i][j], numbers[a][b]), long[a, b] - long[i, j])
        for i, j in np.ndindex(rows - 1, columns - 1):
            a, b, c, d = (i, j), (i, j + 1), (i + 1, j), (i + 1, j + 1)
            # Held across one way in every other cell, so a left panel's cloth is its right's mirrored.
            one, other, ways = (a, d, ((a, b, d), (a, d, c))) if (i + j) % 2 else (b, c, ((a, b, c), (b, d, c)))
            self._held(self.slants, (numbers[one[0]][one[1]], numbers[other[0]][other[1]]), long[one] - long[other])
            self.triangles += [[numbers[row][column] for row, column in way[::out]] for way in ways]
        self.panels.append(Panel(piece, np.array(numbers), np.array(flat), [part(row) for row in range(rows - 1)], out))

    def cut_out(self, name, pins, on, spread=0.0):
        """The `Cut`: a thread two panels share as long as the mean of what each is cut to; a corner a seam made another's left
        out."""
        np = numpy()
        triangles = np.array(self.triangles)
        used = np.unique(triangles)
        number = np.full(len(self.corners), -1, np.int32)
        number[used] = np.arange(len(used))
        lines = [(np.array(sorted(held)), np.array([np.mean(held[ends]) for ends in sorted(held)])) for held in (self.threads, self.slants)]
        return Cut(name, np.array(self.corners, float)[used], number[triangles],
                   [panel._replace(numbers=number[panel.numbers]) for panel in self.panels],
                   number[lines[0][0]], lines[0][1], number[lines[1][0]], lines[1][1], number[np.array(sorted(set(pins)))], on,
                   [(number[np.array(row)], seg) for row, seg in self.hoops], spread)
