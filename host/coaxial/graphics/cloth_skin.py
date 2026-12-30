"""A garment's skins: a panel's each, a crease where two are sewn together, laid in folds.

    skins = cloth_skin.Skins(cut)                       # a `cloth_cut.Cut`
    at, facing, out = skins.laid(corners)               # the skins' corners of the sheet's (n, 3), the way each faces, the way out
    which, share, up = skins.on_flat(k, places)          # places on the flat panel `k` told by four of them each

MuJoCo steps a corner each 50 mm, and one skin over the whole sheet drew a trouser's leg as a pipe. So a panel has its own, and
where two meet the cloth turns as sharply as they do. A skin runs through the sheet's corners (`_curve`); along a seam both
panels' run the one curve, broken where a third panel comes in or the seam ends (`_breaks`). Cloth is drawn a few mm out of its skin,
and along a seam all that meet there go out one way (`_meeting`): each along its own, a seam stood open as wide as it was sharp.

Cloth of 50 mm shows no fold narrower than 100. What a cell is pressed together along a way is there all the same: woven cloth
does not shrink, so it lies in folds across that way, as deep as the length that is over asks for (`raster_cloth.folded`).
Where the folds run is the cloth's own (`_folds`): they come and go with the press and do not wander over it.
"""
import collections
import math

from coaxial.graphics.cloth_cut import numpy
from tools.cores import raster_cloth

#: A cell of a panel is drawn in so many parts each way: at four a fold lay in steps. A glove's cells are a fifth as wide.
EACH = {'tee': 6, 'jeans': 6, 'glove': 3}
#: From fold to fold, m: a tee's jersey, denim, a glove's knit; how much of a way's length's square is pressed together with no fold to
#: see, and the most a fold is made of: what is pressed past that lies over itself, and the sheet's own corners tell it. A glove's
#: knit gives where it is pressed, and lies in no fold.
FOLD_M, PRESS = {'tee': 0.066, 'jeans': 0.076, 'glove': 0.012}, {'tee': (0.030, 0.100), 'jeans': (0.040, 0.140), 'glove': (2.0, 3.0)}
#: The ways cloth is told to be pressed along, deg from across a panel: a fold runs across the one it is pressed most, and with half as
#: many two as good drew a chequer. A fold's second wave, a share of its first, and its phase.
WAYS_DEG, SHARPER, LATER = tuple(22.5 * k for k in range(8)), 0.15, 0.6
#: How the folds' lines wander, waves of (how far, rad; its length each way, m; its phase), and how a fold's depth does along it.
WANDER, DEPTH = ((1.7, 0.31, 0.23, 0.4), (1.1, -0.17, 0.26, 2.1), (0.6, 0.11, -0.13, 4.0)), (0.27, -0.21, 1.3)
#: A fold's least depth along its line, a share of its most; and how far in from a seam or a hem, which holds the cloth flat, it is
#: whole, m.
SHALLOW, WHOLE_M = 0.35, {'tee': 0.035, 'jeans': 0.035, 'glove': 0.007}

#: Catmull and Rom's cubic: of the corners a point lies between, the one before them and the one after, each one's share as told by
#: how far on it lies, 1, t, t squared and t cubed, twice over.
CUBIC = ((0.0, -1.0, 2.0, -1.0), (2.0, 0.0, -5.0, 3.0), (0.0, 1.0, 4.0, -3.0), (0.0, 0.0, -1.0, 1.0))

#: A panel's skin: its first corner's number, where its corners lie on the flat cloth (rows, columns, 2), and how many cells up and
#: across its lines are.
Skin = collections.namedtuple('Skin', 'first flat up across')


def _curve(count, at):
    """The shares (len(at), count + 1) of the corners of a line of `count` cells in its points `at`, cells from the first: a smooth
    curve through them, straight on at its ends."""
    np = numpy()
    cell = np.minimum(at.astype(int), count - 1)
    t = at - cell
    shares = 0.5 * np.stack([np.ones(len(t)), t, t * t, t * t * t], 1) @ np.array(CUBIC).T
    out = np.zeros((len(at), count + 3))
    for k in range(4):
        out[np.arange(len(at)), cell + k] += shares[:, k]
    # One corner more past each end, as far out as the second is in.
    for past, end, second in ((0, 1, 2), (-1, -2, -3)):
        out[:, end] += 2.0 * out[:, past]
        out[:, second] -= out[:, past]
    return out[:, 1:-1]


def _around(count, at):
    """`_curve` round a tube slit open, its last corner its first: as smooth over the slit as elsewhere."""
    np = numpy()
    laid, out = _curve(3 * count, at + count), np.zeros((len(at), count + 1))
    for corner in range(3 * count + 1):
        out[:, corner % count] += laid[:, corner]
    return out


def _broken(count, at, breaks):
    """`_curve` in pieces, each from one of the `breaks` to the next."""
    np = numpy()
    out = np.zeros((len(at), count + 1))
    for first, last in zip([0, *breaks], [*breaks, count]):
        own = np.flatnonzero((at >= first) & (at <= last))
        out[own, first:last + 1] = _curve(last - first, at[own] - first)
    return out


def _rims(numbers):
    """The corners' numbers along each side of a panel: its first row, its last, its first column, its last."""
    return numbers[0], numbers[-1], numbers[:, 0], numbers[:, -1]


def _breaks(line, owners):
    """Where along the `line` of corners its cloth is sewn to another panel than before: `owners` {(corner, corner): the panels}."""
    sewn = [owners[min(ends), max(ends)] for ends in zip(line.tolist(), line[1:].tolist())]
    return [k for k in range(1, len(sewn)) if sewn[k] != sewn[k - 1]]


def _meeting(cut, panels, parts):
    """The sparse rows (`_rows`) that give each corner of the skins `panels` the mean of all that lie where it does: those of the
    panels sewn there, a cell in so many `parts` each way."""
    np = numpy()
    there = collections.defaultdict(set)
    for panel, skin in zip(cut.panels, panels):
        own = skin.first + np.arange(skin.flat.shape[0] * skin.flat.shape[1]).reshape(skin.flat.shape[:2])
        for line, along in zip(_rims(panel.numbers), _rims(own)):
            for k, (a, b) in enumerate(zip(line.tolist(), line[1:].tolist())):
                cell = along[k * parts:(k + 1) * parts + 1].tolist()
                there[a].add(cell[0])
                there[b].add(cell[-1])
                for part, corner in enumerate(cell[1:-1] if a < b else cell[-2:0:-1]):
                    there[min(a, b), max(a, b), part].add(corner)
    count = panels[-1].first + panels[-1].flat.shape[0] * panels[-1].flat.shape[1]
    meet = [[corner] for corner in range(count)]
    for corners in there.values():
        for corner in corners:
            meet[corner] = sorted(corners)
    many = np.array([len(corners) for corners in meet])
    return np.cumsum([0, *many]).astype(np.int32), np.concatenate(meet).astype(np.int32), np.repeat(1.0 / many, many)


def _shares(panel, up, across, owners):
    """(len(up) * len(across), corners of the `panel`): each corner of its skin a sum of the panel's, rows first."""
    np = numpy()
    rows, columns = (n - 1 for n in panel.numbers.shape)
    closed = (panel.numbers[:, 0] == panel.numbers[:, -1]).all()
    out = np.einsum('ia,jb->ijab', _curve(rows, up), _around(columns, across) if closed else _curve(columns, across))
    for side, line in enumerate(_rims(panel.numbers)):
        along, count = ((across, columns) if side < 2 else (up, rows))
        last, shares = -(side % 2), _broken(count, along, _breaks(line, owners))
        if side < 2:
            out[last], out[last, :, last] = 0.0, shares
        else:
            out[:, last], out[:, last, :, last] = 0.0, shares
    return out.reshape(len(up) * len(across), -1)


def _between(count, at):
    """The shares (len(at), count) of `count` cells' middles in the points `at`: straight from one to the next, the same past the
    outer two."""
    np = numpy()
    return np.stack([np.interp(at, np.arange(count) + 0.5, own) for own in np.eye(count)], 1)


def _rows(shares, names):
    """The dense `shares` (n, k) of the rows `names` (k), as the C takes them: where each begins in the next and the last ends, the
    rows it takes, how much of each."""
    from scipy import sparse
    np = numpy()
    at, own = np.nonzero(np.abs(shares) > 1e-9)
    kept = sparse.csr_matrix((shares[at, own], (at, names[own])), shape=(len(shares), int(names.max()) + 1))
    kept.sum_duplicates()
    return kept.indptr.astype(np.int32), kept.indices.astype(np.int32), kept.data.astype(float)


def _joined(parts):
    """The sparse rows of `parts` (`_rows`), one after the other."""
    np = numpy()
    ends = np.cumsum([0] + [len(which) for _starts, which, _share in parts])
    starts = [part[0][:-1] + end for part, end in zip(parts, ends)] + [ends[-1:]]
    return np.concatenate(starts).astype(np.int32), np.concatenate([part[1] for part in parts]), np.concatenate([part[2] for part in parts])


def _cells(panel):
    """(cells (n, 4), flats (n, 4)): the corners of each of a panel's cells, and the inverse of the two ways of it on the flat
    cloth, up and across."""
    np = numpy()
    corners, flat = (np.stack([each[:-1, :-1], each[:-1, 1:], each[1:, :-1], each[1:, 1:]], 2) for each in (panel.numbers, panel.flat))
    a, b, c, d = (flat[:, :, k] for k in range(4))
    ways = np.stack([0.5 * ((c - a) + (d - b)), 0.5 * ((b - a) + (d - c))], 2)
    # A way on the flat cloth is so much of the cell's own two; their images' sum is the way's.
    return corners.reshape(-1, 4), np.linalg.inv(ways).transpose(0, 1, 3, 2).reshape(-1, 4)


def _folds(name, flat, inside):
    """(how a way's length's square is told of a strain (ways, 3), each corner's place in each way's folds (n, ways)): `flat` where
    the corners lie on the cloth, m (n, 2), `inside` how far in from its nearest seam or hem each does, m."""
    np = numpy()
    ways = np.array([(math.cos(math.radians(deg)), math.sin(math.radians(deg))) for deg in WAYS_DEG])
    wander = np.sum([far * np.sin(2.0 * math.pi * (flat[:, 0] / x + flat[:, 1] / y) + phase) for far, x, y, phase in WANDER], axis=0)
    x, y, phase = DEPTH
    depth = SHALLOW + (1.0 - SHALLOW) * np.cos(math.pi * (flat[:, 0] / x + flat[:, 1] / y) + phase) ** 2
    depth *= np.clip(inside / WHOLE_M[name], 0.0, 1.0)
    turn = 2.0 * math.pi / FOLD_M[name] * flat @ ways.T + wander[:, None] + np.arange(len(ways))
    # A wave A deep and L long is longer than its line by (pi A / L) ** 2, and that is half of what its square is short by.
    whole = FOLD_M[name] / math.pi * math.sqrt(0.5)
    waves = whole * depth[:, None] * (np.cos(turn) + SHARPER * np.cos(2.0 * turn + LATER))
    return np.stack([ways[:, 0] ** 2, 2.0 * ways[:, 0] * ways[:, 1], ways[:, 1] ** 2], 1), waves


class Skins:

    """The skins of a garment `cut`: `panels` a `Skin` each; `laid` them over the sheet's corners."""

    def __init__(self, cut):
        np = numpy()
        self.each, owners = EACH[cut.name], collections.defaultdict(set)
        for k, panel in enumerate(cut.panels):
            for line in _rims(panel.numbers):
                for a, b in zip(line.tolist(), line[1:].tolist()):
                    owners[min(a, b), max(a, b)].add(k)
        self.panels, weave, between, beside, cells, inside, first = [], [], [], [], [], [], 0
        for panel in cut.panels:
            rows, columns = (n - 1 for n in panel.numbers.shape)
            up, across = (np.linspace(0.0, count, count * self.each + 1) for count in (rows, columns))
            shares = _shares(panel, up, across, owners)
            flat = (shares @ panel.flat.reshape(-1, 2)).reshape(len(up), len(across), 2)
            weave.append(_rows(shares, panel.numbers.ravel()))
            cells.append(_cells(panel))
            own = np.einsum('ia,jb->ijab', _between(rows, up), _between(columns, across)).reshape(len(shares), -1)
            between.append(_rows(own, np.arange(rows * columns) + sum(len(each) for each, _flats in cells[:-1])))
            beside.append(self._beside(first, len(up), len(across), panel.out))
            rims = np.concatenate([flat[0], flat[-1], flat[:, 0], flat[:, -1]])
            inside.append(self._inside(flat.reshape(-1, 2), rims))
            self.panels.append(Skin(first, flat, up, across))
            first += len(shares)
        self.weave, self.between, self.meeting = _joined(weave), _joined(between), _meeting(cut, self.panels, self.each)
        self.beside = np.concatenate(beside).astype(np.int32)
        self.cells, self.flats = (np.concatenate(each) for each in zip(*cells))
        self.press = np.array(PRESS[cut.name])
        flat = np.concatenate([skin.flat.reshape(-1, 2) for skin in self.panels])
        self.folds = _folds(cut.name, flat, np.concatenate(inside))

    @staticmethod
    def _beside(first, rows, columns, out):
        """(rows * columns, 4): the corners beside each of a skin's, from the one left of it to the one right and from the one under it
        to the one over, the skin's corners numbered from `first`; `out` -1 the other way round, for a skin that faces the other."""
        np = numpy()
        number = first + np.pad(np.arange(rows * columns).reshape(rows, columns), 1, mode='edge')
        across, up = (number[1:-1, :-2], number[1:-1, 2:]), (number[:-2, 1:-1], number[2:, 1:-1])
        return np.stack([*across, *up] if out > 0 else [*up, *across], 2).reshape(-1, 4)

    @staticmethod
    def _inside(places, rims):
        """How far each of `places` lies from the nearest of the `rims`' points."""
        from scipy.spatial import KDTree
        return KDTree(rims).query(places)[0]

    def on_flat(self, k, places):
        """(which (m, 4), share (m, 4), up (m)): the `places` (m, 2), m on the flat panel `k`, told by the four corners of its skin about
        each, and how many cells up it lies; one off the panel by the nearest place on it."""
        from scipy.spatial import KDTree
        np = numpy()
        skin = self.panels[k]
        rows, columns = skin.flat.shape[:2]
        _off, near = KDTree(skin.flat.reshape(-1, 2)).query(places)
        i, j = np.minimum(near // columns, rows - 2), np.minimum(near % columns, columns - 2)
        a, b, c, d = (skin.flat[i + down, j + over] for down, over in ((0, 0), (0, 1), (1, 0), (1, 1)))
        ways = np.stack([0.5 * ((c - a) + (d - b)), 0.5 * ((b - a) + (d - c))], 2)
        off = np.linalg.solve(ways, (places - a)[:, :, None])[:, :, 0]
        row, column = (np.clip(each, 0.0, most) for each, most in ((i + off[:, 0], rows - 1.0), (j + off[:, 1], columns - 1.0)))
        i, j = np.minimum(row.astype(int), rows - 2), np.minimum(column.astype(int), columns - 2)
        t, s = row - i, column - j
        which = skin.first + i * columns + j
        return (np.stack([which, which + 1, which + columns, which + columns + 1], 1).astype(np.int32),
                np.stack([(1.0 - t) * (1.0 - s), (1.0 - t) * s, t * (1.0 - s), t * s], 1), row / self.each)

    def laid(self, corners, off=None):
        """(places, facings, ways out), (n, 3) each, of the skins' corners, the sheet's at `corners`: the way out is all of theirs that
        lie there. `off`, told their places and those ways, moves them off what they hang on first."""
        at = raster_cloth.woven(self.weave, corners)
        strain = raster_cloth.woven(self.between, raster_cloth.strained(self.cells, self.flats, corners))
        raster_cloth.folded(self.folds, strain, self.press, raster_cloth.faced(self.beside, at), at)
        return self.faced(at) if off is None else self.faced(off(at, self.faced(at)[2]))

    def faced(self, at):
        """`laid`'s of the skins' corners where they are, `at`."""
        facing = raster_cloth.faced(self.beside, at)
        return at, facing, raster_cloth.woven(self.meeting, facing)
