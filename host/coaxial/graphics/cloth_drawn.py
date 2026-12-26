"""A garment as it is drawn: its sheet halved twice and smooth, its seams and hems in their inks.

    drawn = cloth_drawn.Drawn(cut)                      # a `cloth_cut.Cut`
    places, facings = drawn.laid(corners)               # of the sheet's corners (n, 3) as the cloth's world has them
    drawn.triangles, drawn.inks, drawn.parts            # of the drawn corners; which part of the robot each triangle dresses

The world steps a corner each 50 mm; drawn so, a fold is a roof's ridge. A drawn corner is a fixed sum of the sheet's
(Loop's subdivision, a rim kept a curve), so a frame is one sparse product: `Drawn.weave`, taken in C (`woven`). A sum so
taken stands inside the sheet it is of, FULLER_M at a sleeve: the cloth is drawn that much out along its facing.
"""
from typing import Any

from coaxial.graphics.cloth_cut import numpy
from coaxial.graphics.lit import paint
from tools.cores import raster_cloth

#: How often the sheet's triangles are halved, and how far out along its facing the cloth is drawn, m.
HALVED, FULLER_M = 2, 0.005
#: Loop's shares: what a corner on a rim takes of each beside it along the rim, and what a side's middle takes of each of its ends
#: and of each corner that faces it.
RIM, END, FACED = 1.0 / 8.0, 3.0 / 8.0, 1.0 / 8.0
#: The inks that are drawn as the pictures' cloth: its middle tint there (213, 30, 42 and 55, 78, 102) over what the page's
#: light leaves of an ink. How far a jeans' cuff turned up stands off the leg, m, and its ink, the denim's wrong side.
JERSEY, DENIM, PROUD_M, CUFF_INK = (250, 36, 48), (66, 94, 126), 0.007, (142, 156, 172)
#: The inks' shares of their cloth's: a tee's rib about its collar, a stitch along a hem, a seam down a leg's outside and its
#: inside, a pocket's edge. The denim is worn pale down the front of a thigh: about WORN_AT_M under the pelvis, over
#: WORN_OVER_M, by PALE at the most, in so many TONES: a corner is drawn once in each ink that meets there.
TONES = 6
RIB, STITCH, SEAM, INSEAM, POCKET, WORN_AT_M, WORN_OVER_M, PALE = 0.80, 0.86, 0.78, 0.88, 0.74, -0.33, 0.17, 0.42
#: Where a thigh's front begins, m ahead of the pelvis's middle, and over how far it comes to be all front.
FRONT_AT_M, FRONT_OVER_M = 0.01, 0.08
#: Where they run, rows and columns of the panels (`cloth_cut.Cut.levels`): the stitch in from a hem; how wide a seam's line
#: shows; a pocket on the back panel, its rows over the crotch's and its columns.
STITCH_ROWS, LINE, POCKET_AT = (0.25, 0.5), 0.25, ((0.75, 3.75), (1.75, 4.75))

#: What of the jeans is drawn under the tee, m: a corner so near it at rest, that much over its hem - whose corners lie in a
#: band so high - and how far within it a corner so held is drawn.
UNDER_REACH_M, IN_M, HEM_WAVE_M, GAP_M = 0.07, 0.008, 0.06, 0.006


def _halved(count, triangles):
    """(weights (m, count), triangles): each triangle's sides halved, every corner Loop's sum of those about it - a corner on a
    rim of those along the rim alone."""
    from scipy import sparse
    np = numpy()
    ends = np.sort(triangles[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2).astype(np.int64), axis=1)
    key, side, shared = np.unique(ends[:, 0] * count + ends[:, 1], return_inverse=True, return_counts=True)
    a, b, rim = key // count, key % count, shared == 1
    side = side.reshape(-1, 3)
    # A corner that stays: itself and its neighbours', by how many there are.
    beside = np.bincount(np.concatenate([a, b]), minlength=count)
    on_rim = np.zeros(count, bool)
    on_rim[np.concatenate([a[rim], b[rim]])] = True
    pull = np.where(beside == 3, 3.0 / 16.0, 3.0 / (8.0 * np.maximum(beside, 1)))
    rows, cols, sums = [np.arange(count)], [np.arange(count)], [np.where(on_rim, 1.0 - 2.0 * RIM, 1.0 - beside * pull)]
    for at, other in ((a, b), (b, a)):
        ok = np.where(on_rim[at], rim, True)                             # a corner on a rim takes those along the rim alone
        rows.append(at[ok])
        cols.append(other[ok])
        sums.append(np.where(on_rim[at], RIM, pull[at])[ok])
    # A side's middle: half its ends' on a rim, else three eighths of each and an eighth of what faces it either side.
    middle = count + np.arange(len(key))
    for end in (a, b):
        rows.append(middle)
        cols.append(end)
        sums.append(np.where(rim, 0.5, END))
    facing = triangles[:, [2, 0, 1]].ravel()
    inside = ~rim[side.ravel()]
    rows.append(middle[side.ravel()][inside])
    cols.append(facing[inside])
    sums.append(np.full(int(inside.sum()), FACED))
    weights = sparse.csr_matrix((np.concatenate(sums), (np.concatenate(rows), np.concatenate(cols))),
                                shape=(count + len(key), count))
    m = middle[side]
    halves = np.stack([np.stack([triangles[:, 0], m[:, 0], m[:, 2]], 1), np.stack([triangles[:, 1], m[:, 1], m[:, 0]], 1),
                       np.stack([triangles[:, 2], m[:, 2], m[:, 1]], 1), m], 1).reshape(-1, 3)
    return weights, halves


def as_rows(weave):
    """The sparse `weave` as the C takes it: (where each row begins and the last ends, its columns, their shares)."""
    np = numpy()
    return weave.indptr.astype(np.int32), weave.indices.astype(np.int32), weave.data.astype(float)


def _shares(count):
    """(count * 4 ** HALVED, 3, 3): of each of `count` triangles' halves, its corners as shares of the whole one's."""
    np = numpy()
    out = np.tile(np.eye(3), (count, 1, 1))
    for _time in range(HALVED):
        a, b, c = (out[:, k] for k in range(3))
        ab, bc, ca = 0.5 * (a + b), 0.5 * (b + c), 0.5 * (c + a)
        out = np.stack([np.stack(corners, 1) for corners in ((a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca))], 1)
        out = out.reshape(-1, 3, 3)
    return out


def _tee_shades(cut, rows, held, pieces):
    """A tee's shades a triangle: a rib round its collar, a stitch in from its hem and from its sleeves' ends."""
    np = numpy()
    shades = np.ones(len(rows))
    sleeve = pieces == 'sleeve'
    end = float(cut.levels[cut.pieces == 'sleeve'][:, :, 0].max())
    from_hem = np.where(sleeve, end - rows, rows)
    shades[(from_hem > STITCH_ROWS[0]) & (from_hem < STITCH_ROWS[1])] = STITCH
    shades[held > 0.5] = RIB
    return shades


def _jeans_shades(cut, rows, columns, pieces, at):
    """The denim's shades a triangle: pale down the front of each thigh, the seams down each leg, the pockets behind."""
    np = numpy()
    ahead = np.clip((at[:, 2] - FRONT_AT_M) / FRONT_OVER_M, 0.0, 1.0)
    pale = ahead ** 2 * np.exp(-((at[:, 1] - WORN_AT_M) / WORN_OVER_M) ** 2)
    shades = 1.0 + PALE * np.round(TONES * pale) / TONES
    front, back = pieces == 'front', pieces == 'back'
    crotch = float(cut.levels[cut.parts == 'pelvis'][:, :, 0].min())
    shades[(rows < crotch) & (columns < 0.5 * LINE)] = INSEAM
    shades[front & (columns > float(cut.levels[cut.pieces == 'front'][:, :, 1].max()) - LINE)] = SEAM
    (low, high), (inner, outer) = POCKET_AT
    row, edge = rows - crotch, 0.25
    within = back & (row > low) & (row < high) & (columns > inner) & (columns < outer)
    line = (row < low + edge) | (row > high - edge) | (columns < inner + edge) | (columns > outer - edge)
    shades[within & line] = POCKET
    return shades


def _inked(shades, inks):
    """Each triangle's paint: its ink of `inks` (m, 3) times its shade, woven."""
    np = numpy()
    tint = np.clip(inks * shades[:, None], 0.0, 255.0).astype(np.uint32)
    return np.uint32(paint((0, 0, 0), True)) | tint[:, 0] << 16 | tint[:, 1] << 8 | tint[:, 2]


class Drawn:

    """How a cut garment is drawn: `weave` (m, n) the sums its corners are of the sheet's, their `triangles`, their `inks`,
    `parts` the segment of the robot each triangle dresses. A corner where two inks meet is drawn once in each, so a hem's
    edge runs along the cloth's rows."""

    def __init__(self, cut):
        from scipy import sparse
        np = numpy()
        weave: Any = sparse.identity(len(cut.corners), format='csr')
        triangles = cut.triangles
        for _time in range(HALVED):
            weights, triangles = _halved(weave.shape[0], triangles)
            weave = weights @ weave
        # Through the sheet's own corners: each halving draws a corner in toward those about it, which took half of a fold
        # as narrow as the cells and left the cloth as smooth as a stretch.
        kept = weave[:len(cut.corners)]
        weave = weave @ (2.0 * sparse.identity(len(cut.corners), format='csr') - kept)
        many = 4 ** HALVED
        pieces, shares = np.repeat(cut.pieces, many), _shares(len(cut.triangles))
        levels = np.einsum('mij,mjk->mk', shares, np.repeat(cut.levels, many, axis=0)) / 3.0
        held = np.einsum('mij,mj->m', shares, np.repeat(np.isin(cut.triangles, cut.pins), many, axis=0).astype(float)) / 3.0
        at = (weave @ cut.corners)[triangles].mean(axis=1)
        tee = cut.name == 'tee'
        cuffs = ~np.full(len(at), tee) & (levels[:, 0] < 1.0)                     # the lowest row of a leg is turned up
        shades = (_tee_shades(cut, levels[:, 0], held, pieces) if tee
                  else _jeans_shades(cut, levels[:, 0], levels[:, 1], pieces, at))
        inks = _inked(np.where(cuffs, 1.0, shades), np.where(cuffs[:, None], CUFF_INK, JERSEY if tee else DENIM))
        kinds, ink = np.unique(inks, return_inverse=True)
        keys, corner = np.unique(triangles * len(kinds) + ink[:, None], return_inverse=True)
        self.sheet, self.triangles, self.inks = cut.triangles, corner.reshape(-1, 3), kinds[keys % len(kinds)]
        self.parts = np.repeat(cut.parts, many)
        self.weave = _turned_up(weave[keys // len(kinds)].tocsr(), self.triangles[cuffs], cut).astype(np.float32)

    def laid(self, corners):
        """(places, facings) of the drawn corners, the sheet's at `corners`."""
        np = numpy()
        places, facings = (np.empty((self.weave.shape[0], 3)) for _each in range(2))
        raster_cloth.woven(as_rows(self.weave), corners, self.sheet, FULLER_M, np.zeros(3), places, facings)
        return places, facings


def _turned_up(weave: Any, cuffs, cut):
    """`weave` with the corners of the triangles `cuffs` - jeans' hems, turned up - PROUD_M out from the middle of their leg."""
    from scipy import sparse
    np = numpy()
    if not len(cuffs):
        return weave
    corners = np.unique(cuffs)
    sewn = weave @ cut.corners
    for side in (1.0, -1.0):
        at = corners[side * sewn[corners, 0] > 0.0]
        middle = sparse.csr_matrix(weave[at].mean(axis=0))
        out = PROUD_M / float(np.linalg.norm((sewn[at] - sewn[at].mean(axis=0))[:, [0, 2]], axis=1).mean())
        own = np.zeros(weave.shape[0])
        own[at] = out
        weave = (sparse.diags(1.0 + own) @ weave - sparse.csr_matrix(own[:, None]) @ middle).tocsr()
    return weave


def tucked(jeans, tee, rest):
    """What the jeans' corners that lie under the tee are held under: `rest` [(places, facings)] of the two worn at rest ->
    (the jeans' corners, the tee's corner each lies under). A corner lies under the tee where the nearest of the tee is no
    hem's and not UNDER_REACH_M off."""
    from scipy.spatial import KDTree
    np = numpy()
    (at, _facing), (over, _out) = rest
    far, near = (np.asarray(each) for each in KDTree(over).query(at))
    ends = np.sort(tee.triangles[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2), axis=1)
    key, shared = np.unique(ends[:, 0] * len(over) + ends[:, 1], return_counts=True)
    # The tee's corners along its hem: on a side of one triangle alone. Two inks' seam is sewn of twin corners, no hem.
    alone = key[shared == 1]
    rim = over[np.concatenate([alone // len(over), alone % len(over)]), 1]
    hem = float(rim[rim < rim.min() + HEM_WAVE_M].mean())
    under = np.flatnonzero((far < UNDER_REACH_M) & (at[:, 1] > hem + IN_M))
    return under.astype(np.int32), near[under].astype(np.int32)
