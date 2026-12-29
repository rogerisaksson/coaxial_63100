"""The clothes' skins drawn off the mechanism, and the jeans' inside the tee's.

    clear = cloth_tucked.Clear(cut, skins, at, shells, placed)     # a garment's cut and `cloth_skin.Skins`, those laid at rest, the shells
    skins.laid(corners, clear.off(places, quats))                  # a frame's skin, off the shells laid there
    tucked = cloth_tucked.Tucked(cuts, skins, laid)                # the two garments', their skins laid at rest
    jeans = tucked.under(tee, jeans)                               # the jeans', none of it out through the tee

The cloth's world keeps the corners it steps off the mechanism's shells, and they are 50 mm apart: between them a skin runs across a
round, and every other half of a fold lies further in. Drawn so, 2 to 12 % of a garment lay in the shells, up to 18 mm, and drives, knees
and the seat's rims stood out. So the skin is kept off the same shells itself, each corner out through the face it lies nearest.

Each garment is stepped in a world of its own and neither feels the other, so the jeans come through the tee where a hip swings or the
robot bows. What of them lies under it is held a gap inside the corner of it that is nearest now: told by the one nearest at rest, cloth
slid 48 mm on stood 6 mm out. Asked once, a corner inside the outer layer of a fold lay bare under it, so it is asked again, ROUNDS in
all. Between them what each corner is moved is shared with those woven beside it and over the seams: the cloth beyond the hem goes down
to it in a slope, where corners held one by one stood in teeth, and pockets and stitches, which are told by the skin, stay on it.
"""
from coaxial.graphics import cloth_world
from coaxial.graphics.cloth_cut import numpy
from tools.cores import raster_cloth, raster_under

#: How far off a shell a garment's skin is kept, m - it is drawn 3 mm further out -, how near one stands at rest that a corner is kept off,
#: m, and how many of the nearest; the rounds of it, and how many times what a corner is moved is shared between them.
CLEAR_M, NEAR_M, NEAREST, CLEARED, SHARED = 0.003, 0.16, 3, 2, 2

#: What of the jeans is held, m: a corner so near the tee at rest across, and down to so far under its hem.
ASIDE_M, DEEP_M = 0.07, 0.05
#: How far within the tee, m. Told by the corner nearest at rest the waist was held 30 mm in, for a tee drawn up lies askew on it, and that
#: held it in the hips.
GAP_M = 0.005
#: Where a corner is held no more, m: so far past the tee's hem along its cloth, or so far out of it.
LET_GO_M = 0.025, 0.15
#: How many times each is asked, and how many times what it is moved is shared from one to the next.
ROUNDS, SPREAD = 3, 3


class Clear:

    """What of the mechanism a garment's skin is kept off, of its `cut` and `skins`, those at `at` at rest: `shells` {segment: their corners in
    its frame} (`cloth_shells`), a segment's (turn, spot) `placed` there."""

    def __init__(self, cut, skins, at, shells, placed):
        from scipy.spatial import ConvexHull
        np = numpy()
        self.skins, segments = skins, cloth_world.MEETS[cut.name]
        each = [(seg, k) for seg in segments for k in range(len(shells[seg]))]
        faces = [ConvexHull(shells[seg][k]).equations for seg, k in each]
        whose = np.repeat([segments.index(seg) for seg, _k in each], [len(of) for of in faces]).astype(np.int32)
        self.shells = np.cumsum([0, *(len(of) for of in faces)]).astype(np.int32), whose, np.concatenate(faces)
        off = np.stack([((at - placed[seg][1]) @ placed[seg][0] @ of[:, :3].T + of[:, 3]).max(axis=1) for (seg, _k), of in zip(each, faces)], 1)
        # What hangs beside the trunk is met by a sleeve's cloth alone: there is no room for the tee's side between the two.
        sleeve = np.concatenate([np.full(len(skin.up) * len(skin.across), panel.piece == 'sleeve') for panel, skin in zip(cut.panels, skins.panels)])
        beside = [k >= cloth_world.BESIDE.get(seg, k + 1) for seg, k in each]
        off[np.ix_(~sleeve, beside)] = np.inf
        order, rows = np.argsort(off, axis=1)[:, :NEAREST], np.arange(len(at))
        # The farthest of a corner's first and its nearest last, whose word is the last.
        near = [(rows[own], shell[own]) for shell in order.T[::-1] for own in (off[rows, shell] < NEAR_M,)]
        corner, shell = (np.concatenate(of).astype(np.int32) for of in zip(*near))
        clear = np.array([CLEAR_M + cloth_world.kept(cut.name, *of) for of in each])
        self.pairs, self.face = (corner, shell, clear[shell]), np.zeros(len(corner), np.int32)

    def off(self, places, quats):
        """What moves the skin's corners, told where they lie, off the shells: the garment's segments (`cloth_world.MEETS`) at `places`,
        turned `quats`."""
        weave = self.skins.beside, self.skins.meeting, CLEARED, SHARED
        return lambda at: raster_under.outside(self.pairs, self.shells, (places, quats), at, weave, self.face)


class Tucked:

    """What of the jeans is held under the tee, of their `cuts` and `skins`, those `laid` at rest: `over` the tee's corners but its
    sleeves', `held` the jeans' and how far within it each is held, m, `near` which of `over` lies nearest each at rest."""

    def __init__(self, cuts, skins, laid):
        from scipy.spatial import KDTree
        np = numpy()
        body = [skin for panel, skin in zip(cuts[0].panels, skins[0].panels) if panel.piece != 'sleeve']
        self.jeans = skins[1]
        self.over = np.concatenate([skin.first + np.arange(len(skin.up) * len(skin.across)) for skin in body])
        (over, *_ways), (at, *_others) = laid
        near = np.asarray(KDTree(over[self.over]).query(at)[1]).astype(np.int32)
        way = over[self.over[near]] - at
        corner = np.flatnonzero((np.hypot(way[:, 0], way[:, 2]) < ASIDE_M) & (way[:, 1] < DEEP_M))
        self.held, self.near = (corner.astype(np.int32), np.full(len(corner), GAP_M)), near[corner]

    def under(self, tee, jeans):
        """The skin `jeans` as `Skins.laid` has it, what of it lies out through the `tee`, laid too, brought inside."""
        np = numpy()
        at, over, way = jeans[0], tee[0][self.over], tee[2][self.over]
        outer = over, way / np.sqrt(np.einsum('nk,nk->n', way, way))[:, None]
        cells, near, off = raster_under.cells(over), self.near.copy(), np.zeros_like(at)
        for k in range(ROUNDS):
            for _time in range(SPREAD if k else 0):
                off = raster_cloth.woven(self.jeans.meeting, raster_under.spread(self.jeans.beside, off))
            raster_under.held(self.held, LET_GO_M, cells, outer, at, (near, off))
        return self.jeans.faced(at + off)
