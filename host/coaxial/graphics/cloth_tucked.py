"""The jeans under the tee: their skin drawn inside every layer of the tee's.

    tucked = cloth_tucked.Tucked(cuts, skins, laid)      # the two garments' cuts, their `cloth_skin.Skins`, those laid at rest
    jeans = tucked.under(tee, jeans)                     # a frame's skins laid: the jeans', none of it out through the tee

Each garment is stepped in a world of its own and neither feels the other, so the jeans come through the tee where a hip swings or the
robot bows. What of them lies under it is held a gap inside the corner of it that is nearest now: told by the one nearest at rest, cloth
slid 48 mm on stood 6 mm out. Asked once, a corner inside the outer layer of a fold lay bare under it, so it is asked again, ROUNDS in
all. Between them what each corner is moved is shared with those woven beside it and over the seams: the cloth beyond the hem goes down
to it in a slope, where corners held one by one stood in teeth, and pockets and stitches, which are told by the skin, stay on it.
"""
from coaxial.graphics.cloth_cut import numpy
from tools.cores import raster_cloth, raster_under

#: What of the jeans is held, m: a corner so near the tee at rest across, and down to so far under its hem.
ASIDE_M, DEEP_M = 0.07, 0.05
#: How far within the tee, m, at its hem and, over so many cells up from there, at the waist, which a tee drawn up lies askew on.
GAPS_M, GAPS_OVER = (0.005, 0.030), 2.0
#: Where a corner is held no more, m: so far past the tee's hem along its cloth, or so far out of it.
LET_GO_M = 0.025, 0.15
#: How many times each is asked, and how many times what it is moved is shared from one to the next.
ROUNDS, SHARED = 3, 3


class Tucked:

    """What of the jeans is held under the tee, of their `cuts` and `skins`, those `laid` at rest: `over` the tee's corners but its
    sleeves', `held` the jeans' and how far within it each is held, m, `near` which of `over` lies nearest each at rest."""

    def __init__(self, cuts, skins, laid):
        from scipy.spatial import KDTree
        np = numpy()
        body = [skin for panel, skin in zip(cuts[0].panels, skins[0].panels) if panel.piece != 'sleeve']
        self.jeans = skins[1]
        self.over = np.concatenate([skin.first + np.arange(len(skin.up) * len(skin.across)) for skin in body])
        up = np.concatenate([np.repeat(skin.up, len(skin.across)) for skin in body])
        (over, *_ways), (at, *_others) = laid
        near = np.asarray(KDTree(over[self.over]).query(at)[1]).astype(np.int32)
        way = over[self.over[near]] - at
        corner = np.flatnonzero((np.hypot(way[:, 0], way[:, 2]) < ASIDE_M) & (way[:, 1] < DEEP_M))
        self.held, self.near = (corner.astype(np.int32), np.interp(up[near[corner]], (0.0, GAPS_OVER), GAPS_M)), near[corner]

    def under(self, tee, jeans):
        """The skin `jeans` as `Skins.laid` has it, what of it lies out through the `tee`, laid too, brought inside."""
        np = numpy()
        at, over, way = jeans[0], tee[0][self.over], tee[2][self.over]
        outer = over, way / np.sqrt(np.einsum('nk,nk->n', way, way))[:, None]
        cells, near, off = raster_under.cells(over), self.near.copy(), np.zeros_like(at)
        for k in range(ROUNDS):
            for _time in range(SHARED if k else 0):
                off = raster_cloth.woven(self.jeans.meeting, raster_under.spread(self.jeans.beside, off))
            raster_under.held(self.held, LET_GO_M, cells, outer, at, (near, off))
        return self.jeans.faced(at + off)
