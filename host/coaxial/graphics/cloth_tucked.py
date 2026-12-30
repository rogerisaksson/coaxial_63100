"""The clothes' skins drawn off the mechanism, and the jeans' inside the tee's.

    clear = cloth_tucked.Clear(cut, skins, at, shells, placed)     # a garment's cut and `cloth_skin.Skins`, those laid at rest, the shells
    skins.laid(corners, clear.off(places, quats))                  # a frame's skin, off the shells laid there
    tucked = cloth_tucked.Tucked(cuts, skins, laid)                # the two garments', their skins laid at rest
    jeans = tucked.under(tee, jeans)                               # the jeans', none of it out through the tee

The cloth's world keeps the corners it steps off the mechanism's shells, and they are 50 mm apart: between them a skin runs across a
round, and every other half of a fold lies further in. Drawn so, 2 to 12 % of a garment lay in the shells, up to 18 mm, and drives, knees
and the seat's rims stood out. So the skin is kept off them itself, each corner lifted the way the cloth faces there.

Each garment is stepped in a world of its own and neither feels the other, so the jeans come through the tee where a hip swings or the
robot bows. What of them lies under it is held a gap inside the corner of it that is nearest now: told by the one nearest at rest, cloth
slid 48 mm on stood 6 mm out. Asked once, a corner inside the outer layer of a fold lay bare under it, so it is asked again, in
ROUNDS. Between them what each corner is moved is shared with those woven beside it and over the seams: the cloth beyond the hem goes down
to it in a slope, where corners held one by one stood in teeth, and pockets and stitches, which are told by the skin, stay on it.
"""
from coaxial.graphics import cloth_shells, cloth_world
from coaxial.graphics.cloth_cut import numpy
from tools.cores import raster_cloth, raster_under

#: How far off a shell a garment's skin is kept, m - it is drawn 3 mm further out -, how near one stands at rest that a corner is kept off,
#: m: every one so near, for asked of its three nearest a sleeve's corner was asked of the arm's alone, and the shoulders' drives, which
#: the trunk carries, stood out at its top; the rounds of it, and how many times what a corner is moved is shared between them; how many
#: times its nearest face's way it is lifted along its own at the most: thrice, an armpit's went 65 mm into the chest it faces. And how near a
#: link stands at rest that the tee is kept off, m: bowed, cloth that lay 194 mm from the spine's cranks is on them; the jeans never are.
CLEAR_M, NEAR_M, CLEARED, SHARED, LIFT, LINKED_M = 0.003, 0.10, 2, 2, 2.0, 0.20

#: What of the jeans is held, m: a corner so near the tee at rest across, and down to so far under its hem.
ASIDE_M, DEEP_M = 0.07, 0.05
#: How far within the tee, m. Told by the corner nearest at rest the waist was held 30 mm in, for a tee drawn up lies askew on it, and that
#: held it in the hips.
GAP_M = 0.005
#: Where a corner is held no more, m: so far past the tee's hem along its cloth, or so far out of it. A hem flares, and the plane its last corner
#: faces cuts into what is under it: at 25 mm twice as many of the jeans' corners lay in the thighs, up to 15 mm; at 14 the jeans came out
#: through the tee three times as often.
LET_GO_M = 0.018, 0.15
#: The rounds each is asked, each by how many times what it was moved is shared before: none ahead of the last, whose word stands.
ROUNDS = 0, 3, 3, 0


def _sleeves(cut, skins):
    """Which of the corners of `skins` are a sleeve's, a garment's `cut` told."""
    np = numpy()
    return np.concatenate([np.full(len(skin.up) * len(skin.across), panel.piece == 'sleeve') for panel, skin in zip(cut.panels, skins.panels)])


def _met(off, near):
    """(corners, shells): the pairs of the two that stand `off` (corners, shells) each other by less than a shell's `near`, a corner's farthest
    first and its nearest last, whose word is the last."""
    np = numpy()
    order, rows = np.argsort(off, axis=1), np.arange(len(off))
    pairs = [(rows[own], shell[own]) for shell in order.T[::-1] for own in (off[rows, shell] < near[shell],)]
    return tuple(np.concatenate(of).astype(np.int32) for of in zip(*pairs))


class Clear:

    """What of the mechanism a garment's skin is kept off, of its `cut` and `skins`, those at `at` at rest: `shells` {segment, or link: their
    corners in its frame} (`cloth_shells.FINE`), its (turn, spot) `placed` there. `segments` are those it is kept off, in their order."""

    def __init__(self, cut, skins, at, shells, placed):
        from scipy.spatial import ConvexHull
        np = numpy()
        self.skins, self.segments = skins, cloth_world.MEETS[cut.name]
        each = [(seg, k) for seg in self.segments for k in range(len(shells[seg]))]
        faces = [ConvexHull(shells[seg][k]).equations for seg, k in each]
        whose = np.repeat([self.segments.index(seg) for seg, _k in each], [len(of) for of in faces]).astype(np.int32)
        self.shells = np.cumsum([0, *(len(of) for of in faces)]).astype(np.int32), whose, np.concatenate(faces)
        off = np.stack([((at - placed[seg][1]) @ placed[seg][0] @ of[:, :3].T + of[:, 3]).max(axis=1) for (seg, _k), of in zip(each, faces)], 1)
        # What hangs beside the trunk is met by a sleeve's cloth alone: there is no room for the tee's side between the two.
        off[np.ix_(~_sleeves(cut, skins), [k >= cloth_world.BESIDE.get(seg, k + 1) for seg, k in each])] = np.inf
        corner, shell = _met(off, np.array([LINKED_M if seg in cloth_shells.LINKS else NEAR_M for seg, _k in each]))
        clear = np.array([CLEAR_M + cloth_world.kept(cut.name, *of) for of in each])
        self.pairs, self.face = (corner, shell, clear[shell]), np.zeros(len(corner), np.int32)

    def off(self, places, quats):
        """What moves the skin's corners, told where they lie and the way out of the cloth there, off the shells: `segments` at `places`,
        turned `quats`."""
        weave = self.skins.beside, self.skins.meeting, CLEARED, SHARED
        return lambda *cloth: raster_under.outside(self.pairs, self.shells, (places, quats), cloth, weave, self.face, lift=LIFT)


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
        for shared in ROUNDS:
            for _time in range(shared):
                off = raster_cloth.woven(self.jeans.meeting, raster_under.spread(self.jeans.beside, off))
            raster_under.held(self.held, LET_GO_M, cells, outer, at, (near, off))
        return self.jeans.faced(at + off)
