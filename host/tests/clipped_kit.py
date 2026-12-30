"""What of the robot comes out through its clothes, seen from all round (test_views_clipped).

    seen = clipped_kit.Seen(worn, bare)         # the clothes (`cloth_worn.Worn`) and the same robot bare (`gynoid.body`)
    patches = seen.through(laid, bare.pose(..)) # [(cm2, how far out, m, the side)]: a frame's, from every side looked from

Told by the drawing's own depth, of what is under the clothes: a dot where the robot stands ahead of the cloth, in
a patch the sheet behind it goes on round. Looked at into a sleeve or a neck, what stands there has the garment's other side behind it, and is none.
"""
import collections
import itertools

import numpy as np

#: The picture's side, dots, the sides it is looked from, deg, and how far down, deg.
SIZE, SIDES, TILT_DEG = 360, tuple(range(0, 360, 60)), 8.0
#: How far ahead of the cloth a part counts as out, m; how far one dot's cloth may stand before or behind the next one's and be the same sheet, m;
#: the share of the dots round a patch where that sheet goes on; the fewest dots of one.
OUT_M, SHEET_M, RINGED, DOTS = 0.0008, 0.020, 0.9, 2
#: The segments the clothes cover wholly, but for a neck's opening.
TRUNK = ('torso', 'pelvis')


class Seen:

    """What of the robot is under its clothes, and the clothes, drawn in depth alone: of the trunk all, of a limb what they always cover."""

    def __init__(self, worn, bare):
        from coaxial.graphics import cloth_worn, mecha_coax
        from machine.body import lapped
        self.worn, self.bare = worn, bare
        shown, covered = cloth_worn._shown(worn.body.sewn), np.zeros(len(bare.uv), bool)
        for part, (seg, height), span in zip(bare.parts, cloth_worn.ridden(bare.parts, mecha_coax.posed), bare.spans):
            low, high = shown.get(seg, (-np.inf, np.inf))
            covered[slice(*span)] = part[0].startswith(lapped.NAME) if seg is None else seg in TRUNK or (height < low) | (height > high)
        inside = covered[bare.index].all(axis=1)
        self.under, self.beside = bare.index[inside], bare.index[~inside]

    def _depths(self, laid, posed, side):
        """(the clothes' depth, the covered parts' where nothing of the robot stands before them) from `side`: one over the way there, 0 none."""
        from coaxial.graphics.gynoid import DEEP_OF, REACH, looked, raster_mesh
        turn, fine, centre = looked(SIZE, SIZE, float(side), TILT_DEG, 1.0, (0.0, 0.0))

        def drawn(mesh):
            return np.asarray(raster_mesh(*mesh, turn, fine, centre=centre, reach=REACH * DEEP_OF)[0], float)
        cloth = np.maximum.reduce([drawn(mesh) for mesh in self.worn.apart(laid)])
        own, beside = (drawn((*posed, self.bare.uv, self.bare.materials, index)) for index in (self.under, self.beside))
        return cloth, np.where(own >= beside, own, 0.0)

    def through(self, laid, posed):
        """[(its area, cm2, how far it stands out, m, the side it is seen from)]: a frame's patches, the clothes as `laid`, the bare robot
        `posed` (places, facings)."""
        from coaxial.graphics.gynoid import looked
        from scipy import ndimage
        out = []
        for side in SIDES:
            cloth, own = self._depths(laid, posed, side)
            sharp = looked(SIZE, SIZE, float(side), TILT_DEG, 1.0, (0.0, 0.0))[1]['scale']
            way = np.where(cloth > 0.0, 1.0 / np.where(cloth > 0.0, cloth, 1.0), np.inf)                # how far off the cloth is, m
            far = np.where(own > 0.0, way - 1.0 / np.where(own > 0.0, own, 1.0), 0.0)
            marks, _count = ndimage.label((far > OUT_M) & (cloth > 0.0))
            for k, box in enumerate(ndimage.find_objects(marks), 1):
                about = tuple(slice(max(0, at.start - 2), at.stop + 2) for at in box)
                patch, sheet = marks[about] == k, way[about]
                ring = ndimage.binary_dilation(patch) & ~patch
                near = ndimage.distance_transform_edt(~patch, return_distances=False, return_indices=True)
                on = np.abs(sheet - sheet[tuple(near)]) < SHEET_M
                if patch.sum() >= DOTS and on[ring].mean() >= RINGED:
                    out.append((1e4 * float(((sheet[patch] / sharp) ** 2).sum()), float(far[about][patch].max()), side))
        return out


#: What a run of frames shows: cm2 a view, the largest patch, cm2, how far out the furthest stands, m, and by which move.
Told = collections.namedtuple('Told', 'view largest furthest moves')


def told(rows, views):
    """`Told` of `rows` [(move, a frame's patches)] seen in so many `views`."""
    every = [patch for _move, patches in rows for patch in patches]
    by = collections.Counter()
    for move, patches in rows:
        by[move] += sum(patch[0] for patch in patches)
    return Told(sum(patch[0] for patch in every) / max(views, 1), max((patch[0] for patch in every), default=0.0),
                max((patch[1] for patch in every), default=0.0), {move: round(v, 1) for move, v in by.items()})


#: The limbs cloth is caught between, and how deep in both at once it counts so, m.
LIMBS, CAUGHT_M = ('torso', 'pelvis', '_upper_arm', '_forearm', '_thigh', '_shank'), 0.002


def caught(worn, laid, frames, faces):
    """({(garment, one limb, another): how many of its corners stand CAUGHT_M deep in the shells of both at once}, how many were read), the clothes
    as `laid`: `frames` the body's, `faces` {segment: each of its shells' (n, 4)}, the way a face looks and how far in it lies."""
    out, read = collections.Counter(), 0
    for garment, span in zip(worn.garments, worn.spans):
        at, inside = laid[0][span], {}
        read += len(at)
        for seg in [seg for seg in faces if seg.endswith(LIMBS)]:
            turn, spot = frames[worn.index[seg]]
            own = (at - spot) @ turn
            inside[seg] = np.any([(own @ shell[:, :3].T + shell[:, 3]).max(axis=1) < -CAUGHT_M for shell in faces[seg]], axis=0)
        for one, other in itertools.combinations(sorted(inside), 2):
            out[garment.cut.name, one, other] += int((inside[one] & inside[other]).sum())
    return +out, read
