"""What the robot's clothes meet: its mechanism's points a segment, and a few convex shells about them.

    built = cloth_shells.Built(parts, pose_fn)        # the parts a body is laid of, posed at rest
    built.at['torso']                                 # what moves with the torso, in the torso's own frame, m
    shells = cloth_shells.shells(built)               # {segment, or link: [corners (n, 3) in its frame]}

Cloth spans a hollow and lies on what stands out round it, so a segment is told by a few hulls (SHELLED) and not
by its parts: with a hull a part, a bracket 20 mm wide stood through between two corners of the cloth and the tee ran
down beside it. A limb is one hull from joint to joint: a thigh's tube is 40 mm through, and a corner that came past its middle
was pushed out on the far side of it. A hull keeps only the corners it needs (`thinned`): the 28 a search met most often left 57 mm of the hips
out, these leave OFF_M.
"""
import math
from typing import Any

from coaxial.graphics import clothed, mecha_links
from machine.body import figure, lapped

#: The segments the clothes meet, each one's shells: from and to, m up its own frame, and how far up into the one over it a shell
#: stands on. Where a shell ends it pushes a corner out along the limb, not off it. So the arm's two lie over each other by as much
#: as the arm is thick - with 10 mm a cuff's corner sank in between them, pushed up the arm by the one and down by the other, and
#: in one run of twelve a raised arm came out of its sleeve -, and a shin's runs on past the ankle and the sole: a hem that slid
#: down it as the foot pushed off was pushed out through its end, and in under it. An arm and a shank begin with their joint's own
#: drum, which turns in its place and bears the cloth however the limb is bent; a shin, by a third narrower than the calf's two
#: drives, one hull with them would hide from a hem.
SHELLED = {'torso': ((0.030, 0.200), (0.135, 0.370)), 'pelvis': ((0.100, 0.335), (-0.115, 0.130)), 'neck': ((-0.050, 0.110),),
           '{side}_upper_arm': ((-0.060, 0.050), (-0.215, -0.040, 0.030), (-0.435, -0.115)), '{side}_forearm': ((-0.250, -0.070),),
           '{side}_thigh': ((-0.450, 0.040),), '{side}_shank': ((-0.065, 0.050), (-0.215, -0.040, 0.030), (-0.600, -0.215, -0.115))}
#: What a shell may leave of the mechanism outside it, m, and the corners it is told by at the most: those the cloth's world steps against, and
#: those its skin is kept off. By 40 corners the hips' drives, the seat's rims and the shoulders' stages stand 5 to 7 mm out of theirs.
OFF_M, CORNERS = 0.002, 40
FINE = 0.001, 100
#: What moves with no segment, between two of them, and has a shell and a frame of its own: the spine's cranks and rods, and the plates down the
#: back. Taken for the pelvis's, the cranks and rods stood in its shell as they stand at rest: bowed, a block no eye saw held the tee out over
#: the seat as a tent, and the rods themselves were 33 mm out of it, and out through the tee.
PLATES = tuple(row.name for row in lapped.ROWS)
LINKS = ('coaxcrank_spine', 'coaxcrank_spine_roll', 'coaxrod_spine', 'coaxrod_spine_roll', *PLATES)
#: How far in under a link its shell reaches, m, and how much further out aside it stands there all round: every side of it faces out. A plate is
#: 2 mm through, and cloth that came past its middle was pushed out on its far side; straight blocks that lap pushed a corner at their edges up
#: or aside, and hung on the robot the tee was threaded in behind the plates, 60 mm of it held up; a crank's eye, 30 mm across, came up between
#: two corners of the cloth, which now lies on it as a tent.
DEEP_M, WIDE_M = 0.040, 0.022
#: A part's edge is told by a point at least each EDGE_M, and a segment by one a cell CELL_M wide, m.
EDGE_M, CELL_M = 0.015, 0.006
#: A cell's number takes so many bits each way, three to a 64-bit whole: 6 km of cells.
CELL_BITS = 21


def sided(table):
    """`table` with each '{side}' key twice, the left's and the right's."""
    return {name.format(side=side): row for name, row in table.items()
            for side in (('left', 'right') if '{side}' in name else ('',))}


def _along(corners, triangles):
    """`corners` and the points along the `triangles`' edges, no further apart than EDGE_M."""
    from coaxial.model.blocks import numpy as np
    ends = triangles[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2).astype(np.int64)
    edges = np.unique(ends.min(axis=1) * len(corners) + ends.max(axis=1))
    a, b = corners[edges // len(corners)], corners[edges % len(corners)]
    steps = np.ceil(np.linalg.norm(b - a, axis=1) / EDGE_M).astype(int)
    out = [corners]
    for k in range(1, int(steps.max(initial=1))):
        long = steps > k
        out.append(a[long] + (k / steps[long])[:, None] * (b[long] - a[long]))
    return np.vstack(out)


def _sparse(points):
    """`points`, one of those a cell CELL_M wide."""
    from coaxial.model.blocks import numpy as np
    cells = np.rint(points / CELL_M).astype(np.int64) + (1 << (CELL_BITS - 1))
    keys = ((cells[:, 0] << 2 * CELL_BITS) | (cells[:, 1] << CELL_BITS)) | cells[:, 2]
    _cells, first = np.unique(keys, return_index=True)
    return points[first]


class Built:

    """The mechanism at rest: `placed[name]` a segment's, a stage's or a link's (LINKS) (turn, spot) in the world, the pelvis at its origin,
    and `at[name]` the points of what moves with a segment, or of a link, in its own frame."""

    def __init__(self, parts, pose_fn):
        from coaxial.model.blocks import numpy as np
        over = {seg[0]: seg[1] for seg in figure.SEGMENTS}
        turned = {joint: seg[0] for seg in figure.SEGMENTS for joint, *_rest in seg[2]}
        self.placed, frames = clothed.at_rest(parts, pose_fn=pose_fn)
        up, got = {part[0]: part[1] for part in parts}, {}
        for part, frame in zip(parts, frames):
            if frame is None or not len(part[5][1]):
                continue
            seg, points = clothed.rides(part, over, turned, up), _sparse(_along(np.asarray(part[5][0], float), part[5][1]))
            if part[0] in LINKS:
                self.placed[part[0]], got[part[0]] = frame, [points, *_footed(points, _inward(part[0]))]
            elif seg is not None:
                turn, spot = self.placed[seg]
                got.setdefault(seg, []).append((points @ frame[0].T + frame[1] - spot) @ turn)
        self.at: dict[str, Any] = {seg: _sparse(np.vstack(each)) for seg, each in got.items()}


def thinned(points, off=OFF_M, corners=CORNERS):
    """The fewest of `points` whose hull leaves none of them more than `off` outside, m: from the ones that reach furthest
    along the axes, the one furthest out of the hull so far added each time, `corners` at the most."""
    from scipy.spatial import ConvexHull
    from coaxial.model.blocks import numpy as np
    points = points[ConvexHull(points).vertices]
    held = sorted({int(k) for axis in range(3) for k in (points[:, axis].argmin(), points[:, axis].argmax())})
    while len(held) < min(corners, len(points)):
        middle = points[held].mean(axis=0)
        flat = np.linalg.matrix_rank(points[held] - middle, tol=OFF_M) < 3
        if flat:
            out = np.linalg.norm(points - middle, axis=1)
            out[held] = 0.0
        else:
            faces = ConvexHull(points[held]).equations
            out = (points @ faces[:, :3].T + faces[:, 3]).max(axis=1)
        if not flat and out.max() < off:
            break
        held.append(int(out.argmax()))
    return points[held]


def surface(shell):
    """Points on the faces of a `shell` (its corners), EDGE_M apart or nearer: what a tape drawn round it lies on."""
    from scipy.spatial import ConvexHull
    from coaxial.model.blocks import numpy as np
    faces = shell[ConvexHull(shell).simplices]
    steps = int(math.ceil(np.linalg.norm(np.diff(faces[:, [0, 1, 2, 0]], axis=1), axis=2).max() / EDGE_M))
    grid = np.array([(i, j, steps - i - j) for i in range(steps + 1) for j in range(steps + 1 - i)]) / steps
    return _sparse(np.einsum('gk,tkx->gtx', grid, faces).reshape(-1, 3))


def worn_over(built, shelled, *segments):
    """Points on the shells `shelled` (`shells`) of `segments`, in the world at rest: what the clothes measure."""
    from coaxial.model.blocks import numpy as np
    return np.vstack([surface(shell) @ built.placed[seg][0].T + built.placed[seg][1]
                      for seg in segments for shell in shelled[seg]])


def _inward(link):
    """The way into the mechanism from a `link`, in its own frame: a crank's toward its axle from its pin at rest, another's its z."""
    from coaxial.model.blocks import numpy as np
    kind, _, key = link.partition('_')
    arm = mecha_links.linked()[key][2] if kind == 'coaxcrank' else np.array([0.0, 0.0, -1.0])
    return -arm / np.linalg.norm(arm)


def _footed(points, inward):
    """[points]: a link's `points` again DEEP_M `inward` and WIDE_M aside, to each of the four sides."""
    from coaxial.model.blocks import numpy as np
    aside = np.array([1.0, 0.0, 0.0])
    along = np.cross(inward, aside)
    return [points + DEEP_M * inward + WIDE_M * (x * aside + y * along) for x in (-1.0, 1.0) for y in (-1.0, 1.0)]


def _between(points, low, high, into=None):
    """Those of a segment's `points` from `low` to `high` up its frame, its end's again at `low` where it ends EDGE_M or more short;
    its top's again at `into` where the shell stands on up in the one over it."""
    from coaxial.model.blocks import numpy as np
    end = float(points[:, 1].min())
    if low < end - EDGE_M:
        points = np.vstack([points, points[points[:, 1] < end + EDGE_M] - (0.0, end - low - CELL_M, 0.0)])
    points = points[(points[:, 1] > low) & (points[:, 1] < high)]
    if into is not None:
        points = np.vstack([points, points[points[:, 1] > high - EDGE_M] + (0.0, into - high, 0.0)])
    return points


def shells(built, *told):
    """{segment, or link: [corners (n, 3) in its own frame]}: SHELLED's hulls of the mechanism `built` (`Built`) and one of each of LINKS,
    told as `thinned` is `told`."""
    return {**{seg: [thinned(_between(built.at[seg], *span), *told) for span in spans] for seg, spans in sided(SHELLED).items()},
            **{link: [thinned(built.at[link], *told)] for link in LINKS}}
