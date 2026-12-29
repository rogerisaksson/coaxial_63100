"""A strut's stand among the parts it passes: the first it meets; a mesh's faces told by points.

    points = stood.faced(corners, triangles)      # a mesh's corners and points over its faces, FACE_M apart
    stand = stood.stand(points)                   # stand(foot, on): where a strut from `foot` toward `on` first meets them
    laid, astray = stood.astray()                 # the built robot's guards, and what each crosses off its own limb

A guard's strut runs from its guard's back toward its segment's tube (`coaxial.graphics.guards.laid`). With no stand a
strut ran on to its tube through every drive and cage between: on the built robot 12 025 triangle pairs of its guards
and its mechanism crossed (`clips.crossed`), 467 with each strut stood on the first part it meets. A cover's flat face
has no corner but at its rim, so the parts are told by points on their faces, not by their corners alone. The rule is the
leg's sketch's (`leg_worn`): on from the foot toward the tube to where the strut first comes within its own radius and a
step of a part.
"""
import numpy as np
from scipy.spatial import KDTree

from machine.body.guards import STRUT_R

#: A mesh's faces are told by points FACE_M apart; a strut's way is walked STAND_M at a time, a step half of that.
FACE_M, STAND_M = 0.004, 0.002


def faced(corners, triangles):
    """A mesh's `corners` (n, 3) and points over the faces of its `triangles` (m, 3) no further than FACE_M apart: each
    triangle's own lattice, as many a side as its longest holds of that."""
    tri = corners[triangles]
    count = np.ceil(np.linalg.norm(tri - np.roll(tri, 1, axis=1), axis=2).max(axis=1) / FACE_M).astype(int)
    out = [corners]
    for n in np.unique(count[count > 1]):
        i, j = (k.ravel() for k in np.meshgrid(np.arange(n + 1), np.arange(n + 1), indexing='ij'))
        u, v = (k[i + j <= n][None, :, None] / n for k in (i, j))
        a, b, c = (tri[count == n][:, None, k] for k in range(3))
        out.append((a + u * (b - a) + v * (c - a)).reshape(-1, 3))
    return np.vstack(out)


def stand(points):
    """A strut's stand (`guards.laid`'s `stands`) among `points` (n, 3), what stands by its segment, in the segment's
    frame: `stand(foot, on)`, the point on the way from `foot` to `on` where the strut first comes within its own radius
    and STAND_M of one of them, `on` where it meets none."""
    tree = KDTree(points)

    def met(foot, on):
        way = np.asarray(on, float) - foot
        long = float(np.linalg.norm(way))
        at = np.arange(STAND_M, long, 0.5 * STAND_M) / max(long, 1e-12)
        near = tree.query(foot + way * at[:, None])[0] < STRUT_R + STAND_M if len(at) else np.zeros(0, bool)
        return foot + way * at[int(np.argmax(near))] if near.any() else on
    return met


def astray():
    """(how many guards the built robot wears, {a guard: {a part of the mechanism off its own limb (`guards.clears`): how many
    triangle pairs of the two cross}}) of the robot standing. A forearm's guard laid clear of all that hung by the arm, the
    hip's drives with it, lay round the outside of them, and 491 pairs a side crossed."""
    from coaxial.graphics import gynoid
    from coaxial.graphics.mecha_worn import HARD
    from machine.body import figure
    from machine.body.guards import clears
    from tools.render import clips
    who = gynoid.Body(dressed=False, plates=True, own_head=True, built=True)
    at, turn = figure.rest()
    placed, triangles = np.asarray(who.pose(figure.stand(), root=(at, np.asarray(turn, float)))[0], float), np.asarray(who.index)
    owner = np.searchsorted(np.asarray(who.spans)[:, 1], triangles[:, 0], side='right')
    parts = {part[0]: (part[1], placed[triangles[owner == k]]) for k, part in enumerate(who.parts)}
    worn, found = {name: at for name, at in parts.items() if name.startswith('guard_')}, {}
    for name, (seg, guard) in worn.items():
        low, high = guard.min(axis=(0, 1)), guard.max(axis=(0, 1))
        for other, (rides, part) in parts.items():
            if not other.startswith(HARD) or rides in clears(seg):
                continue
            near = part[((part.max(axis=1) >= low) & (part.min(axis=1) <= high)).all(axis=1)]
            pairs = clips.crossed([(t, None) for t in guard], [(t, None) for t in near]) if len(near) else 0
            if pairs:
                found.setdefault(name, {})[other] = int(pairs)
    return len(worn), found
