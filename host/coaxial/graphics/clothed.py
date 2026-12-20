"""The bare robot in a likeness's clothes: what a garment girds is not drawn, nothing stands out of it."""
import math

from coaxial.graphics import mechanism
from coaxial.graphics.lit import PAINTED, UNDER, WOVEN
from coaxial.graphics.shapes import turn_about
from machine.body import figure

#: What of a likeness is worn in the place of the robot's own: its head, its hands.
WORN = ('like_head', 'like_hair', 'like_fall', 'like_left_hand', 'like_right_hand', 'skin_neck')

#: Under its clothes: about a segment's bone - a limb's from its joint to the next's, the
#: trunk's the upright - cloth within REACH_M of it in UNDER_OF of SIDES ways round, told in
#: slabs BIN_M along it from SPAN_M before its joint, a slab with its two neighbours. What a
#: garment girds is not drawn: a triangle all in it, and one across its end with a corner
#: outside its cloth - a guard wider than its sleeve, a drum wider than its collar; what is
#: left across its end is a garment's layer further (`lit.UNDER`). Drawn a layer further 40 mm
#: within a garment's end, a guard stood through its sleeve at a shoulder: no layer holds what
#: stands 30 mm past the cloth. Told by the cloth before a corner, a shin's plate stood
#: through jeans whose leg lay 30 mm behind the shank: how far out a corner stands is nothing
#: to whether its limb is in a garment.
SIDES, UNDER_OF, REACH_M, BIN_M, SPAN_M, WITHIN_M = 8, 6, 0.25, 0.02, 1.0, 0.004
#: A garment's corner under another's (`lit.UNDER`) is tucked TUCK_M toward its segment's bone:
#: jeans under a tee's hem, as wide as the hem, stood out of it at a hip bent.
#: The share of z in a bone's way from which the ways round it are laid by x.
UPRIGHT = 0.9
TUCK_M = 0.012
_SEGMENTS = frozenset(seg[0] for seg in figure.SEGMENTS)


def _frame(part):
    """Whether `part` is one another hangs on or is posed by - a segment, a stage, a crank, a
    rod, a rod's end -: kept, drawn or not."""
    return part[0] in _SEGMENTS or part[0] in figure.STAGES or part[1] == '*' or part[0].startswith('end_')


def at_rest(parts_, pose_fn=None):
    """({name: (turn, spot)}, [(turn, spot)] a part's each) of `parts_` at rest, the first at the
    origin: each on its parent by its offset and its rest turn, those posed a frame at a time
    ('*') as they are laid at rest (`mechanism.posed` or `pose_fn`)."""
    from coaxial.model.blocks import numpy as np
    placed = {}
    for name, parent, _joints, offset, rest, _mesh in parts_:
        if parent == '*':
            continue
        above, at = placed[parent] if parent else (np.eye(3), np.zeros(3))
        placed[name] = (above @ turn_about('z', rest) if rest else above, at + above @ np.asarray(offset, float))
    frames = [placed.get(part[0]) if part[1] != '*' else None for part in parts_]
    if pose_fn is not None:
        pose_fn(parts_, placed, frames)
    else:
        mechanism.posed(parts_, placed, {}, frames)
    return placed, frames


def _bones(placed):
    """{segment: (its joint, its bone's way)} at rest, `placed` {name: (turn, spot)}: a limb's
    bone from its joint to the next's; a hand's, a foot's and what hangs on them their limb's
    on; the trunk's the upright."""
    from coaxial.model.blocks import numpy as np
    kids, out = {}, {}
    for name, parent, *_rest in figure.SEGMENTS:
        kids.setdefault(parent, []).append(name)
    for name, parent, *_rest in figure.SEGMENTS:
        on = [kid for kid in kids.get(name, ()) if kids.get(kid)]
        if not name.startswith(('left_', 'right_')):
            way = np.array([0.0, 1.0, 0.0])
        elif on:
            way = placed[on[0]][1] - placed[name][1]
            way = way / np.linalg.norm(way)
        else:
            way = out[parent][1]
        out[name] = (placed[name][1], way)
    return out


def _girt(cover, bones, beside):
    """{segment: told}: about each bone of `bones` (`_bones`), slabs BIN_M thick from SPAN_M
    before its joint, girt where the cover (`cover`, its points (m, 3)) stands within REACH_M
    of the bone in UNDER_OF of SIDES ways round - a slab with its two neighbours where
    `beside`. `told(points)` is, a point's each, (whether its slab is girt, how far inside the
    cover's least reach its way it stands, m)."""
    from coaxial.model.blocks import numpy as np
    out, n = {}, int(2.0 * SPAN_M / BIN_M)
    for seg, (joint, way) in bones.items():
        aside = np.cross(way, (0.0, 0.0, 1.0) if abs(way[2]) < UPRIGHT else (1.0, 0.0, 0.0))
        aside /= np.linalg.norm(aside)

        def laid(points, joint=joint, way=way, aside=aside, ahead=np.cross(way, aside)):
            off = points - joint
            t, x, z = off @ way, off @ aside, off @ ahead
            return (np.clip((t + SPAN_M) / BIN_M, 0, n - 1).astype(int),
                    np.floor(np.arctan2(z, x) / (2.0 * math.pi) * SIDES).astype(int) % SIDES, np.hypot(x, z), np.abs(t) < SPAN_M)
        slab, side, reach, on = laid(cover)
        on &= (reach < REACH_M) & (reach > WITHIN_M)
        least = np.full((n, SIDES), np.inf)
        np.minimum.at(least, (slab[on], side[on]), reach[on])
        seen = np.pad(np.isfinite(least), ((1, 1), (0, 0)))
        girt = (seen[1:-1] | (seen[:-2] | seen[2:]) & bool(beside)).sum(axis=1) >= UNDER_OF

        def told(points, laid=laid, girt=girt, least=least):
            slab, side, reach, _on = laid(points)
            return girt[slab], least[slab, side] - reach
        out[seg] = told
    return out


def _rides(part, segs, turned, up):
    """The segment of `segs` {segment: the one over it} a part moves with: a crank, a pin, a rod along the one over that
    its joint turns (`turned` {joint: segment}), None for none; another's the one its stages hang on (`up`)."""
    seg = part[0]
    if part[1] == '*':
        return segs.get(turned.get(seg.split('_', 1)[1], ''))
    while seg not in segs:
        seg = up[seg]
    return seg


def _points(cloth):
    """A garment's points, of `cloth` [(corners in the world, triangles)]: its corners, its edges' middles and its
    triangles' - closer than a slab."""
    from coaxial.model.blocks import numpy as np
    return np.vstack([np.vstack([at[tri].mean(axis=1), *(at[tri[:, [i, j]]].mean(axis=1) for i, j in ((0, 1), (1, 2), (2, 0))), at])
                      for at, tri in cloth])


def _under(parts_, cloth, pose_fn=None):
    """`parts_` with what of them is under the garments `cloth` (parts) seen to: at rest a corner
    is under where cloth girds its segment's bone there (`_girt`) - a triangle all under is
    not drawn, nor one with a corner under and outside the cloth; what is left of a triangle
    across a garment's end is a garment's layer further (`lit.UNDER`). A part with nothing
    left to draw is gone, but a frame another hangs on or
    is posed by - a segment, a stage, a crank, a rod, a rod's end. What the robot wears of a
    likeness (WORN) is over all."""
    from coaxial.model.blocks import numpy as np
    segs = {seg[0]: seg[1] for seg in figure.SEGMENTS}
    turned = {joint: seg[0] for seg in figure.SEGMENTS for joint, *_rest in seg[2]}
    placed, frames = at_rest(parts_ + cloth, pose_fn=pose_fn)

    def stood(k, part):
        turn, spot = frames[k]
        return part[5][0] @ turn.T + spot
    points = _points([(stood(k, part), part[5][1]) for k, part in enumerate(cloth, len(parts_))])
    up, girt, out = {part[0]: part[1] for part in parts_}, _girt(points, _bones(placed), True), []
    for k, part in enumerate(parts_):
        corners, triangles, uv, worn = part[5]
        seg = _rides(part, segs, turned, up)
        if not len(triangles) or seg not in girt or part[0] in WORN:
            out += [part] if len(triangles) or _frame(part) else []
            continue
        under, inside = girt[seg](stood(k, part))
        gone = under[triangles].all(axis=1) | (under & (inside < 0.0))[triangles].any(axis=1)
        used, index = np.unique(triangles[~gone], return_inverse=True)
        if len(used) or _frame(part):
            flagged = np.where(under & (worn >= PAINTED), worn | UNDER, worn)
            out.append((*part[:5], (corners[used], index.reshape(-1, 3), uv[used], flagged[used])))
    return out


def dressed(parts_, liked, pose_fn=None):
    """`parts_` (`parts`'s) in a likeness's clothes, `liked` its parts (`likeness.worn`'s): of each
    its cloth alone - a part 'like_' and its segment, bent as the likeness's is
    (BLENDS), what of it lies under another garment tucked (TUCK_M) - and of the
    robot what its clothes leave to see (`_under`): an arm past its sleeve's cuff, its neck
    over the collar, a foot under a hem. No cloth is stood through."""
    from coaxial.model.blocks import numpy as np
    cloth = []
    for name, parent, *rest in liked:
        corners, triangles, uv, worn = rest[-1]
        t = triangles[((worn & WOVEN) > 0)[triangles].all(axis=1)]
        if name not in WORN and len(t):
            used, index = np.unique(t, return_inverse=True)
            at, tucked = corners[used].copy(), (worn[used] & UNDER) > 0
            reach = np.hypot(at[tucked, 0], at[tucked, 2])
            at[tucked] *= np.stack([1.0 - TUCK_M / np.maximum(reach, 2.0 * TUCK_M), np.ones(len(reach))], 1)[:, [0, 1, 0]]
            cloth.append((name, parent, (), rest[0], 0.0, (at, index.reshape(-1, 3), uv[used], worn[used])))
    return _under(list(parts_), cloth, pose_fn=pose_fn) + cloth
