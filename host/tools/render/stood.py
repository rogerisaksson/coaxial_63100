"""A strut's stand among the parts it passes: the first it meets.

    stand = stood.stand(points)                   # stand(foot, on): where a strut from `foot` toward `on` first meets
                                                  # `points`, its parts' faces told by them (`shapes.faced`)
    worn = stood.worn()                           # the built robot's guards: what each crosses, how far its name's plate stands off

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

#: A strut's way is walked STAND_M at a time, a step half of that; the name's plate is what the trunk wears behind over
#: BLADES_M up its frame, m.
STAND_M, BLADES_M = 0.002, 0.2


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


def _crossed(parts, hard):
    """{a guard of `parts` {name: triangles}: {a part of the mechanism, named from `hard` on: how many triangle pairs cross}}."""
    from tools.render import clips
    out = {}
    for name in (n for n in parts if n.startswith('guard_')):
        low, high = parts[name].min(axis=(0, 1)), parts[name].max(axis=(0, 1))
        for other in (n for n in parts if n.startswith(hard)):
            near = parts[other][((parts[other].max(axis=1) >= low) & (parts[other].min(axis=1) <= high)).all(axis=1)]
            pairs = clips.crossed([(t, None) for t in parts[name]], [(t, None) for t in near]) if len(near) else 0
            if pairs:
                out.setdefault(name, {})[other] = int(pairs)
    return out


def worn():
    """{'laid': how many guards the built robot wears, 'crossed': {a guard: {a part of the mechanism: the triangle pairs of the
    two that cross}}, 'behind': how far behind the mechanism it covers its name's plate stands, m}, the robot standing. A
    forearm's guard laid clear of the hip's drives the arm hangs by lay round the outside of them, 491 pairs a side; a cup's rim
    cut the corner of its chest's drive; a back's guard laid on the bust's reach stood 49 mm behind."""
    from coaxial.graphics import gynoid
    from coaxial.graphics.mecha_worn import HARD
    from machine.body import figure
    who = gynoid.Body(dressed=False, plates=True, own_head=True, built=True)
    at, turn = figure.rest()
    placed, triangles = np.asarray(who.pose(figure.stand(), root=(at, np.asarray(turn, float)))[0], float), np.asarray(who.index)
    owner = np.searchsorted(np.asarray(who.spans)[:, 1], triangles[:, 0], side='right')
    parts = {part[0]: placed[triangles[owner == k]] for k, part in enumerate(who.parts)}
    spot, frame = (np.asarray(v, float) for v in figure.frames(figure.stand(), at, turn)['torso'])
    trunk, mechanism = ((tris.reshape(-1, 3) - spot) @ frame for tris in (
        parts['guard_torso'], np.vstack([tris for name, tris in parts.items() if name.startswith(HARD)])))
    back = trunk[(trunk[:, 2] < 0.0) & (trunk[:, 1] > BLADES_M)]
    under = ((mechanism >= back.min(axis=0)) & (mechanism <= back.max(axis=0)))[:, :2].all(axis=1)
    return {'laid': sum(name.startswith('guard_') for name in parts), 'crossed': _crossed(parts, HARD),
            'behind': float(mechanism[under, 2].min() - back[:, 2].min())}
