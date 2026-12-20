"""The trunk's least air through its travel: what moves apart on it, and its bay off what stands.

    from tools.render import trunk_aired
    got = trunk_aired.aired()    # {(roll, pitch): ((m, a part, the part it passes), the bay's (m, a part, a part))}

`trunk_clamped` draws the trunk's parts and poses them; here each pose's are told as points and the nearest two found:
of the cross, the chest, the cranks and the rods off what stands with the pelvis, of the turned ones off the chest, of
the rods off the drives' rings and levers - and, apart, of the neck's and the head's boards' bay on the spine's tube
(`neck_mount`).
"""
from tools.render import hip_frame as hf
from tools.render import knee_mount as km
from tools.render import trunk_clamped as tc
from tools.render import trunk_laid as tl

#: What touches by design, left out: the pitch pin in the pelvis's eyes, the journals in the chest's
#: rings, a drive's ring in its housing, the pelvis's pins in the rods' eyes.
MATED = ('pitch pin', 'roll journals', 'ring', 'pins')
#: How densely the parts are told, m.
STEP_M = 0.003


def _bay():
    """{part: tris} of the neck's and the head's boards' bay on the chest's tube, the joint's frame, upright."""
    from tools.render import neck_mount as nm
    return {name: [(tri - (0.0, tl.raised(), 0.0), c) for tri, c in tris] for name, tris in nm.still().items()
            if name.startswith('bay')}


def _planted(parts):
    """Named `parts` [(name, tris)] as one tree: (their names, whose each of its points is, the tree)."""
    import numpy as np
    from scipy.spatial import KDTree
    named = [(name, tris) for name, tris in parts if tris]
    cloud = [km.points(tris, STEP_M) for _name, tris in named]
    owner = np.concatenate([np.full(len(p), k) for k, p in enumerate(cloud)])
    return [name for name, _tris in named], owner, KDTree(np.concatenate(cloud))


def _least(mine, others):
    """The nearest two of the named parts `mine` [(name, tris)] and of a tree's (`_planted`): (m, whose, whose)."""
    import numpy as np
    names, owner, tree = others
    best = (1.0, '', '')
    for name, tris in ((n, t) for n, t in mine if t):    # a part nothing is drawn of, none
        d, i = tree.query(km.points(tris, STEP_M))
        k = int(np.argmin(d))
        best = min(best, (float(d[k]), name, names[int(owner[i[k]])]))
    return best


def _posed(roll, pitch, stood, bay):
    """`aired`'s answer at one pose, deg, off what stands (`stood`, a tree) and for the `bay`'s parts."""
    got, chest = tc.posed(roll, pitch), tl.turn(roll, pitch)[1]
    moving = [(link, name, tris) for (link, name), tris in got.items() if link not in ('pelvis', 'hips') and name not in MATED]
    told = [(link + ' ' + name, tris) for link, name, tris in moving]
    turned = [row for row in told if not row[0].startswith('chest ')]
    carried = _planted([row for row in told if row[0].startswith('chest ')])
    ends = _planted([(link + ' ' + name, tris) for (link, name), tris in got.items()
                     if 'crank' in link and name in ('ring', 'lever')])
    rods = [row for row in told if ' rod ' in row[0]]
    return (min(_least(told, stood), _least(turned, carried), _least(rods, ends)),
            _least([(name, hf.put(tris, chest)) for name, tris in bay.items()], stood))


def aired(poses=((-35.0, -30.0), (-35.0, 27.5), (-35.0, 85.0), (0.0, -30.0), (0.0, 27.5), (0.0, 85.0))):
    """{(roll, pitch): ((m, a part, the part it passes), the bay's (m, its part, the part it passes))}: the least
    air at `poses`, deg, between what moves apart - the cross, the chest, the cranks and the rods off what stands
    (the pelvis's, the hips' yaw drives), the cross, the cranks and the rods off the chest's, the rods off the
    drives' rings and levers - and, apart, the bay's on the chest's tube off what stands; the left side's poses
    the right's mirrored."""
    stood = _planted([(link + ' ' + name, tris) for link in ('pelvis', 'hips') for name, tris in tc.links()[link].items()
                      if name not in MATED])
    bay = _bay()
    return {(roll, pitch): _posed(roll, pitch, stood, bay) for roll, pitch in poses}
