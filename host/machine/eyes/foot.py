"""What rises nearest ahead on the robot's lane: its foot the gaze's, and the head's bow to it.

    turned = foot.footing(g, st, head, dt, reach)   # each pass: the foot kept in the gaze's memory, the bow asked (`g['bow']`)
    mine, turned = foot.footed(st, held)            # each look taken: whether it was the foot's, whether the gaze turns

The robot's eyes show its lane from 0.5 m on, their gimbals at their end from 0.4: a stair's first riser 0.3 m before
it stays hidden. The head bowed 10 degrees shows the riser, 20 the lane from 3 cm on (findings/stairs.md). So the
gaze (`machine.eyes.gaze`) looks at the foot of what rises nearest ahead - a riser of the floor its eyes laid
(`machine.eyes.relief`), or what stands there with its foot unseen - and what lies under its eyes' reach its neck
takes: `motion.control` adds the bow to the neck's posture.
"""
import math

from machine.eyes import sightline

#: How far ahead on its lane a riser's foot draws the robot's gaze, m: a stride's reach; the most its head bows to it,
#: rad - 10 deg showed the loft stair's first riser 0.3 m before the robot, 20 its lane from 3 cm on; the bow's time
#: constant, s, and its most rate, rad/s: a nod, a third of a second for the whole of it.
FOOT_M, BOW_RAD, BOW_TAU_S, BOW_RAD_S = 1.0, math.radians(20.0), 0.2, 1.0
#: A veiled foot within this of one the gaze has looked at is that one, m: a look's own scatter along the floor; the
#: feet looked at that are kept, the last.
FOOT_SAME_M, FEET = 0.15, 8


def ahead(g, looked=()):
    """((x, y, z), whether veiled) the foot of what rises nearest ahead on the robot's lane, within FOOT_M of where it
    stands: a riser of the floor its eyes laid (`relief.laid`, `g['floor_feet']`), or what stands there with its foot
    not yet seen (`g['floor_veil']`) and not `looked` at before - the lodge's floor gives the stereo next to no points
    (4 of a lane's 80), so a foot stays veiled however long it is looked at, and the head stayed bowed to a stool's;
    None none."""
    laid, veil = g.get('floor_feet'), g.get('floor_veil')
    if laid is None and veil is None:
        return None
    x, z = float(g['est']['pos'][0]), float(g['est']['pos'][2])
    feet: list[tuple[float, tuple[float, float, float], bool]] = []
    if laid is not None:
        (ax, az, wx, wz), risers, _ends = laid
        here = (x - ax) * wx + (z - az) * wz
        feet = [(along - here, (ax + along * wx, min(low, high), az + along * wz), False)
                for along, low, high in risers if here < along <= here + FOOT_M]
    if veil is None:
        return min(feet)[1:] if feet else None
    vx, vy, vz = veil
    off = math.hypot(vx - x, vz - z)
    if off <= FOOT_M and all(math.hypot(vx - px, vz - pz) > FOOT_SAME_M for px, _py, pz in looked):
        feet.append((off, (vx, vy, vz), True))
    return min(feet)[1:] if feet else None


def footing(g, st, head, dt, reach):
    """The foot ahead (`ahead`) kept as the gaze's (`st['foot']`, `gaze.laid`) while no errand holds its eyes, and the
    bow asked of the robot's neck toward it (`g['bow']`, rad; `motion.control` adds it to the neck's posture): what of
    the foot's bearing from its `head` lies under its eyes' own `reach` down, rad, the head takes, BOW_RAD at most -
    gone again once no foot is near. Whether a foot came or went: the gaze turns."""
    foot = None if st['points'] or st['fix'] is not None else ahead(g, st['feet'])
    turned = (foot is None) != (st['foot'] is None)
    st['foot'], st['footed'] = foot, 0 if turned else st['footed']
    under = -BOW_RAD if foot is None else sightline.bearings(head, foot[0])[1] - reach
    st['bow'] = min(BOW_RAD, max(0.0, st['bow'] + max(-BOW_RAD_S, min(BOW_RAD_S, under / BOW_TAU_S)) * dt))
    g['bow'] = st['bow']
    return turned


def footed(st, held):
    """(whether the look just taken was the foot's (`ahead`), whether the gaze turns after it): `held` looks there,
    `held` where the gaze goes else, in turn - the treads further up are seen over a bowed head by the eyes' own turn.
    A veiled foot is looked at once it has had its `held` looks (`st['feet']`, the last FEET): a riser shows by then,
    and what shows none is no step."""
    if st['foot'] is None:
        return False, False
    was, st['footed'] = st['footed'], (st['footed'] + 1) % (2 * held)
    if st['foot'][1] and st['footed'] == held:
        st['feet'] = (st['feet'] + [st['foot'][0]])[-FEET:]
    return was < held, st['footed'] % held == 0
