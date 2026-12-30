"""The robot's arms drawn in beside what it passes: each side's nearest thing along its arm's lane.

    near = beside.sides(centre, half, R, at, along, floor, reach, most)  # [left, right]: the nearest thing aside, m
    beside.drawn(g, s, posture, poise, dt)                               # `posture`, each arm in as its side is near

The kernel's limb retraction (`specialize-with-nullspace-limb-retraction`): a thing within its influence of an arm,
the arm evades it by its shoulder's adduction and its elbow's flexion. The robot's hands hang 0.27 m aside of its middle
and its shoulders turned in pitch alone: at a doorway's post a hand gone by outside it hooked there, wrist and fingers
fixed, and only backing out freed it (`machine.way.caught`). The shoulders' rolls bring the hands in to 0.13 m, the
forearms ahead of the thighs, a side as its own thing is near, as the robot walks ahead and that arm bears nothing.
"""
import functools
import math

from machine import blas, libm
from machine.body import figure
from machine.law import composer
from machine.texts import kernel

#: The kernel's limb retraction's influence, m: a thing that far from an arm draws it none.
INFLUENCE_M = kernel.node('specialize-with-nullspace-limb-retraction', 'limb-retraction')['activation-distance-m']
#: An arm's skin's farthest aside of the robot's middle at rest, m: its fist's.
ASIDE_M = figure.ASIDE + figure.FIST_R
#: The heights an arm's skin spans over the soles, m: from under its fist to its shoulder.
BAND_M = (figure.fist(figure.stand(), *figure.rest())[1] - figure.FIST_R,
          figure.frames(figure.stand(), *figure.rest())['left_upper_arm'][0][1])
#: An arm's lane: from BACK_M behind the robot's middle - its elbow's swing - to where its way has it `wayfinder.AHEAD_S`
#: on, looked across at STATIONS of it, no farther apart than a doorway's post is thick.
BACK_M, STATIONS = 0.15, 7
#: An arm whole in, rad: its shoulder's roll, then its shoulder and its elbow forward, clear of the thigh. Aimed at a
#: post, 12 starts at the right one and 6 at the left: left at rest it was caught in 4 and none, 7 deg in in 3 and none,
#: 10 in 1 and none, 14 in none - and 10 with its forearm as far forward as a doorway's (`wayfinder.poised`: 0.26 and
#: 0.34) in 4 of the left's 6. The shoulder as far forward on its trunk whatever the posture has it (`_in`): 0.13 off a
#: hollow back's rest, its shoulders back of a straight one's, a forearm came 29 mm into the hips and pressed there
#: through the door; and told off the stance's rest for good, the walk - its back straight - reached 6 degrees further.
IN_RAD, REACH_RAD, ELBOW_RAD = math.radians(14.0), 0.13, 0.17
#: Less of the way in than this is none: an arm back at its rest is asked the same bits as one that never left it.
NONE = 1e-4
#: Trunk-slice twist threshold (rad) for omitting forward reach, and `TWIST` share reaching full arm tuck.
_SLICE_REACH_OFF_RAD, _SLICE_TUCK_SHARE = 0.25, 0.7


def sides(centre, half, R, at, along, floor, reach, most):
    """[left, right] m: how far aside of the robot's middle the nearest box stands along its lane - from BACK_M behind
    `at` (x, z) to `reach` ahead of it going `along` (x, z, a unit) -, at a height of the box within BAND_M over `floor`,
    `most` at the farthest; a box across the lane itself is ahead of the robot, no side's. The boxes (centre, half
    sizes, rotations) masked, shapes fixed by theirs: compiled a room's size a part (`machine.law.compiled`)."""
    import numpy as np
    tall = (np.abs(R[:, 1, :]) * half).sum(1)
    meets = (centre[:, 1] - tall - floor <= BAND_M[1]) & (centre[:, 1] + tall - floor >= BAND_M[0])
    y = np.clip(centre[:, 1], floor + BAND_M[0], floor + BAND_M[1])
    o = np.stack([np.full(len(centre), at[0]), y, np.full(len(centre), at[1])], 1)
    here = blas.einsum('kji,kj->ki', R, o - centre)
    ahead = blas.einsum('kji,j->ki', R, np.array([along[0], 0.0, along[1]]))
    d = blas.einsum('kji,j->ki', R, np.array([along[1], 0.0, -along[0]]))
    on = np.arange(STATIONS) * ((reach + BACK_M) / (STATIONS - 1)) - BACK_M
    lo_ = here[None, :, :] + on[:, None, None] * ahead[None, :, :]
    flat = np.abs(d) < 1e-12
    with np.errstate(divide='ignore', invalid='ignore'):
        t1, t2 = (-half - lo_) / d, (half - lo_) / d
    inside = np.abs(lo_) <= half
    enter = np.where(flat, np.where(inside, -np.inf, np.inf), np.minimum(t1, t2)).max(2)
    leave = np.where(flat, np.where(inside, np.inf, -np.inf), np.maximum(t1, t2)).min(2)
    hit = meets & (enter <= leave)
    left = np.where(hit & (enter >= 0.0), enter, most).min(initial=most)
    right = np.where(hit & (leave <= 0.0), -leave, most).min(initial=most)
    return np.stack([left, right])


@functools.cache
def _joints():
    """((roll, pitch, elbow) of the left arm among the driven, the right's)."""
    from machine.stack import rounds
    return tuple(tuple(rounds.DRIVEN.index(side + kind) for kind in ('shoulder_roll', 'shoulder', 'elbow'))
                 for side in ('left_', 'right_'))


@functools.cache
def _parts():
    """The modules a pass reads, imported once: machine.law.schema and machine.way.wayfinder."""
    from machine.law import schema
    from machine.way import wayfinder
    return schema, wayfinder


def _near(g, s, vx):
    """[left, right] 0 to 1: how near each side's thing is along the robot's lane - 1 at its arm's skin, 0 the
    kernel's influence from it."""
    schema, wayfinder = _parts()
    boxes = schema.room(g.get('things', ()))
    if not len(boxes['centre']):
        return 0.0, 0.0
    p = g['inekf']['p'] if g.get('eyes') else g['est']['pos']
    floor = min(float(f['sole'][1]) for f in s['feet']) - float(g['est']['pos'][1]) + float(p[1])
    at, along = g['_beside_at']
    at[0], at[1] = float(p[0]), float(p[2])
    along[0], along[1] = libm.sin(g['heading']), libm.cos(g['heading'])
    left, right = g['sides'](boxes['centre'], boxes['half'], boxes['R'], at, along, floor, vx * wayfinder.AHEAD_S,
                             ASIDE_M + INFLUENCE_M).tolist()
    l_n, r_n = (min(1.0, max(0.0, 1.0 - (aside - ASIDE_M) / INFLUENCE_M)) for aside in (left, right))
    st_p = g.get('_way_poise')
    if not st_p or abs(float(st_p[0])) <= 1e-6:
        return l_n, r_n
    u_sl = min(1.0, abs(float(st_p[0])) / max(_SLICE_TUCK_SHARE * wayfinder.TWIST, 1e-6))
    return max(l_n, u_sl), max(r_n, u_sl)


def laid(g):
    """The robot's arms at their rest on its session `g`: how far in each is, and where its lane is looked for."""
    import numpy as np
    g['_beside'], g['_beside_at'] = [0.0, 0.0], (np.zeros(2), np.zeros(2))


def _pace(g):
    """How fast the robot goes ahead, m/s: as its twist has it, or, its steps placed (`way.flight.asked`), as the twist they were told. By the
    gait's own, none on placed steps, the arms hung out beside the loft stair and the right hand lay on its timber, 39 to 75 N for 2 to 6 s."""
    steps = g.get('climb')
    return float((steps[0] if steps is not None else g.get('twist') or (0.0,))[0])


def _walks(g, _s, _posture, _poise, _dt):
    """Whether the robot goes ahead, or an arm is still on its way back out."""
    return _pace(g) > 0.0 or any(g.get('_beside', ()))


def _in(posture, share, joints, poise, reach_on: bool = True):
    """An arm `share` of the way in on `posture` (rad), its `joints` (roll, pitch, elbow) among the driven: forward by no
    more than the way's poise (reach, elbow, rad) has them by already."""
    roll, shoulder, elbow = joints
    posture[roll] -= IN_RAD * share
    if reach_on:
        posture[shoulder] += max(0.0, (REACH_RAD - posture[shoulder]) * share - poise[0])
    posture[elbow] += max(0.0, ELBOW_RAD * share - poise[1])


def _followed(share, told, k):
    """An arm's share of the way in a pass on toward the `told`, none once it is back out to NONE."""
    share += k * (told - share)
    return share * float(share > NONE or told > 0.0)


@composer.capability(_walks, lambda _g, _s, posture, _poise, _dt: posture)
def drawn(g, s, posture, poise, dt):
    """`posture` (rad, the driven joints) with each arm in as far as its side's thing is near: its shoulder's roll by
    IN_RAD, its shoulder and its elbow forward by REACH_RAD and ELBOW_RAD, less what the way's poise has them forward
    by already (`poise`: reach, elbow, rad)."""
    _schema, wayfinder = _parts()
    st, vx = g['_beside'], _pace(g)
    near = _near(g, s, vx) if vx > 0.0 else (0.0, 0.0)
    (left, right), free, k = _joints(), g['_free_arm'], min(1.0, dt / wayfinder.DOOR_TAU_S)
    st[0] = _followed(st[0], near[0] * float(free[left[1]]), k)
    st[1] = _followed(st[1], near[1] * float(free[right[1]]), k)
    er, st_p = g.get('_errand'), g.get('_way_poise')
    reach_on = not (er is not None and er.get('ajar') and st_p and abs(float(st_p[0])) > _SLICE_REACH_OFF_RAD)
    _in(posture, st[0], left, poise, reach_on)
    _in(posture, st[1], right, poise, reach_on)
    return posture
