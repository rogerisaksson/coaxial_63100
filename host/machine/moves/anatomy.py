"""The robot's moves' anatomy: each joint driven as its phase says, its trunk held by its hips.

A move the robot's joints play (`machine.process.joints.MOVES`) is its tables of phases over the robot's parts and
the senses that end them; how a part goes is this module's (HELD .. LEAST), the same for each move - the robot's
way out of a bed over its end, the robot's scoot on the floor, its moves whose phases end by what the
robot senses (`machine.moves.bedexit`, `scoot`, `sensed`) drive it through it, the scoot's strokes setting
its goals and rates. In C: wbc_anatomy.c, bit for bit.

    goal = anatomy.aimed(how, goal, x)                          # the goal it goes to: LEAST no straighter than x
    x = anatomy.driven(how, goal, rate, x, q, start, a, dt)   # each joint's command a pass on, deg
    x, v = anatomy.eased(how, goal, rate, x, v, ramp, arrive, dt)   # .. its speed carried, up to its rate and in to its goal
    x = anatomy.held(x, gain, pitch, trunk, dt, lo, hi)        # the robot's hips holding its trunk's pitch
"""
import functools
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas

#: Seated hip abduction, shoulder flexion and spine pitch (deg) for hands resting on mid-thighs.
THIGH_HIP_YAW_DEG, THIGH_SHOULDER_DEG, THIGH_SPINE_DEG = 12.0, -8.0, -4.0

#: How a part goes: held where it is; blended over its phase from where it began; to its goal at its rate (deg/s);
#: the robot's sensed angle and its goal past it; drawn toward its goal from the robot's sensed angle by its rate
#: (deg) at most, yielding past it; to its goal at its rate but no straighter than it is.
HELD, BLEND, RATE, FOLLOW, TOWARD, LEAST = 0.0, 1.0, 2.0, 3.0, 4.0, 5.0
#: The least speed whose ramp a joint takes, deg/s: held, one that still moves stops within it.
SLOWEST = 30.0
#: Bisection and golden-section brackets (deg) and iteration count for posture geometry solves.
HEAD_BRACKET_DEG, ELBOW_BRACKET_DEG, SEARCH_ITERS = (-95.0, -70.0), (40.0, 85.0), 40


def aimed(how, goal, x):
    """Each joint's goal as it goes (deg): held, where its command `x` is; LEAST's no straighter than that, the larger of
    the two."""
    return np.where(how == LEAST, np.maximum(x, goal), np.where(how == HELD, x, goal))


def driven(how, goal, rate, x, q, start, a, *, dt):
    """Each joint's command `dt` s on (deg): `how` it goes (HELD .. LEAST), its `goal` and `rate`, its command `x`,
    the robot's sensed angle `q`, where its phase began `start`, `a` of its phase's way."""
    reach = rate * dt
    goal = aimed(how, goal, x)
    return np.where(how == BLEND, start + a * (goal - start),
                    np.where((how == RATE) | (how == LEAST), x + np.clip(goal - x, -reach, reach),
                             np.where(how == FOLLOW, q + goal,
                                      np.where(how == TOWARD, q + np.clip(goal - q, 0.0, rate), x))))


def eased(how, goal, rate, x, v, ramp, arrive, *, dt):
    """(each joint's command `dt` s on, deg, its speed, deg/s) of one that goes to its `goal` as `driven`'s RATE and LEAST
    do, its speed `v` carried from any phase into the next without a stop: up to its `rate` in `ramp` s, down again by that
    ramp and the last of the way over `arrive` s, so it never passes its goal; held, it comes to a stop."""
    goes = ((how == RATE) | (how == LEAST)) * 1.0
    gain, off = np.maximum(np.maximum(rate, np.abs(v)), SLOWEST) / ramp, goal - x
    last = gain * arrive * arrive
    top = np.minimum(rate, np.sqrt(2.0 * gain * np.maximum(np.abs(off) - 0.5 * last, 0.5 * last)))
    want = goes * np.clip(off / arrive, -top, top)
    v = v + np.clip(want - v, -(gain * dt), gain * dt)
    return x + v * dt, v


def move(name, *numbers):
    """Move `name`'s table as the suite's lisp says it (`defmove`: moves.lisp, scoot.lisp, bed_entry.lisp), given the robot's body's
    `numbers`: {'constants': {name: value}, 'phases': ({'name', 'seconds', 'next', 'goals', 'over', 'trunk',
    ..} ..)}, its keywords ':'-led."""
    from machine.texts import dsp
    return dsp.value([name] + list(numbers), dsp.read(dsp.SUITE))


def held(x, gain, pitch, trunk, dt, lo, hi):
    """`x` (deg), the robot's hips holding its trunk's `pitch` at `trunk` (deg): moved `gain` deg/s a deg of
    its error, within [`lo`, `hi`]."""
    return np.clip(x + gain * (pitch - trunk) * dt, lo, hi)


@functools.cache
def _on_thighs_rad():
    from machine.body import figure
    hands = tuple((seg, r, np.asarray(a, float), np.asarray(c, float))
                  for seg, r, a, c in figure.BODY if seg in ('hand', 'fingers'))
    thighs = tuple((r, np.asarray(a, float), np.asarray(c, float))
                   for seg, r, a, c in figure.BODY if seg == 'thigh')
    pel_y = figure.SEAT_R - figure.SEAT_Y

    def seat_low(hip_deg):
        pose = dict(figure.stand(), left_hip=hip_deg, left_knee=90.0, left_hip_yaw=THIGH_HIP_YAW_DEG)
        tp, tR = figure.frames(pose, (0.0, pel_y, 0.0), figure.IDENT)['left_thigh']
        tp_v, tR_m = np.asarray(tp, float), np.asarray(tR, float)
        return min(float((tp_v + blas.mm(tR_m, p))[1] - r) for r, a, b in thighs[:1] for p in (a, b))

    h_lo, h_hi = HEAD_BRACKET_DEG
    for _ in range(SEARCH_ITERS):
        mid = 0.5 * (h_lo + h_hi)
        h_lo, h_hi = (mid, h_hi) if seat_low(mid) > 0.0 else (h_lo, mid)
    deg = dict(figure.stand(), left_hip=0.5 * (h_lo + h_hi), left_knee=90.0,
               left_hip_yaw=THIGH_HIP_YAW_DEG, left_shoulder=THIGH_SHOULDER_DEG, spine=THIGH_SPINE_DEG)

    def gap(el_deg):
        deg['left_elbow'] = el_deg
        fr = figure.frames(deg, (0.0, pel_y, 0.0), figure.IDENT)
        tp, tR = fr['left_thigh']
        tp_v, tR_m = np.asarray(tp, float), np.asarray(tR, float)
        tw = [(tr, tp_v + blas.mm(tR_m, ta0), tp_v + blas.mm(tR_m, tb0)) for tr, ta0, tb0 in thighs]
        best = math.inf
        for seg, hr, ha0, hb0 in hands:
            sp, sR = fr['left_' + seg]
            sp_v, sR_m = np.asarray(sp, float), np.asarray(sR, float)
            for frac in (0.0, 0.5, 1.0):
                pt = sp_v + blas.mm(sR_m, ha0 + frac * (hb0 - ha0))
                for tr, ta, tb in tw:
                    u = tb - ta
                    t = float(np.clip(blas.mm(pt - ta, u) / blas.mm(u, u), 0.0, 1.0))
                    best = min(best, float(blas.norm(pt - (ta + t * u)) - hr - tr))
        return best

    # Deepest hand-to-thigh contact on the flat-seat resting thigh (golden-section minimum in [40, 85] deg).
    phi = 0.5 * (math.sqrt(5.0) - 1.0)
    lo, hi = ELBOW_BRACKET_DEG
    a, b = hi - phi * (hi - lo), lo + phi * (hi - lo)
    fa, fb = gap(a), gap(b)
    for _ in range(SEARCH_ITERS):
        if fa < fb:
            hi, b, fb = b, a, fa
            a = hi - phi * (hi - lo)
            fa = gap(a)
        else:
            lo, a, fa = a, b, fb
            b = lo + phi * (hi - lo)
            fb = gap(b)
    el_deg = 0.5 * (lo + hi)
    return math.radians(THIGH_SHOULDER_DEG), math.radians(el_deg), math.radians(THIGH_HIP_YAW_DEG)


def on_thighs(modes=None, trunk=0.0):
    """(shoulder, elbow, hip_yaw) in rad, or arm modes with hip_yaw in rad given `modes`, resting the
    robot's hands lightly on top of its abducted mid-thighs while seated upright (`figure.BODY`) - its trunk
    pitched `trunk` rad forward, its upper arms as they hang sat upright, not swung with its trunk: a human sitting
    down keeps them within 20 deg of plumb while the trunk leans 45, the hands coming onto the thighs."""
    shoulder, elbow, hip_yaw = _on_thighs_rad()
    if modes is None:
        return shoulder + trunk, elbow, hip_yaw
    from machine.body import figure
    stand_elbow = math.radians(figure.stand()['left_elbow'])
    return (shoulder + trunk) / modes['mode_arm_reach'][0], (elbow - stand_elbow) / modes['mode_arm_fold'][0], hip_yaw
