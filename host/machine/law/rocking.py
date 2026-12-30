"""The robot's soles' rock (`rocker`) rendered into the loop's ask: the pitch it asks of each.

    rock, reach = rocking.rocked(y, fr, a, rot, told, legs, beat, stance=stance, dip=dip)    # into the ask `a`
    a[TIPPED] = rocking.pitch_asked(y, fr, eased, level, rock, spring, bears)

Arrays in, arrays out and no branch; `machine.law.impedance` renders with it.
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas
from machine.law import placing, rocker
from machine.law.modal import BEND, CALF, DT, EDGE, GRIP, GROUND, HEELED, KNEE, LOAD, PREFOLD, ROCK, SETTLE, TILT, TILT_RATE, TREAD
from machine.law.stride import HEEL_RAD, LEFT
from machine.stack.wbc import TURN_KD


def rocked(y, fr, a, rot, told, legs, beat, *, stance, dip):
    """((each sole's rock, its rate, its acceleration), how high its heel lets its hip stand): its knee's fold before the
    ground, its heel up, its edge, and its settling written into `a`."""
    (ref, rate, acc), (soles, hips, floors, long), (off, u, stepping) = told, legs, beat
    tip, tipping, tipped = rocker.rocks(ref[ROCK], rate[ROCK], acc[ROCK], fr[TREAD])
    a[PREFOLD], short = rocker.folds(off * (1.0 - u), y[LOAD], fr[KNEE] + a[BEND])
    a[HEELED], flatten, a[EDGE], rounds, reach_h = rocker.heels(
        (blas.mm(soles, rot.T), y[TILT], y[TILT_RATE]), hips, floors, long, short, off,
        tip, stance=stance, stepping=stepping, was=a[HEELED], dt=fr[DT], ground=fr[GROUND], dip=dip,
        grip=np.min(y[GRIP]), calf=fr[CALF])
    a[SETTLE] = np.concatenate([flatten[:, None] * rot[LEFT], blas.mm(rounds, rot)], axis=1).ravel() + placing.closes(y, a)
    return (tip, tipping, tipped), reach_h


def held(rock, cleared):
    """The rock's pitch (its place, rate and acceleration) for each sole as far as it is `cleared` of the floor on its way
    (`landings.on_floor`: 1 with no riser up on it): a swing held for a riser is asked the heel-up pitch a sole leaves
    the floor with (HEEL_RAD, the stride's) till it is clear, then the rock's own. Levelled by its clock, a sole a rise up
    under the hips took the ankle to its stop (-50 deg) 0.149 m up, under the tread's clearance; let off its pitch
    whole it hung 39 to 69 deg heel-up and landed on its toes; held so the told flight is climbed (findings/stairs.md)."""
    tip, tipping, tipped = rock
    return tip + (1.0 - cleared) * (HEEL_RAD - tip), tipping * cleared, tipped * cleared


def pitch_asked(y, fr, eased, level, rock, spring, bears):
    """Each sole's pitch on the rock's own spring (its k and d), from the floor's under the soles that stand; the loop's
    turn law asked for what gives that."""
    (tip, tipping, tipped), (kp, kd), tilt, tilting = rock, spring, y[TILT], y[TILT_RATE]
    return tilt + (eased * (level * tipped + kp * (level * tip + blas.mm(bears, rocker.pitched(fr[GROUND])) - tilt) + rocker.settles(kp, kd) * (level * tipping - tilting))
                   + TURN_KD[1] * tilting) / TURN_KD[0]
