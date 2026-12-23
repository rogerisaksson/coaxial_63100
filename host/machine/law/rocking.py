"""The robot's soles' rock (`rocker`) rendered into the loop's ask: the pitch it asks of each.

    rock, reach = rocking.rocked(y, fr, a, rot, told, legs, beat, stance=stance)    # into the ask `a`
    a[TIPPED] = rocking.pitch_asked(y, fr, eased, level, rock, spring, bears)

Arrays in, arrays out and no branch; `machine.law.impedance` renders with it.
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas
from machine.law import rocker
from machine.law.modal import BEND, DT, EDGE, GRIP, GROUND, HEELED, KNEE, LOAD, PREFOLD, ROCK, SETTLE, TILT, TILT_RATE
from machine.law.stride import LEFT
from machine.stack.wbc import TURN_KD


def rocked(y, fr, a, rot, told, legs, beat, *, stance):
    """((each sole's rock, its rate, its acceleration), how high its heel lets its hip stand): its knee's fold before the
    ground, its heel up, its edge, and its settling written into `a`."""
    (ref, rate, acc), (soles, hips, floors, long), (off, u, stepping) = told, legs, beat
    tip, tipping, tipped = rocker.rocks(ref[ROCK], rate[ROCK], acc[ROCK])
    a[PREFOLD], short = rocker.folds(off * (1.0 - u), y[LOAD], fr[KNEE] + a[BEND])
    a[HEELED], flatten, a[EDGE], rounds, reach_h = rocker.heels(
        (blas.mm(soles, rot.T), y[TILT], y[TILT_RATE]), hips, floors, long, short, off,
        tip, stance=stance, stepping=stepping, was=a[HEELED], dt=fr[DT], ground=fr[GROUND],
        grip=np.min(y[GRIP]))
    a[SETTLE] = np.concatenate([flatten[:, None] * rot[LEFT], blas.mm(rounds, rot)], axis=1).ravel()
    return (tip, tipping, tipped), reach_h


def pitch_asked(y, fr, eased, level, rock, spring, bears):
    """Each sole's pitch on the rock's own spring (its k and d), from the floor's under the soles that stand; the loop's
    turn law asked for what gives that."""
    (tip, tipping, tipped), (kp, kd), tilt, tilting = rock, spring, y[TILT], y[TILT_RATE]
    return tilt + (eased * (level * tipped + kp * (level * tip + blas.mm(bears, rocker.pitched(fr[GROUND])) - tilt) + rocker.settles(kp, kd) * (level * tipping - tilting))
                   + TURN_KD[1] * tilting) / TURN_KD[0]
