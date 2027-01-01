"""How the robot treads softly: its toes first, the calf behind easing, its weight over evenly.

    have = softly.taken(have, stood, phi, phi_w, turns, calf=calf, dt=dt)     # (2,): how far each sole has taken its load over
    sunk, sinking, sinks = softly.sinks(phi, turns, depth)                    # how far the hip has sunk as a step has it, m, its rate and acceleration
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import libm
from machine.body import gait
from machine.law.poise import TINY, clip

#: Told to tread softly, a sole's toes are down ahead: so much of the rock's pitch less than its toes are up else; it comes down over so much more of its swing; and it lands so much further back, m.
TREAD_TOES, TREAD_FALL_U, TREAD_BACK_M = (gait.table('stride')[k] for k in ('tread_toes', 'tread_fall_u', 'tread_back_m'))
#: Straight ahead on a soft tread: the heel's lift over `stride.HEEL_RAD_S`, a share; how far the hip sinks between steps, m (`sinks`); how a sole's load goes over, a share.
TREAD_HEEL, TREAD_SINK_M, GIVES_S = (gait.table('stride')[k] for k in ('tread_heel', 'tread_sink_m', 'gives_s'))


def taken(have, stood, phi, phi_w, turns, *, calf, dt):
    """How far each sole has taken over the load the other gives it (2,): all of it as it comes down."""
    left_s = clip((-phi_w - phi[::-1]) / np.maximum(turns, TINY), 0.0, GIVES_S)
    return np.maximum(stood * (have + (1.0 - have) * (dt / np.maximum(calf * left_s, dt))), 1.0 * (calf <= 0.0))


def sinks(phi, turns, depth):
    """How far the hip has sunk as a step has it, m, how fast and how that grows (3,)."""
    return depth * np.array([libm.sq(libm.sin(phi)), turns * libm.sin(2.0 * phi), 2.0 * turns * turns * libm.cos(2.0 * phi)])
