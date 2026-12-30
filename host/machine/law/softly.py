"""How the robot treads softly: its toes first, the calf behind easing, its weight over evenly.

    have = softly.taken(have, stood, phi, phi_w, turns, calf=calf, dt=dt)     # (2,): how far each sole has taken its load over
    sunk, sinking, sinks = softly.sinks(phi, turns, depth)                    # how far the hip has sunk as a step has it, m, its rate and acceleration

Arrays in, arrays out and no branch (tests/test_ortho.py). How softly is told in the robot's frame (`modal.TREAD`, `modal.CALF`) by where it is and how it
is asked to go (`machine.way.indoors`); the stride (`machine.law.stride`), the soles' roll (`machine.law.rocker`) and the poise go by it.
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import libm
from machine.body import gait
from machine.law.poise import TINY, clip

#: Told to tread softly, a sole's toes are down ahead: so much of the rock's pitch less than its toes are up else; it comes down over so much more of its swing;
#: and it lands so much further back, m: on its toes first it bears ahead of its middle at once, and the robot, braked by that, went 0.1 m/s slower whatever it
#: was asked: asked 0.2 it trod on the spot.
TREAD_TOES, TREAD_FALL_U, TREAD_BACK_M = (gait.table('stride')[k] for k in ('tread_toes', 'tread_fall_u', 'tread_back_m'))
#: Straight ahead the calf behind eases, and it lands no further back: its heel comes up no further than its leg's length asks, that much slower than
#: `stride.HEEL_RAD_S`, a share; the hip sinks so far between two steps, m (`sinks`); and what a sole bears goes over to the other little by little, in no longer
#: than this, s (`taken`).
TREAD_HEEL, TREAD_SINK_M, GIVES_S = (gait.table('stride')[k] for k in ('tread_heel', 'tread_sink_m', 'gives_s'))


def taken(have, stood, phi, phi_w, turns, *, calf, dt):
    """How far each sole has taken over the load the other gives it (2,): all of it as it comes down; or, as far as the `calf` behind eases, none
    as it does (`have` a pass of `dt` s before, `stood` whether it stood then), evenly on till the other's swing begins. The robot's weight went from sole to sole in
    8 ms."""
    left_s = clip((-phi_w - phi[::-1]) / np.maximum(turns, TINY), 0.0, GIVES_S)
    return np.maximum(stood * (have + (1.0 - have) * (dt / np.maximum(calf * left_s, dt))), 1.0 * (calf <= 0.0))


def sinks(phi, turns, depth):
    """How far the hip has sunk as a step has it, m, how fast and how that grows (3,): `depth` midway between two swings, none midway through one."""
    return depth * np.array([libm.sq(libm.sin(phi)), turns * libm.sin(2.0 * phi), 2.0 * turns * turns * libm.cos(2.0 * phi)])
