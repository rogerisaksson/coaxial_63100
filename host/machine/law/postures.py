"""The posture asked of the robot's stack, its legs as what bears the robot holds them.

    posed = postures.poses(a, y, fr, posture, bend, arms, reaches, folds, knees, w)     # `modal.given`'s
    legs = postures.seat(y, fr, pose)                                                   # as a seat holds them
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.body.figure import SHANK, THIGH
from machine.law.modal import (BEND, BORNE, CHAIN, ELBOWED, FLEX, HEADED, HEADING, PREFOLD, REACHED, ROLLED, ROT, SOLE, STANCE,
                               SWUNG, TILT, TIPPED, VSOLE, WANT, legs, pitched)
from machine.law.poise import clip
from machine.law.stride import LEFT, UP
from machine.texts import ortho

#: The seat's row among what bears the robot (`ortho.MANIFOLDS`).
ISCHIAL = ortho.MANIFOLDS.index('ischial')
#: How far ahead a sole's place is read by its speed as the swing one clears the standing one, s; the trunk's lean back
#: asked (`modal.WANT`) that lays the robot on its back, from none of it to all of it, rad; and the pelvis's turn asked
#: (`modal.HEADED`) that turns the robot, lain so, a quarter round, rad.
SOLE_LEAD_S, DORSAL_LO, DORSAL_HI, DORSAL_HEAD_SPAN = 0.05, 0.35, 0.85, 0.6


def _turned(yaw, pitch, roll):
    """Quaternions (n, 4): a turn about up, then a pitch about the left, then a roll about
    the way on, rad."""
    (cy, cp, cr), (sy, sp, sr) = libm.cos(0.5 * np.stack([yaw, pitch, roll])), libm.sin(0.5 * np.stack([yaw, pitch, roll]))
    return np.stack([cy * cp * cr + sy * sp * sr, cy * sp * cr + sy * cp * sr,
                     sy * cp * cr - cy * sp * sr, cy * cp * sr - sy * sp * cr], axis=1)


def seat(y, fr, pose):
    """Each leg's hip pitch, knee and ankle (2, 3), rad, as a seat holds them: the knee from the hip's
    chord to the ankle (`modal.legs`, `pose`'s column kept on the knee itself), the sole at its pitch `y[TILT]`
    (`seated.legs`), the hip off the robot's pelvis's pitch (`modal.pitched`)."""
    rot = fr[ROT].reshape(3, 3)
    leg, long, _ = legs(y, rot)
    knee = libm.arccos(clip((long * long - SHANK * SHANK - THIGH * THIGH) / (2.0 * SHANK * THIGH), -1.0, 1.0))
    high = np.sqrt(leg[:, UP] * leg[:, UP] + leg[:, LEFT] * leg[:, LEFT])
    behind = np.sqrt(np.maximum(long * long - high * high, 0.0))
    lean = libm.arctan2(-behind, high) + libm.arctan2(THIGH * libm.sin(knee), SHANK + THIGH * libm.cos(knee))
    return np.stack([FLEX[0] * (knee - lean + pitched(y, rot)[0]), pose[CHAIN[:, 1]],
                     FLEX[2] * (lean - y[TILT])], axis=1)


def poses(a, y, fr, posture, bend, arms, reaches, folds, knees, w, clear=0.0):
    """(each sole's place asked as it swings (2, 3), the robot's posture (driven), its turns (pelvis,
    trunk) and a swinging sole's quaternion (2, 4)) of `a`, the stack's ask's arithmetic
    (`modal.given`): `posture` its driven joints standing, rad; `bend` how each goes with its knees'
    (`bends.crouch`), `arms` with its arms' swing (`bends.swing`), `reaches` with their reach (`bends.reach`),
    `folds` with their fold (`bends.fold`); `knees` each knee's index among them; `w` what bears it
    (`latent.MANIFOLDED`). The robot's legs as it holds them: the robot's soles, its side and its back
    each hip on a line with its ankle - the crouch's column -, a seat its thigh (`seat`); a leg let go on the same, an
    open chain (`machine.moves.emancipation`): hung with its thigh level, on the floor its foot pressed the robot's
    pelvis up off it. A palm told to bear its arm a column."""
    soles, speeds = y[SOLE].reshape(2, 3), y[VSOLE].reshape(2, 3)
    # aside across the robot's way, the coronal plane its track is kept in (`:tarsal-coronal`, a swing's
    # circumduction 0): across its pelvis's own yaw, 18 deg into a swing with its soles 0.29-0.52 m apart along,
    # a standing sole 0.18-0.21 m aside read 0.085 and the swinging one was pushed 31 mm out, to land 0.15 m
    # aside for 0.08 aimed - its walk's leap stood 57 of 100 starts on the coaxial calf, 97 on the stock's
    lat = fr[ROT].reshape(3, 3)[LEFT]
    signs = np.array([1.0, -1.0])
    dl = signs * blas.mm(soles + SOLE_LEAD_S * speeds - soles[::-1], lat)
    sw_at = soles + (a[STANCE][::-1] * signs * np.maximum(clear - dl, 0.0))[:, None] * lat
    pose = posture + bend * a[BEND] + arms * a[SWUNG] + reaches * a[REACHED] + folds * a[ELBOWED]
    pose[list(knees)] += a[STANCE] * a[PREFOLD]
    pose[CHAIN] += w[ISCHIAL] * (seat(y, fr, pose) - pose[CHAIN])
    dorsal = a[BORNE] * clip((-a[WANT][1] - DORSAL_LO) / (DORSAL_HI - DORSAL_LO), 0.0, 1.0)
    headed = (1.0 - dorsal) * a[HEADED] + dorsal * (0.5 * np.pi / DORSAL_HEAD_SPAN) * a[HEADED][0]
    rolled = (1.0 - dorsal) * a[ROLLED] * (libm.sq(libm.cos(headed)))
    turns = _turned(fr[HEADING] + headed, a[WANT], rolled)
    tips = _turned(fr[HEADING] + 0.0 * a[TIPPED], a[TIPPED], 0.0 * a[TIPPED])
    return sw_at, pose, turns, tips
