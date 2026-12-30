"""How a sole rolls: the robot's rock pitches it, a knee folds before its swing, a standing heel rises.

    tip, tipping, tipped = rocker.rocks(rock, rate, acc, tread)    # each sole's pitch as the robot's rock has it
    damped = rocker.settles(kp, kd)                         # a swinging sole's pitch's damping, its landing's
    fold, short = rocker.folds(off, loads, bent)            # a knee's fold before its swing, rad and m
    rocked, flatten, pin, round, reach = rocker.heels(sole, hips, floor, long, short, off, tip, stance=stance, stepping=stepping, was=was, dt=dt, ground=ground, dip=dip, grip=grip, calf=calf)
    level = rocker.pitched(ground)                          # the floor's pitch as the robot's soles take it

Arrays in, arrays out and no branch (tests/test_ortho.py); `machine.law.impedance` renders with it, the
robot's stride's numbers (`machine.law.stride`) its own.
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import libm
from machine.body.figure import ANKLE_H, BALL, SHANK, THIGH
from machine.law.poise import BIG, HALF_M, TINY, clip
from machine.law.softly import TREAD_HEEL, TREAD_TOES
from machine.law.stride import ALONG, EDGE_RAD, FLAT_K, FOLD_RAD, HEEL_RAD, HEEL_RAD_S, HEEL_UP, LIMBS, ROCK_RAD, UP
from machine.stack.wbc import CONTACT_K


def rocks(rock, rate, acc, tread=0.0):
    """Each sole's pitch as the robot's rock has it, rad, its rate and its acceleration: its heel up
    behind the robot, its toes up ahead (`rock` the robot's rock's reference, `rate`, `acc` its own); as softly as it
    is told to `tread`, a share, its toes down ahead instead, that meet the floor first."""
    side = np.sign(LIMBS * rock)
    heel = ROCK_RAD * (1.0 + HEEL_UP * side - tread * TREAD_TOES * np.maximum(-side, 0.0))
    return heel * LIMBS * rock, heel * LIMBS * rate, heel * LIMBS * acc


def settles(kp, kd):
    """A swinging sole's pitch's damping, 1/s: its rock's own (`kd`), no less over the root of its stiffness (`kp`)
    than the swing's place's spring is damped near its landing (`stride.goes`: 6 over the time left squared, damped
    4 over it - 4/sqrt(6) of the root). On 101's `damping global 65` alone (0.49 of critical) a swinging sole came
    down turning 1.27 rad/s, landed at up to 4.4 of the robot's weight, both soles down 34 ms, and the robot tipped
    past 8 deg in 7 of 13 laid turnings; its rock damped as at rest, 0.51 rad/s, 2.0 and 80 ms, in none."""
    return np.maximum(kd, 4.0 / np.sqrt(6.0) * np.sqrt(kp))


def folds(off, loads, bent):
    """A knee's fold before its swing, rad, and what it shortens its leg by, m (2 each): its
    stride has the sole off and its load leaves it - none of the robot's soles' loads on it, all of
    FOLD_RAD. `bent` the robot's knees' bend standing, rad. Before its swing alone (`off` less the swing's
    share done): at the swing's end its sole lands, and the fold leaked there bent the robot's landing knee
    37-39 deg, a woman's 0-12."""
    fold = FOLD_RAD * off * (1.0 - loads / np.maximum(loads.sum(), TINY))
    return fold, (THIGH + SHANK) * (libm.cos(0.5 * bent) - libm.cos(0.5 * (bent + fold)))


def heels(sole, hips, floor, long, short, off, tip, *, stance, stepping, was, dt, ground, dip, grip=1.0, calf=0.0):
    """A standing sole's turn about the edge it stands on, striding: (the heel's rise asked,
    rad; its turn's acceleration, rad/s^2; how far it stands on an edge, 1 its ball and -1 its
    heel; its middle's acceleration round that edge, the robot's way's frame (2, 3); the hip's height over
    the floor its leg reaches with its heel so, m - `vault.vaults` holds the robot's hip there). Flat; or, its
    stride `off` it, over its ball as far as the robot's rock has its heel up (`tip`); or as far as
    its leg's length asks, the robot's hip ahead of its ball - the heel's rise that lets the leg,
    `long` m less what its knee's fold shortens it (`short`), reach the robot's hip `dip` m under
    where it stood over a sole (`stride.dips`; held there the robot's straight leg reaches 0.26 m ahead at most, the robot's
    step 0.5 m whatever its drive; held where the other leg lands straight instead, a long step's
    compass, its hip came down 1 cm early in each stance and its landing knee bent 28 deg for
    23, its march at 1.3 Hz fell). Flat till it left, a sole 25 cm behind the robot had the robot's
    hips 4 cm down as the other landed, on a knee at 36 deg. `sole` each sole's (place in the robot's way's
    frame (2, 3), pitch, its rate); `hips` each hip's place along; `was` the rise asked the pass before, `dt`
    s ago. A sole's pitch is read against the floor's under it (`ground`, each's): flat on a 10 deg ramp, read as
    on its heel, a sole's box was its heel's line and the robot fell 1.9 m up it. As far as the `calf` behind eases, a share, a heel comes up as
    its leg's length asks alone, and slower: sent up with the rock as the other sole came down, 26 deg at 4 rad/s, it threw the robot up at 0.24 m/s between its steps."""
    place, tilt, tilting = sole
    spoke = np.stack([libm.sin(tilt), 0.0 * tilt, libm.cos(tilt)], axis=1)
    inward = np.stack([libm.cos(tilt), 0.0 * tilt, -libm.sin(tilt)], axis=1)
    ball = (place + HALF_M * inward)[:, [ALONG, UP]]
    hip = hips - ball[:, 0]
    high = floor + ANKLE_H + long - dip - ball[:, 1]
    lever = libm.hypot(hip * BALL - high * ANKLE_H, hip * ANKLE_H + high * BALL)
    heel_max = HEEL_RAD * (0.0625 + (1.0 - 0.0625) * clip((grip - 0.25) / 0.25, 0.0, 1.0))
    need = clip(libm.arctan2(-(hip * ANKLE_H + high * BALL), hip * BALL - high * ANKLE_H) + libm.arccos(clip(
        (libm.sq(long - short) - hip * hip - high * high - BALL * BALL - ANKLE_H * ANKLE_H) / (2.0 * lever),
        -1.0, 1.0)),
        0.0, heel_max) * clip(hip / BALL, 0.0, 1.0)
    rocked, lean = np.maximum(off * (1.0 - calf) * np.maximum(tip, 0.0), need), tilt - pitched(ground)
    flatten = stepping * stance * (FLAT_K * (rocked - lean)
                                   + CONTACT_K * clip((rocked - was) / dt, -HEEL_RAD_S, HEEL_RAD_S * (1.0 - calf * TREAD_HEEL)))
    edge = np.sign(lean + BIG * rocked)
    # the hip's height over the floor the leg reaches with its heel up as its length needs: the asked height while
    # the heel can give it, the rocker's past HEEL_RAD - held to the asked height, a woman's heel capped, the hold
    # was never met; with the rock's heel, the hold lifted a crouch asked 0.25 (text 102) to 0.15
    reach = (ball[:, 1] - floor + BALL * libm.sin(need) + ANKLE_H * libm.cos(need)
             + np.sqrt(np.maximum(libm.sq(long - short) - libm.sq(hip + BALL * libm.cos(need) - ANKLE_H * libm.sin(need)), 0.0)))
    return (rocked, flatten, stepping * stance * edge * clip(np.maximum(np.abs(lean), rocked) / EDGE_RAD, 0.0, 1.0),
            (edge * HALF_M)[:, None] * (flatten[:, None] * spoke + (tilting * tilting)[:, None] * inward), reach)


def pitched(ground):
    """The floor's pitch as the robot's soles take it, rad: under half EDGE_RAD level, past it all of
    it - a level floor read 0.003 to 0.006 rad as the robot's soft soles pressed it, and the robot's pelvis
    rolled 4.96 deg where 5.05."""
    return ground * clip((np.abs(ground) - 0.5 * EDGE_RAD) / (0.5 * EDGE_RAD), 0.0, 1.0)
