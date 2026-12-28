"""The robot's pelvis's turn as it stands, a pelvis's lean off that, and the legs' lean standing.

    turn = tipped.rested(half_cos, half_sin)     # its root's quaternion standing, turned about up
    deg = tipped.leant(turn)                     # how far a pelvis turned so leans off its stance
    deg = tipped.legs_lean()                     # how far the legs lean ahead about the ankles as it stands
"""
import functools
import math

from machine.body import figure
from machine.body.figure import STAND_PELVIS

#: The most the legs are looked to lean ahead for a trunk leant back, deg, and how often that is halved (`legs_lean`).
LEGS_MOST_DEG, HALVINGS = 8.0, 40


def rested(half_cos, half_sin):
    """The robot's root's turn as a unit quaternion (w, x, y, z) standing turned about up by the angle whose half's
    cosine and sine the caller tells - its own math's -, the pelvis tipped as it stands (`rest`)."""
    if not STAND_PELVIS:
        return (half_cos, 0.0, half_sin, 0.0)
    from machine import libm
    c, s = libm.cos(0.5 * math.radians(STAND_PELVIS)), libm.sin(0.5 * math.radians(STAND_PELVIS))
    return (half_cos * c, half_cos * s, half_sin * c, -half_sin * s)    # the turn about up after the tip


def leant(turn):
    """How far a pelvis turned by the unit quaternion `turn` (w, x, y, z) leans off the way it stands (`rested`), deg,
    whatever way it faces."""
    from machine import libm
    w, x, y, z = (float(v) for v in turn)
    tip = math.radians(STAND_PELVIS)
    up = libm.cos(tip) * (1.0 - 2.0 * (x * x + z * z)) - libm.sin(tip) * (2.0 * (y * z - w * x))
    return math.degrees(libm.arccos(max(-1.0, min(1.0, up))))


def mass_ahead(pose, turn):
    """How far ahead of its left ankle the robot's mass stands at `pose`, its pelvis turned `turn`, m."""
    return figure.com(pose, (0.0, 0.0, 0.0), turn)[2] - figure.frames(pose, (0.0, 0.0, 0.0), turn)['left_foot'][0][2]


@functools.cache
def legs_lean():
    """How far the legs stand leant ahead about the ankles, deg: as told (`figure.STOOD_LEGS`), or the hips so far ahead that a trunk
    leant `figure.STAND_BACK` back stands the robot's mass over its soles' middle, where its law holds it; none where the trunk is
    plumb. Laid with its mass where a straight back's laid pose has it, 2 mm ahead of the ankles, the robot leant on 15 mm once set
    down and stood no pose it was told."""
    if figure.STOOD_LEGS is not None:
        return float(figure.STOOD_LEGS)
    if not figure.STAND_BACK:
        return 0.0
    turn = figure.rx(math.radians(STAND_PELVIS)) if STAND_PELVIS else figure.IDENT
    middle, low, high = (figure.BALL - figure.HEEL) / 2.0, 0.0, LEGS_MOST_DEG
    for _halving in range(HALVINGS):
        mid = 0.5 * (low + high)
        low, high = (mid, high) if mass_ahead(figure.stand(1.0, mid), turn) < middle else (low, mid)
    return low
