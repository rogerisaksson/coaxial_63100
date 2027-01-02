"""The aerobat with half its wing torn off: what is left of it, for its simulator and for its law.

    left = torn.LEFT[1.0]                # the half out along +x stands yet
    left.aside, left.arm, left.off       # where that one lifts and its aileron pushes, and the craft's own middle now, m
    half = torn.Fallen(-1.0, at, turn, vel, spin); half.step(dt); half.at, half.turn      # the one torn off, as it flutters down
"""
import math
from typing import NamedTuple

from machine import libm
from machine.aircraft.aerobat import form
from machine.aircraft.aerobat.airframe import AB_CFG, GRAVITY, HALF_M, INERTIA, MASS_KG, RHO, WING_AREA
from machine.aircraft.helicopter.kit import mat_mul, rot_x

#: What may be lost of it, and how much of its wing and its ailerons is left then.
WING, SHARE = 'wing', 0.5


class Left(NamedTuple):

    """What is left: where its wing lifts and its aileron pushes across its own middle, how far that has moved out, m; its mass, kg, and inertia, kg m^2."""

    aside: float
    arm: float
    off: float
    mass: float
    inertia: tuple[float, float, float]


def _left(side):
    """The craft whose wing stands on its `side`, 1 or -1, alone."""
    (lifts, pushes), lost = form.half_middles(HALF_M / form.HALF), AB_CFG['half_kg']
    mass = MASS_KG - lost
    off = lost * lifts / mass
    (jx, jy, jz), (hx, hy, hz) = INERTIA, AB_CFG['half_kg_m2']
    return Left(side * (lifts - off), side * (pushes - off), side * off, mass, (jx - hx, jy - hy - mass * off * off, jz - hz - mass * off * off))


#: What is left by the side its wing stands on yet.
LEFT = {side: _left(side) for side in (-1.0, 1.0)}
#: How far out a half's middle is, m; what the air holds it back by across itself, 1/m, and along, a share of that.
OUT_M, HOLDS, SLIPS = form.half_middles(HALF_M / form.HALF)[0], RHO * SHARE * WING_AREA / AB_CFG['half_kg'], 0.05
#: How fast it tumbles about its span as it falls, rad/s, as a card does; how high its middle lies then, m.
TUMBLES, LIES_M = 9.0, 0.02
#: How hard the craft is knocked as its spar snaps, N s, assumed, and how long that is told, s.
SNAPS_NS, SNAPS_S = 0.1, 0.02


class Fallen:

    """The half of its wing torn off at its `side`: fluttered down, and on the ground there."""

    def __init__(self, side, at, turn, vel, spin):
        (_wx, wy, wz), out = map(float, spin), side * OUT_M
        self.side, self.lies, self.old, self.turn = side, False, 0.0, tuple(tuple(map(float, row)) for row in turn)
        self.at = tuple(float(p) + out * span for p, (span, _nose, _belly) in zip(at, self.turn))
        self.vel = tuple(float(v) + out * (wz * nose - wy * belly) for v, (_span, nose, belly) in zip(vel, self.turn))

    def step(self, dt):
        """The half `dt` s on."""
        self.old += dt
        if self.lies:
            return
        normal, fast = tuple(belly for _span, _nose, belly in self.turn), math.sqrt(sum(v * v for v in self.vel))
        through = sum(v * n for v, n in zip(self.vel, normal))
        pushed = (-HOLDS * fast * ((1.0 - SLIPS) * through * n + SLIPS * v) for v, n in zip(self.vel, normal))
        self.vel = tuple(v + dt * (a - g) for v, a, g in zip(self.vel, pushed, (0.0, GRAVITY, 0.0)))
        x, y, z = (p + dt * v for p, v in zip(self.at, self.vel))
        self.turn, self.lies = mat_mul(self.turn, rot_x(TUMBLES * dt)), y <= LIES_M
        self.at = x, max(LIES_M, y), z
        if self.lies:
            way = libm.arctan2(self.turn[2][0], self.turn[0][0])
            c, s = libm.cos(way), libm.sin(way)
            self.turn = (c, -s, 0.0), (0.0, 0.0, -1.0), (s, c, 0.0)
