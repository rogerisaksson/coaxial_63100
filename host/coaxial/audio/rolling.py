"""A craft's wheels as they are heard to roll: by their own measures, over a road, under a body.

    gear = rolling.geared(((0.0268, 0.0188, 0.45), (0.0268, 0.0188, 0.45), (0.0198, 0.0158, 0.1)), newton=19.6)    # each wheel's radius, width, m, and what of the weight it bears
    gear = rolling.geared(wheels, newton, tyre=rolling.FOAM, ground=rolling.ASPHALT, body=rolling.HOLLOW)            # a `Gear` (`sound.Hub.gear`)
"""
import math
from typing import NamedTuple

from tools.cores.sound_rolled import Gear, Wheel


class Tyre(NamedTuple):

    """What a wheel is shod with: how stiff that is, Pa, how thick, a share of the wheel's radius, and how far out of round, a share of its sound once a turn and twice."""

    stiff_pa: float
    thick: float
    out: float
    twice: float


class Ground(NamedTuple):

    """What is rolled on: how far apart its stones lie, m, how much nearer or further one is and how much higher, shares; its grain, m, how much of that there is beside a stone and what of it comes as one does."""

    stone_m: float
    strewn: float
    oddly: float
    grain_m: float
    finer: float
    hugs: float


#: A model's foam wheel and a rubber one; assumed: dense EVA's stiffness and a hard rubber's.
FOAM, RUBBER = Tyre(5.8e6, 0.35, 0.27, 0.1), Tyre(12e6, 0.25, 0.2, 0.08)
#: A runway's asphalt of 11 mm stone in its binder, packed; a rougher road's 16; a hard smooth floor.
ASPHALT, COARSE, SMOOTH = Ground(0.011, 0.6, 0.45, 5e-4, 0.065, 0.75), Ground(0.016, 0.6, 0.55, 5e-4, 0.065, 0.75), Ground(0.004, 0.8, 0.5, 5e-4, 0.03, 0.3)
#: A hollow 3D plane's body as its wheels strike it, (Hz, one over its Q, how loud): its fuselage's two, that what lies loose in it rings too, its legs', its tail's, then its skin's. As three filmed ring.
HOLLOW = ((370.0, 0.11, 0.51), (590.0, 0.12, 0.53), (220.0, 0.2, 1.0), (885.0, 0.08, 0.76), (1900.0, 0.6, 0.77), (6400.0, 0.45, 0.6))
#: A box's -3 dB, by its length; two poles', by theirs: a wheel's patch is heard as those.
BOXED, POLES = 0.443, 0.644


def patch_m(newton, radius, wide, tyre):
    """How long a wheel's patch on the ground is under `newton`: a bed of its tyre, pressed in by a round one."""
    return 2.0 * (1.5 * newton * radius * tyre.thick * radius / (wide * tyre.stiff_pa)) ** (1.0 / 3.0)


def wheel(radius, wide, bears, newton, *, tyre=None, ground=None):
    """One `radius` m large and `wide` m, that bears so much of a craft's `newton`."""
    tyre, ground = tyre or FOAM, ground or ASPHALT
    evens = 1.0 / math.sqrt(max(1.0, wide / ground.stone_m))            # by how many stones lie under it side by side, each its own
    return Wheel(1.0 / (math.tau * radius), BOXED / POLES / patch_m(bears * newton, radius, wide, tyre), ground.oddly * evens, bears * (ground.stone_m / ASPHALT.stone_m) ** 2 * evens)    # its leg is as stiff as it bears


def geared(wheels, newton, *, tyre=FOAM, ground=ASPHALT, body=HOLLOW):
    """The `Gear` of a craft of `newton` on `wheels` (radius, m, width, m, its share of the weight)."""
    return Gear(tuple(wheel(radius, wide, bears, newton, tyre=tyre, ground=ground) for radius, wide, bears in wheels),
                (ground.stone_m, ground.strewn, BOXED / ground.grain_m, ground.finer, ground.hugs, tyre.out, tyre.twice), body)
