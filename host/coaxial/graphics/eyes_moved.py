"""The joints of a craft's eyes: which piece is on which, and where a sight has them.

    turns, spots = eyes_moved.looked(turn, aim, middle)     # (2, 3, 3) and (2, 3): LOOKS' joints for a frame turned `turn`
"""
import functools

from machine.aircraft import gimbal

#: Which joint a piece is on, out in: it pans, it tilts; the joints.
LOOKING = {**dict.fromkeys(('eye tray', 'eye tilt', 'eye pan horn'), 'pan'),
           **dict.fromkeys(('eye cradle', 'eye tilt horn', 'eye board', 'eye plugs', 'eye chips', 'eye barrels', 'eye lenses', 'eye mask', 'eye lit', 'eye screws'), 'tilt')}
LOOKS = ('pan', 'tilt')
#: The piece that shines by itself: the rings round the two cameras.
LIT = 'eye lit'


@functools.cache
def _room():
    """The turns and the spots `looked` writes, laid once."""
    from coaxial.model.blocks import numpy as np
    return np.zeros((len(LOOKS), 3, 3)), np.zeros((len(LOOKS), 3))


def _moved(turn, at):
    """How far what is turned about `at` lies from where the same turn about the frame's middle has it."""
    ((a, b, c), (d, e, f), (g, h, i)), (x, y, z) = turn, at
    return x - (a * x + b * y + c * z), y - (d * x + e * y + f * z), z - (g * x + h * y + i * z)


def looked(turn, aim, middle):
    """(turns (2, 3, 3), spots (2, 3)) of the joints LOOKS in a frame turned `turn`, its sight at `aim`."""
    turns, spots = _room()
    panned, tilted = gimbal.stages(*gimbal.motors(turn, aim))
    turns[0], turns[1] = panned, tilted
    spots[0], spots[1] = _moved(panned, middle), _moved(tilted, middle)
    return turns, spots
