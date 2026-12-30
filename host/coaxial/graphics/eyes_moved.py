"""The joints of a craft's eyes: which piece is on which, and where a sight has them.

    turns, spots = eyes_moved.looked(turn, aim, middle)     # (3, 3, 3) and (3, 3): LOOKS' joints for a frame turned `turn`

The pieces are `tools.render.gimbal_eyes`'. The gimbal's motors roll, pan and tilt the ball, each on the last: what the frame turns they turn back, as far as each goes
(`machine.aircraft.gimbal`).
"""
import functools

from machine.aircraft import gimbal

#: Which joint a piece is on, out in: it rolls, it pans, it tilts; the joints.
LOOKING = {'eye post': 'roll', 'eye yoke': 'pan', **dict.fromkeys(('ball', 'eye face', 'eye barrels', 'eye lenses', 'eye lit', 'eye tilt', 'visor'), 'tilt')}
LOOKS = ('roll', 'pan', 'tilt')


@functools.cache
def _room():
    """The turns and the spots `looked` writes, laid once."""
    from coaxial.model.blocks import numpy as np
    return np.zeros((3, 3, 3)), np.zeros((3, 3))


def _moved(turn, at):
    """How far what is turned about the point `at` lies from where the same turn about the frame's middle has it."""
    ((a, b, c), (d, e, f), (g, h, i)), (x, y, z) = turn, at
    return x - (a * x + b * y + c * z), y - (d * x + e * y + f * z), z - (g * x + h * y + i * z)


def looked(turn, aim, middle):
    """(turns (3, 3, 3), spots (3, 3)) of the joints LOOKS in a frame turned `turn` whose sight is `aim` (`gimbal.step`), its three motors as they stand for
    that (`gimbal.motors`); the ball's `middle` in the frame, m. The same two arrays each time, written anew."""
    turns, spots = _room()
    rolled, panned, tilted = gimbal.stages(*gimbal.motors(turn, aim))
    turns[0], turns[1], turns[2] = rolled, panned, tilted
    spots[0], spots[1], spots[2] = _moved(rolled, middle), _moved(panned, middle), _moved(tilted, middle)
    return turns, spots
