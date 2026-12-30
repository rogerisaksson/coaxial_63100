"""The 700 class helicopter's two eyes in its nose: the crafts' own ball and the mount it stands on.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material or what it weighs, kg)}, looking straight ahead of the mount
    room()                   # what of the canopy's nose the ball stands in

The gimbal is every craft's (`gimbal_eyes`). A helicopter leans ahead as it flies level, so here it is mounted up by as much: then its cameras look
level in the middle of their turns, and have as far to go either way. The mount is a plate on the ends of the deck's walls, a seat for the roll's motor
on it, so that the ball goes in under the packs; the bubble lies round it on a soft ring and goes off ahead over the ball: nothing of the eyes hangs in it, no wire goes to it.
"""
import math

from machine.aircraft.heli_form import form
from tools.render import cad_shapes as hs, fasteners, gimbal_eyes, heli_canopy, heli_frame, honeycombs

#: The mount's plate: how thick, its play to the deck over it; the soft ring round it; its windows: how many, how far out, their radius, mm.
PLATE, UNDER, SOFT, WINDOWS = 3.0, 1.0, 1.2, (6, 23.0, 6.5)
#: The roll's motor's seat: how much broader than that, how far back in the plate it is rooted, mm.
SEAT, ROOTED = 2.0, 9.0
#: The inks and what a maker says they weigh, kg: the ball's prints, a camera, the motors and what each carries.
INKS = {'case': hs.PRINT, 'black': hs.BLADE, 'steel': hs.STEEL, 'lens': (28, 44, 84), 'lit': (70, 220, 255), 'smoke': (18, 22, 30)}
KG = {'ball': 0.010, 'eye face': 0.002, 'eye barrels': 0.014, 'eye lenses': 0.0005, 'eye lit': 0.0005, 'eye tilt': 0.010, 'visor': 0.003, 'eye base': 0.018, 'eye post': 0.014, 'eye yoke': 0.007}


def middle():
    """The ball's middle, mm."""
    return 0.0, *hs.mm(form.BALL[1:3])


def _eye(name):
    """A piece of the crafts' eyes at the ball's place, turned up with its mount."""
    return hs.turned(gimbal_eyes.laid(*middle()[1:])[name][2], middle(), math.degrees(form.BALL.up))


def _on_line(far):
    """The place on the ball's line `far` ahead of its middle, mm."""
    (up, on), _square = hs.leant(far, math.degrees(form.BALL.up))
    _x, y, z = middle()
    return 0.0, y + up, z + on


def _back():
    """Where along the mount's plate's back stands, mm."""
    return heli_frame.WALLED[1]


def _ringed(within, near, far):
    """The canopy's inside `within` mm in from its skin, from `near` to `far` along it."""
    import cadquery as cq
    import numpy as np
    z = np.array((near, far)) / hs.MM
    ring = heli_canopy.corners(z, within / hs.MM)
    return cq.Workplane('XY').add(honeycombs.cq_loft(np.concatenate([ring, np.broadcast_to(z[:, None, None], (*ring.shape[:2], 1))], 2)))


def led():
    """Where the eyes' lead comes out of their roll's motor: at its rim, on the right."""
    _x, y, z = _on_line(0.5 * (gimbal_eyes.FOOT + gimbal_eyes.FRONT))
    return gimbal_eyes.MOTORS[0] - 1.0, y, z


def _screws_at():
    return [(side * heli_frame.mount_out(), up) for side in hs.SIDES for up in heli_frame.MOUNT_AT]


def _beneath():
    """All under the deck."""
    return hs.block((-hs.ALL, hs.ALL), (0.0, hs.mm(form.TRAY.foot) - UNDER), (0.0, hs.ALL))


def _mount():
    """The mount: its plate on the walls' ends, windows in that, the seat for the roll's motor."""
    back, (_x, y, _z) = _back(), _on_line(gimbal_eyes.FOOT)
    out = _ringed(hs.mm(form.EDGE) + SOFT, back, back + PLATE).intersect(_beneath())
    many, far, r = WINDOWS
    for k in range(many):
        a = math.tau * k / many
        x, up = far * math.cos(a), y + far * math.sin(a)
        out = out.cut(hs.bar((x, up, 0.0), (x, up, hs.ALL), r))
    seat = hs.bar(_on_line(gimbal_eyes.FOOT - ROOTED), _on_line(gimbal_eyes.FOOT), gimbal_eyes.MOTORS[0] + SEAT)
    out = out.union(seat.intersect(hs.block((-hs.ALL, hs.ALL), (0.0, hs.ALL), (back, hs.ALL))))
    for x, up in _screws_at():
        out = out.cut(hs.bar((x, up, 0.0), (x, up, hs.ALL), fasteners.PASSED[3]))
    return out


def _soft():
    """The soft ring round the mount that the bubble lies on."""
    back, skin = _back(), hs.mm(form.EDGE)
    return _ringed(skin, back, back + PLATE).cut(_ringed(skin + SOFT, back - 0.01, back + PLATE + 0.01)).intersect(_beneath())


def _held():
    """The mount's four screws into the walls' ends, and their inserts."""
    back = _back()
    return hs.joined(solid for x, up in _screws_at() for solid in (fasteners.capped((x, up, back + PLATE), (0.0, 0.0, -1.0), 3, PLATE + fasteners.BITES), fasteners.insert((x, up, back), (0.0, 0.0, -1.0), 3)))


def room():
    """The ball and what is left round it: what of the canopy's nose it stands in."""
    return hs.ball(middle(), hs.mm(form.BALL.r + form.ROUND_BALL))


def _pieces():
    """{a piece of the crafts' eyes: (its maker, its ink, what it weighs, kg)}: named here, made as they are asked for."""
    inks = {'ball': 'case', 'eye face': 'black', 'eye lenses': 'lens', 'eye lit': 'lit', 'visor': 'smoke'}
    return {name: (lambda name=name: _eye(name), INKS[inks.get(name, 'steel')], kg) for name, kg in KG.items()}


PARTS = {'eye mount': (_mount, hs.PRINT, 'paht_cf'), 'eye ring': (_soft, hs.SOFT, 'tpu_68d'), 'eye screws': (_held, hs.STEEL, 'steel'), **_pieces()}
