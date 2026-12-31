"""The 700 class helicopter's linkage in motion: each part that moves, as its controls have it.

    moved(controls, head, tail)     # {a part that moves: (its turn (3, 3), how far it goes, m (3,))}, the head and the tail rotor turned so far, rad
    swash(controls)                 # the swashplate: (how far up, m, its slope across and ahead)

`controls` are the sky's: the collective, the cyclic about x and about z, the tail's pitch, each a share of its most. The three servos' horns lift the
standing ring by its balls; the star turns in it with the head and lifts each blade's arm by a link; the grip turns on the spindle. The tail's servo pulls
a rod along the boom; a bell crank slides a collar on the shaft, and that turns the tail's grips by a link each. The head turns from x toward z, a blade
on the right going ahead: clockwise from above, as the class does. The tail rotor's lower blade goes ahead, into the main rotor's wash.

A page poses them a frame, so they are one pass over arrays, `posed`, compiled (`tools.cores.bodied`).
"""
import functools
import math
from typing import Any

from machine import libm
from machine.aircraft.heli_form import form, linkage as lk
from machine.aircraft.so3_step import dot3, mat_mul, rot_x, rot_y, rot_z

#: How many numbers a part is told in: its turn's three rows, how far it goes.
TOLD, TURNED = 12, 9
#: The way (x, z) a blade points as a whole cyclic pitches it most: a blade is highest behind for a nose let down and on the right for a roll away from there,
#: and pitched `linkage.LAG` before that.
LETS, ROLLS = ((libm.cos(at - lk.LAG), libm.sin(at - lk.LAG)) for at in (-0.5 * math.pi, 0.0))


def _to(turn, at):
    """The place `at` turned."""
    return turn[:, 0] * at[0] + turn[:, 1] * at[1] + turn[:, 2] * at[2]


def _put(move, at):
    """The place `at` as a part that is moved so carries it."""
    return _to(move[0], at) + move[1]


def _pinned(turn, at, up: Any = 0.0):
    """(the `turn` about the place `at`, moved `up` besides), as a part is moved by."""
    return turn, at - _to(turn, at) + up


def _strung(a, b, p, q):
    """A bar whose ends `a` and `b` go to `p` and `q`: each place of it as far as its share of the way between them."""
    import numpy as np
    way = b - a
    each = ((q - p) - way) / dot3(way, way)
    return np.eye(3) + each[:, None] * way[None, :], p - a - each * dot3(way, a)


def _asked(lets, rolls):
    """The way (x, z) a blade points as the cyclic pitches it most, as long as the share of it asked, one at the most."""
    import numpy as np
    x, z = lets * LETS[0] + rolls * ROLLS[0], lets * LETS[1] + rolls * ROLLS[1]
    size = np.maximum(1.0, np.sqrt(x * x + z * z))
    return x / size, z / size


def swash(controls):
    """The swashplate's height over where it stands level, m, and its slope across and ahead: what lifts the star's balls, which lead their blades, as
    their arms are asked."""
    x, z = _asked(controls[1], controls[2])
    (across, ahead), lift = form.SWASH.star, lk.ARM.z * libm.sin(lk.CYCLIC)
    square = across * across + ahead * ahead
    return lk.ARM.z * libm.sin(controls[0] * lk.COLLECTIVE), (lift * (x * across - z * ahead) / square, lift * (x * ahead + z * across) / square)


def _tilt(slope):
    """The turn that lays the level at `slope`: known(Rodrigues' formula)."""
    import numpy as np
    long = np.sqrt(1.0 + slope[0] * slope[0] + slope[1] * slope[1])
    x, y, z = -slope[0] / long, 1.0 / long, -slope[1] / long
    share = 1.0 / (1.0 + y)
    return np.stack([np.stack([1.0 - x * x * share, x, -x * z * share]), np.stack([-x, y, -z]), np.stack([-x * z * share, z, 1.0 - z * z * share])])


def _servos(ring):
    """The three servos' horns and rods, the standing ring moved by `ring`."""
    import numpy as np
    out, shaft = {}, np.array((0.0, form.SERVOS.foot + lk.SHAFT_UP * form.SERVO.up, form.SERVOS.horn))
    for bearing in form.SERVOS.bearings:
        placed, ball = rot_y(math.radians(bearing)), np.array(lk.ring_ball(bearing))
        rise = _put(ring, ball) - ball
        turned = lk.hand(bearing) * libm.arcsin(np.clip(rise[1] / lk.HORN, -1.0, 1.0))
        horn = _pinned(mat_mul(mat_mul(placed, rot_z(turned)), placed.T), _to(placed, shaft))
        foot, head = (_to(placed, np.array(end)) for end in lk.rod(bearing))
        out['horn %.0f' % bearing], out['rod %.0f' % bearing] = horn, _strung(foot, head, _put(horn, foot), head + rise)
    return out


def _head(controls, head, ring):
    """What turns with the mast, turned `head`: the star in the `ring`, the hub, the grips with their arms and blades, the links."""
    import numpy as np
    turned, still, (x, z) = rot_y(-head), np.zeros(3), _asked(controls[1], controls[2])
    star = mat_mul(ring[0], turned), ring[1]
    out = {'swash star': star, **dict.fromkeys(('mast', 'hub', 'hub sleeves', 'spindle', 'hub bolt'), (turned, still))}
    for word, side in lk.SIDES.items():
        pitch = controls[0] * lk.COLLECTIVE + lk.CYCLIC * side * (x * libm.cos(head) + z * libm.sin(head))
        grip = _pinned(rot_x(-side * pitch), np.array((0.0, form.DISC, 0.0)))
        held = mat_mul(turned, grip[0]), _to(turned, grip[1])
        low, high = np.array(lk.star_ball(side)), np.array(lk.arm_ball(side))
        link = _strung(low, high, _to(turned.T, _put(star, low)), _put(grip, high))
        out.update(dict.fromkeys(('%s %s' % (name, word) for name in ('grip', 'grip bearings', 'arm', 'blade bolt', 'blade')), held))
        out['link ' + word] = mat_mul(turned, link[0]), _to(turned, link[1])
    return out


def _tail(asked, tail):
    """The tail's linkage at the share `asked` of its pitch, its rotor turned `tail`."""
    import numpy as np
    turned, slid = rot_x(-tail), -lk.TAIL_LINK * libm.sin(asked * lk.TAIL)
    hub, collar = np.array(form.TAIL), np.stack([slid, 0.0, 0.0])
    out = {'tail hub': _pinned(turned, hub), 'tail slider': _pinned(turned, hub, collar)}
    for word, side in lk.SIDES.items():
        grip = _pinned(rot_y(-side * asked * lk.TAIL), hub)
        near, far = (np.array(end) for end in lk.tail_balls(side))
        link = _strung(near, far, _put(grip, near), far + collar)
        out.update(dict.fromkeys(('%s %s' % (name, word) for name in ('tail grip', 'tail blade')), _pinned(mat_mul(turned, grip[0]), hub)))
        out['tail link ' + word] = mat_mul(turned, link[0]), hub - _to(turned, hub) + _to(turned, link[1])
    crank = _pinned(rot_y(libm.arcsin(-slid / lk.PIN[1])), np.array((form.TAIL.x + lk.PIN[0], form.TAIL.y, form.TAIL.z + lk.PIN[1])))
    ball, on_horn = (np.array(end) for end in lk.tail_rod())
    pulled = _put(crank, ball)[2] - ball[2]
    horn = _pinned(rot_x(-libm.arcsin(pulled / lk.TAIL_HORN)), np.array(lk.TAIL_SHAFT))
    out.update({'bell crank': crank, 'tail horn': horn, 'tail rod': _strung(ball, on_horn, _put(crank, ball), _put(horn, on_horn))})
    return out


def _parts(controls, head, tail):
    """{a part that moves: how it is moved}."""
    import numpy as np
    up, slope = swash(controls)
    ring = _pinned(_tilt(slope), np.array((0.0, form.SWASH.y, 0.0)), np.stack([0.0, up, 0.0]))
    return {'swashplate': ring, 'swash bearing': ring, 'swash ball': (rot_y(-head), np.stack([0.0, up, 0.0])), **_servos(ring), **_head(controls, head, ring), **_tail(controls[3], tail)}


def posed(told, out):
    """Every part that moves laid in `out`, TOLD numbers each, for the four controls, the head's turn and the tail rotor's `told`."""
    for k, (turn, at) in enumerate(_parts(told[0:4], told[4], told[5]).values()):
        out[TOLD * k:TOLD * k + TURNED], out[TOLD * k + TURNED:TOLD * (k + 1)] = turn.reshape(TURNED), at


@functools.cache
def _laid():
    """(what the pass is told in, what it lays, `posed` compiled, {a part: its turn and its way in that})."""
    import numpy as np
    from tools.cores import bodied
    told = np.zeros(6)
    names = tuple(_parts(told[0:4], told[4], told[5]))
    out = np.zeros(TOLD * len(names))
    at = {name: (out[TOLD * k:TOLD * k + TURNED].reshape(3, 3), out[TOLD * k + TURNED:TOLD * (k + 1)]) for k, name in enumerate(names)}
    return told, out, bodied.on_args(posed, 'heli_linked', (0, 1)), at


def moved(controls, head=0.0, tail=0.0):
    """Every part that moves, as it stands: in the same arrays each time, written anew."""
    told, out, pose, at = _laid()
    told[0:4], told[4], told[5] = controls, head, tail
    pose(told, out)
    return at


def ahead():
    """The C the parts are moved by built and held now: moved once as a page is laid and not again, it was under way for ever, and the terminal would not start."""
    told, out, pose, _at = _laid()
    pose.wait(told, out)
