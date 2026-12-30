"""The heliquad's joints: what of it moves, about what, and how far.

    kind, k = heliquad_moved.moves('lever2')               # which joint a piece is on, and whose rotor's; None for one that stands
    rows = heliquad_moved.rows()                           # every joint: (kind, rotor[, blade])
    turns, spots = heliquad_moved.placed(turned, pitches)  # where they are, a motor's turn and a pitch a rotor, rad: x' = turn x + spot, m

One closed chain from the servo to the blade, as `tools.render.heliquad_head` builds it: the horn turns and draws its rod along the arm,
the rod turns the lever over the housing, the lever's fork lifts the slider along the shaft, the slider lifts the cross and its links, and
they turn the grips, each about its own blade's line. Every stage is solved for the rods between them, that are as long as they were built:
none is a line drawn by hand. A motor turns its bell, its shaft and its pinion; the belt turns the rotor's pulley, its shaft, its hub, its
cross, its links and its grips, twice as slow, and the two rollers it runs on. All of it is told by the plant alone: the angle each
motor stands at and the pitch its servo holds. All the joints are reckoned at once, in C (`tools.cores.bodied`).
"""
import functools
import math

from coaxial.graphics.eyes_moved import LOOKING
from machine import libm
from machine.aircraft import heliquad_form as form

M = 1e-3
#: Which joint a piece's name, less its rotor's number, puts it on: a piece not here stands still in the craft.
JOINTS = {'can': 'motor', 'spindle': 'motor', 'pinion': 'motor', 'magnet cap': 'motor', 'magnet': 'motor', 'pulley': 'rotor', 'shaft': 'rotor', 'hub': 'rotor', 'spider': 'cross', 'slider': 'slider',
          'lever': 'lever', 'lever pins': 'lever', 'rod': 'rod', 'rod ends': 'rod', 'pin': 'rod', 'servo horn': 'horn', 'roller fixed': 'fixed', 'roller sprung': 'sprung'}
#: The joints a rotor has once, and those it has a blade.
ONCE, EACH = ('motor', 'rotor', 'cross', 'slider', 'lever', 'rod', 'horn', 'fixed', 'sprung'), ('grip', 'blade', 'link')
#: ... and the pieces on each of those.
PIECES = {'grip': ('grip', 'bolt'), 'blade': ('blade', 'tip'), 'link': ('link',)}


def moves(name):
    """(the joint a piece `name` is on, its rotor), or None for one that stands; a joint of the eyes' is no rotor's: 0."""
    if name in LOOKING:
        return LOOKING[name], 0
    kind = JOINTS.get(name[:-1])
    return (kind, int(name[-1])) if kind and name[-1].isdigit() else None


def rows():
    """Every joint of the craft, as `placed` answers them: (its kind, its rotor[, its blade])."""
    rotors, blades = range(len(form.ROTORS)), range(form.BLADES)
    return [(kind, k) for kind in ONCE for k in rotors] + [(kind, k, j) for kind in EACH for k in rotors for j in blades]


@functools.cache
def _frames():
    """What the rotors' joints stand on, m and units in the craft's axes, each (3, a rotor each): {'hub' its shaft's foot on its arm's line, 'up' its
    shaft's way, 'out' along its arm, 'across' the third of them, 'way' it turns, 'side', 'pivot' the lever's, 'near' and 'far' the rod's two
    ends at rest, 'rest' its way there, 'horn' the servo's spline}."""
    from coaxial.model.blocks import numpy as np
    from tools.render import heliquad_housing as housing, heliquad_knot as knot, heliquad_parts as parts
    side, end, ahead = (np.array([row[n] for row in form.ROTORS]) for n in (1, 2, 3))
    lean, flat, along = math.radians(form.CANT_DEG), np.zeros(len(side)), form.hub_z(end, ahead)
    up, aside = knot.ROD_AT
    out = {'side': side, 'way': form.way(side, end), 'out': np.stack([side, flat, flat]), 'up': np.stack([flat, flat + math.cos(lean), -end * math.sin(lean)]),
           'hub': M * np.stack([side * form.HUB_X, flat + form.BOOM_Y, along])}
    out['across'] = np.cross(out['out'], out['up'], axis=0)
    (x, y), rod_y = housing.LEVER, housing.ROD_Y
    out['pivot'] = out['hub'] + M * (x * out['out'] + y * out['up'])
    out['far'] = out['hub'] + M * (x * out['out'] + rod_y * out['up'])
    out['near'] = M * np.stack([side * knot.SERVO_X, flat + form.BOOM_Y + up, along + end * aside])
    out['rest'] = (out['far'] - out['near']) / np.sqrt(np.sum((out['far'] - out['near']) ** 2, 0))
    out['horn'] = out['near'] + np.array([[0.0], [M * parts.HORN], [0.0]])
    return out


@functools.cache
def _bladed():
    """(the way out along each blade at rest, its link's ball at rest), (3, a rotor each, a blade each)."""
    from coaxial.model.blocks import numpy as np
    from tools.render import heliquad_head as head, heliquad_solid as solid
    f = _frames()
    set_ = np.radians([solid.SET_DEG[row[0]] for row in form.ROTORS])
    turn = set_[:, None] + f['way'][:, None] * math.tau * np.arange(form.BLADES) / form.BLADES
    along = np.array([[1.0], [0.0], [0.0]])                                # where a blade along x goes, its rotor turned a quarter on
    out = np.cos(turn) * along[:, :, None] + np.sin(turn) * np.cross(f['up'], along, axis=0)[:, :, None]
    nose = f['way'][None, :, None] * np.cross(f['up'][:, :, None], out, axis=0)
    disc = f['hub'] + M * form.DISC * f['up']
    return out, disc[:, :, None] + M * (head.EAR[0] * out + head.EAR[1] * nose - head.LINK * f['up'][:, :, None])


@functools.cache
def _laid():
    """The joints as they stand (`rows`), (3, a joint each): {'axis' each turns about - the rod's is its chain's -, 'point' on it, 'up' its rotor's shaft, 'hub' that's
    foot, 'lifted' what a metre of the slider moves it, 'carried' (a joint each) 1 where its rotor carries it round}."""
    from coaxial.model.blocks import numpy as np
    f, (outs, balls) = _frames(), _bladed()
    many, flat = len(form.ROTORS), 0.0 * f['up']
    each = {name: np.repeat(f[name], form.BLADES, 1) for name in ('up', 'hub')}
    disc, (back, high) = each['hub'] + M * form.DISC * each['up'], form.ROLLER_AT
    ahead, spline = flat + np.array([[0.0], [0.0], [1.0]]), np.stack([flat[0], flat[0], f['side']])
    fixed, sprung = (f['hub'] + M * (which * f['way'] * high * f['across'] - back * f['out']) for which in (-1.0, 1.0))
    out_, ball = (v.reshape(3, -1) for v in (outs, balls))
    axis = {'motor': ahead, 'lever': f['across'], 'rod': flat, 'horn': spline, 'grip': out_, 'blade': out_, 'link': out_}
    point = {'motor': flat + np.array([[0.0], [M * form.BOOM_Y], [0.0]]), 'lever': f['pivot'], 'rod': f['near'], 'horn': f['horn'], 'fixed': fixed, 'sprung': sprung,
             'grip': disc, 'blade': disc, 'link': ball}
    lifted, carried = ('cross', 'slider', 'link'), ('rotor', 'cross', *EACH)

    def whole(told, name):
        """Every joint's, those `told` by kind, the rest the rotor's own `name`."""
        return np.concatenate([told.get(kind, f[name] if kind in ONCE else each[name]) for kind in (*ONCE, *EACH)], 1)
    ones = {kind: np.full((1, many if kind in ONCE else many * form.BLADES), float(kind in carried)) for kind in (*ONCE, *EACH)}
    lifts = {kind: (0.0 if kind not in lifted else 1.0) * (f['up'] if kind in ONCE else each['up']) for kind in (*ONCE, *EACH)}
    return {'axis': whole(axis, 'up'), 'point': whole(point, 'hub'), 'up': whole({}, 'up'), 'hub': whole({}, 'hub'), 'lifted': whole(lifts, 'up'), 'carried': whole(ones, 'up')[0]}


@functools.cache
def _measures():
    """The linkage's lengths, m: the grip's ear and its link, how far the lever's pivot is in and how far over the rod, the horn's; the rod's squared, and the rollers' turns a turn of the rotor."""
    from tools.render import heliquad_head as head, heliquad_housing as housing, heliquad_parts as parts
    f = _frames()
    return (M * head.EAR[1], M * head.LINK, -M * housing.LEVER[0], M * (housing.LEVER[1] - housing.ROD_Y), M * parts.HORN,
            float(((f['far'] - f['near']) ** 2).sum(0)[0]), form.pulley(form.TEETH[1]) / form.ROLLER_R)


def _about(axis, angle):
    """The turns by `angle` about the unit `axis` (3, n): three rows of three (n,)."""
    x, y, z = axis[0], axis[1], axis[2]
    c, s = libm.cos(angle), libm.sin(angle)
    k = 1.0 - c
    return ((c + k * x * x, k * x * y - s * z, k * x * z + s * y), (k * x * y + s * z, c + k * y * y, k * y * z - s * x), (k * x * z - s * y, k * y * z + s * x, c + k * z * z))


def _on(turn, v):
    """What `turn` makes of the points `v`, three (n,) each."""
    return [row[0] * v[0] + row[1] * v[1] + row[2] * v[2] for row in turn]


def linked(pitches, f, lengths):
    """How far each stage has gone for blades pitched `pitches`, rad, a rotor each: (m the slider is up the shaft; rad the links lean; rad the lever about its pivot; rad the horn
    about its spline; the rod's two ends, near and far, (3, n) m). Each is the one place the next rod's length allows; `f` is `_frames`', `lengths` `_measures`'."""
    import numpy as np
    ear, link, into, drop, arm, long2, _rolls = lengths
    aside = ear * (1.0 - libm.cos(pitches))                                 # the ear goes round, the ball under it straight up
    slider = ear * libm.sin(pitches) + link - np.sqrt(link * link - aside * aside)
    lever = libm.arcsin(np.clip(slider / into, -1.0, 1.0))
    far = f['pivot'] + drop * (libm.sin(lever) * f['out'] - libm.cos(lever) * f['up'])
    off = far - f['horn']                                                   # the horn's pin is the rod's length from there
    along, high = f['side'] * off[0], off[1]
    held = (off[0] * off[0] + off[1] * off[1] + off[2] * off[2] + arm * arm - long2) / (2.0 * arm)
    horn = libm.arctan2(high, along) + libm.arcsin(np.clip(held / libm.hypot(along, high), -1.0, 1.0))
    near = f['horn'] + arm * np.stack([f['side'] * libm.sin(horn), -libm.cos(horn), 0.0 * horn])
    return slider, libm.arcsin(np.clip(aside / link, -1.0, 1.0)), lever, horn, near, far


def _leant(near, far, rest):
    """(the axis (3, n), the angle) the rod has turned about from its way at `rest` to the one from `near` to `far`."""
    import numpy as np
    way = far - near
    way = way / np.sqrt(way[0] * way[0] + way[1] * way[1] + way[2] * way[2])
    over = np.stack([rest[1] * way[2] - rest[2] * way[1], rest[2] * way[0] - rest[0] * way[2], rest[0] * way[1] - rest[1] * way[0]])
    size = np.sqrt(over[0] * over[0] + over[1] * over[1] + over[2] * over[2])
    return over / np.maximum(size, 1e-12), libm.arcsin(np.minimum(size, 1.0))


def _placed_np(turned, pitches, f, laid, lengths):
    """(turns (n, 3, 3), spots (n, 3)) of every joint (`rows`), the motors `turned` rad on and the blades pitched `pitches` rad, a rotor each."""
    import numpy as np
    slider, links, lever, horn, near, far = linked(pitches, f, lengths)
    leant, lean = _leant(near, far, f['rest'])
    about, still, flat = f['way'] * turned / form.gear(), 0.0 * turned, 0.0 * near

    def every(once, each):
        """A number a rotor for each of ONCE and EACH, as the joints lie."""
        return np.concatenate([*once, *(np.stack([v] * form.BLADES, 1).reshape(-1) for v in each)])
    rolls = -about * lengths[-1]
    angle = every((f['side'] * turned, still, still, still, lever, lean, horn, rolls, rolls), (f['way'] * pitches, f['way'] * pitches, f['way'] * links))
    before, after = ONCE.index('rod'), len(ONCE) - ONCE.index('rod') - 1 + form.BLADES * len(EACH)

    def rod(v):
        """`v` (3, a rotor each) where the rods are among the joints, nothing elsewhere."""
        return np.concatenate([flat] * before + [v] + [flat] * after, 1)
    own = _about(laid['axis'] + rod(leant), angle)
    moved = laid['point'] + laid['lifted'] * every((slider,) * len(ONCE), (slider,) * len(EACH)) + rod(near - f['near']) - laid['hub']
    back = _on(own, laid['point'])
    head = _about(laid['up'], laid['carried'] * every((about,) * len(ONCE), (about,) * len(EACH)))
    spot = _on(head, [moved[k] - back[k] for k in range(3)])
    columns = [_on(head, [row[k] for row in own]) for k in range(3)]
    return (np.stack([np.stack([columns[k][row] for k in range(3)], 1) for row in range(3)], 1),
            np.stack([laid['hub'][k] + spot[k] for k in range(3)], 1))


@functools.cache
def _compiled():
    """`_placed_np` compiled on the motors' turns and the pitches it is told, and those two's own room."""
    from coaxial.model.blocks import numpy as np
    from tools.cores import bodied
    return bodied.on_args(_placed_np, 'heliquad_placed', (0, 1)), np.zeros(len(form.ROTORS)), np.zeros(len(form.ROTORS))


def placed(turned, pitches):
    """(turns (n, 3, 3), spots (n, 3)) of the joints `rows`, the motors `turned` rad on and the blades pitched `pitches` rad, a rotor each: a piece
    at rest at x is at turn x + spot."""
    fn, turns, pitched = _compiled()
    turns[:], pitched[:] = turned, pitches
    return fn(turns, pitched, _frames(), _laid(), _measures())
