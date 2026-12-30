"""The robot's transmissions off a joint's axis: ankle rods, the trunk roll's four-bar, spurs, belts.

A rod a four-bar - a crank on its drive, a rigid carbon rod on two ball joints, the heel's horn
-; the ankle a parallel pair (PAIRS), its two drives' rods turning its pitch together and its roll
against each other; the arms' and the toes' toothed belts.

    linkage.lever('left_ankle', 10.0)    # d crank / d joint at 10 deg: the rods' ratio there
    linkage.crank('left_ankle_roll', 10.0)  # a rod's crank's angle from its rest, its ball's
                                         # joint at 10 deg, rad
    linkage.RODS, linkage.BELTS          # {drive's kind: geometry}; linkage.GEARS, ratios

A rod lies in its joint's plane, its drive's segment's frame about the joint: up (y) and ahead (z),
m. The rod's crank's pin is its hub plus its radius (-cos t, sin t); its ball, on the segment the joint
turns, b (-cos beta, sin beta) turned with it; its length theirs at rest, held. The crank's angle
solves that length on the branch its rest lies on - no dead point over the stroke it was laid for.
"""
import functools
import math

from machine import libm
from machine.body import figure, mechatronics

_ROBOT = mechatronics.robot()
_LINK = _ROBOT['linkage']
_SEG_AT = _ROBOT['figure']['segments']

#: Off-axis transmissions read from `[linkage]` in the robot's build (`machine.body.mechatronics`):
#: parallel push-pull carbon rods (`RODS`, `ROD_AT`, `BENDS`, `PAIRS`, `ROLLED`), toothed belts
#: (`BELTS`), spur pairs (`GEARS`), planar four-bars (`PLANAR`), and bevel stages (`BEVELS`).
RODS = {k: ((float(r['up']), float(r['ahead']), float(r['crank_m']), math.radians(float(r['crank_deg'])),
             float(r['ball_m']), math.radians(float(r['ball_deg']))),
            (float(r['stroke'][0]), float(r['stroke'][1])))
        for k, r in _LINK['rods'].items()}
ROD_AT = {k: (str(r['joint']), float(r['crank_x']), float(r['ball_x']))
          for k, r in _LINK['rods'].items()}
PAIRS = {k: str(v) for k, v in _LINK['pairs'].items()}
ROLLED = {k: float(v) for k, v in _LINK['rolled'].items()}
ROD_R = float(_LINK['rod_r'])
BELTS = {k: tuple(float(v) for v in b) for k, b in _LINK['belts'].items()}
GEARS = {k: float(v) for k, v in _LINK['gears'].items()}
#: A spur pair's teeth: (their module mm, the pinion's count) - its wheel's count the pair's ratio times that.
TEETH = {k: (float(v[0]), int(v[1])) for k, v in _LINK.get('teeth', {}).items()}
PLATE_R = float(_LINK['plate_r'])
def _seg_xy(seg, kind):
    """(x, y) of the axis of the joint `kind` of the segment `seg`, its parent's frame: the segment's place, or
    the joint's anchor there (`[figure.segments]` `joints`) turned as the segment rests."""
    at = _SEG_AT[seg].get('at', (0.0, 0.0, 0.0))
    x, y = (0.0, float(at)) if isinstance(at, (int, float)) else (float(at[0]), float(at[1]))
    anchor = next((row[3] for row in _SEG_AT[seg].get('joints', ()) if row[0] == kind and len(row) > 3), None)
    if anchor is None:
        return x, y
    turned = figure.rz(math.radians(float(_SEG_AT[seg].get('turn', 0.0))))
    ax, ay, _az = figure.add((x, y, 0.0), figure.apply(turned, (float(anchor[0]), float(anchor[1]), 0.0)))
    return ax, ay


PLANAR = {k: (tuple(float(v) for v in p['crank_at']),
              tuple(float(v) for v in p['horn_at']) if 'horn_at' in p else _seg_xy(p['segment'], k),
              float(p['crank_m']), math.radians(float(p['crank_deg'])),
              float(p['horn_m']), math.radians(float(p['horn_deg'])),
              float(p['z_m']), (float(p['stroke'][0]), float(p['stroke'][1])))
          for k, p in _LINK['planar'].items()}
BEVELS = {k: float(v) for k, v in _LINK.get('bevels', {}).items()}
BEVEL_T, BEVEL_EFF = float(_LINK['bevel_t']), float(_LINK['bevel_eff'])

#: A rod's lever tabled every GRID deg over SPAN, interpolated: worked out each step the ankle's
#: pair cost 34 us a leg against the world's 184.
GRID, SPAN = 0.5, 90.0
#: Rows off a table's end a place in it is held, one and a hair: the row after it stands too.
INSIDE = 1.001


def _pin(kind):
    up, ahead, r_c, t0 = RODS[kind][0][:4]
    return (ROD_AT[kind][1], up - r_c * libm.cos(t0), ahead + r_c * libm.sin(t0))


@functools.lru_cache(None)
def _bend(kind):
    """A rod's bend in the frame its ends make at rest: along it, across it, the third."""
    return _local(BENDS[kind], _pin(kind), ball(kind), (1.0, 0.0, 0.0), 1.0)


def _frame(pin, ball, across, side):
    d = [b - a for a, b in zip(pin, ball)]
    n = math.sqrt(sum(v * v for v in d))
    e1 = [v / n for v in d]
    k = sum(a * e for a, e in zip(across, e1))
    e2 = [a - k * e for a, e in zip(across, e1)]
    n = math.sqrt(sum(v * v for v in e2))
    e2 = [v / n for v in e2]
    e3 = [side * (e1[1] * e2[2] - e1[2] * e2[1]), side * (e1[2] * e2[0] - e1[0] * e2[2]),
          side * (e1[0] * e2[1] - e1[1] * e2[0])]
    return e1, e2, e3


def _local(point, pin, ball, across, side):
    rel = [p - a for p, a in zip(point, pin)]
    return tuple(sum(r * e for r, e in zip(rel, axis)) for axis in _frame(pin, ball, across, side))


def bent(kind, pin, ball, across, side):
    """A rod's bend, world, from its ends `pin` and `ball` and its limb's x `across` (unit), `side`
    1 the robot's left and -1 its right: its rest's place (`BENDS`) in the frame they make now."""
    frame = _frame(pin, ball, across, side)
    return tuple(p + sum(c * axis[i] for c, axis in zip(_bend(kind), frame))
                 for i, p in enumerate(pin))


def joints(kind):
    """The joints of a kind: the robot's left's and its right's, or the trunk's one."""
    from machine.body.figure import JOINTS
    return [j for j in ('left_' + kind, 'right_' + kind, kind) if j in JOINTS]


def _kind(joint):
    from machine.body.drives import kind
    return kind(joint)


@functools.lru_cache(None)
def _child_mounted(kind):
    from machine.body.figure import SEGMENTS
    at = ROD_AT[kind][0]
    m = _ROBOT.get('mounts', {})
    on = m.get(kind, {}).get('on') or m.get(at, {}).get('on')
    return bool(on and any(s[0].endswith(str(on)) and any(j.endswith(at) for j, *_ in s[2]) for s in SEGMENTS))


def ball(kind, q=0.0, roll=0.0):
    """A rod's ball about its joint, (x, y, z) of its left limb's frame, m: its joint at `q`,
    that joint's roll (`PAIRS`) at `roll`, rad."""
    b, beta = RODS[kind][0][4:6]
    x, y, z = ROD_AT[kind][2], -b * libm.cos(beta), b * libm.sin(beta)
    steps = (('x', -q), ('z', -roll)) if _child_mounted(kind) else (('z', roll), ('x', q))
    for ax, a in steps:
        if ax == 'z':
            x, y = x * libm.cos(a) - y * libm.sin(a), x * libm.sin(a) + y * libm.cos(a)
        else:
            y, z = y * libm.cos(a) - z * libm.sin(a), y * libm.sin(a) + z * libm.cos(a)
    return x, y, z


def _mid_bend(kind):
    """Midpoint between a straight rod's crank pin and ball joint at rest."""
    return tuple(round(0.5 * (a + b), 6) for a, b in zip(_pin(kind), ball(kind)))


BENDS = {k: (tuple(float(v) for v in r['bend']) if 'bend' in r else _mid_bend(k))
         for k, r in _LINK['rods'].items()}


@functools.lru_cache(None)
def laid(kind):
    """(rest length, branch) of a rod: the crank's angle at rest is on `branch`, +1 or -1."""
    up, ahead, r, t0 = RODS[kind][0][:4]
    _x, by, bz = ball(kind)
    length = math.hypot(up - r * libm.cos(t0) - by, ahead + r * libm.sin(t0) - bz)
    roots = [root(kind, length, 0.0, 0.0, s) for s in (1.0, -1.0)]
    branch = min((1.0, -1.0), key=lambda s: abs(math.remainder(roots[s < 0] - t0, math.tau)))
    return length, branch


def root(kind, length, q, roll, branch):
    """The crank's angle keeping `length` with its ball at `q` and `roll` rad, on `branch`: the
    rod out of the crank's plane as far as its ball rolls."""
    up, ahead, r = RODS[kind][0][:3]
    x, by, bz = ball(kind, q, roll)
    dy, dz = by - up, bz - ahead
    k = (r * r + dy * dy + dz * dz - length * length + (x - ROD_AT[kind][1]) ** 2) / (2.0 * r)
    h = math.hypot(dy, dz)
    return libm.arctan2(dz, -dy) + branch * libm.arccos(max(-1.0, min(1.0, k / h)))


def crank(joint, deg, roll=0.0):
    """A rod's crank's angle from its rest, rad: its drive's `joint`'s rod, its ball's joint
    (`ROD_AT`) at `deg` and that joint's roll at `roll`."""
    kind = _kind(joint)
    length, branch = laid(kind)
    return math.remainder(root(kind, length, math.radians(deg), math.radians(roll), branch)
                          - RODS[kind][0][3], math.tau)


def turns(joint, angles):
    """(deg, roll deg) a rod's ball rides, its drive's `joint`'s, of `angles` {joint: deg}."""
    kind = _kind(joint)
    side, at = joint[:-len(kind)], ROD_AT[kind][0]
    return angles.get(side + at, 0.0), angles.get(side + PAIRS[at], 0.0) if at in PAIRS else 0.0


@functools.lru_cache(None)
def _planar_laid(kind):
    """(rod's length, branch) of a four-bar (`PLANAR`): its crank's root at rest on `branch`."""
    a, b, r, t0, horn, b0 = PLANAR[kind][:6]
    pin = (a[0] + r * libm.cos(t0), a[1] + r * libm.sin(t0))
    ball = (b[0] + horn * libm.cos(b0), b[1] + horn * libm.sin(b0))
    length = math.dist(pin, ball)
    roots = [_planar_root(kind, length, 0.0, s) for s in (1.0, -1.0)]
    return length, min((1.0, -1.0), key=lambda s: abs(math.remainder(roots[s < 0] - t0, math.tau)))


def _planar_root(kind, length, q, branch):
    a, b, r, _t0, horn, b0 = PLANAR[kind][:6]
    bx, by = b[0] + horn * libm.cos(b0 + q), b[1] + horn * libm.sin(b0 + q)
    dx, dy = bx - a[0], by - a[1]
    h = math.hypot(dx, dy)
    k = (r * r + h * h - length * length) / (2.0 * r * h)
    return libm.arctan2(dy, dx) + branch * libm.arccos(max(-1.0, min(1.0, k)))


def planar(kind, deg):
    """(pin, ball, crank rad) of a four-bar (`PLANAR`), (x, y) in its plane, its joint at `deg`."""
    a, b, r, _t0, horn, b0 = PLANAR[kind][:6]
    length, branch = _planar_laid(kind)
    q = math.radians(deg)
    t = _planar_root(kind, length, q, branch)
    return ((a[0] + r * libm.cos(t), a[1] + r * libm.sin(t)),
            (b[0] + horn * libm.cos(b0 + q), b[1] + horn * libm.sin(b0 + q)), t)


def four_bar(joint, angles):
    """(crank's centre, horn's centre, pin, ball) of a four-bar (`PLANAR`), its drive's segment's
    frame, its joint at {joint: deg}'s; a right side's x mirrored, its joint's axis reversed
    (`figure.SEGMENTS`), the same deg its mirror image."""
    kind = _kind(joint)
    a, b, *_rest = PLANAR[kind]
    z, s = PLANAR[kind][6], -1.0 if joint.startswith('right_') else 1.0
    pin, ball, _t = planar(kind, angles.get(joint, 0.0))
    return ((s * a[0], a[1], z), (s * b[0], b[1], z), (s * pin[0], pin[1], z),
            (s * ball[0], ball[1], z))


def lever(joint, deg=0.0):
    """d crank / d joint at `deg`: a rod's ratio there, a pair's its rods' mean, a four-bar's, a
    belt's or a spur pair's always, 1 on the joint's axis."""
    kind = _kind(joint)
    if kind in GEARS:
        return GEARS[kind]
    if kind in BELTS:
        return BELTS[kind][1] / BELTS[kind][0]
    table, span = _table(kind), _span(kind)
    at = min(max((deg + span) / GRID, 0.0), len(table) - INSIDE)
    k = int(at)
    return table[k] + (table[k + 1] - table[k]) * (at - k)


@functools.lru_cache(None)
def _span(kind):
    """How far either way a kind's lever is tabled, deg: SPAN, or a four-bar's stroke's end past it."""
    return max([SPAN] + [abs(v) for v in PLANAR[kind][7]]) if kind in PLANAR else SPAN


@functools.lru_cache(None)
def _table(kind):
    span = _span(kind)
    return [_lever(kind, k * GRID - span) for k in range(int(2.0 * span / GRID) + 1)]


def _lever(kind, deg):
    if kind in PLANAR:
        # Past a dead centre the mechanism is locked: the lever there is the dead centre's own,
        # not the far branch's (0.44 at the hip roll's -22, where a shove took it).
        lo, hi = PLANAR[kind][7]
        deg = min(max(deg, lo + 0.5), hi - 0.5)
        # known(a central difference, its half step in degrees)
        return abs(math.remainder(planar(kind, deg + 0.05)[2] - planar(kind, deg - 0.05)[2],
                                  math.tau)) / math.radians(0.1)
    rods = [r for r, (at, *_x) in ROD_AT.items() if kind in (at, PAIRS.get(at))]
    if rods:
        # Past a rod's stroke its lever is the stroke's end's: a fall folds the ankle past it.
        deg = min(max(deg, max(RODS[r][1][0] for r in rods)), min(RODS[r][1][1] for r in rods))
    if not rods:
        return 1.0
    rolled, step = kind in PAIRS.values(), 0.05                                 # known(a central difference's half step, deg)
    turned = [((0.0, d) if rolled else (d,)) for d in (deg + step, deg - step)]
    return sum(abs(crank(r, *turned[0]) - crank(r, *turned[1]))
               for r in rods) / math.radians(2.0 * step) / len(rods)
