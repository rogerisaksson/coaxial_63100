"""The quad's world drawn: the ground's grid, its pole and what stands about the course, as lines.

    floor = scenery.ground(m, cam, centre)          # a brightness a dot, for `lit.braille`
    props = scenery.props(m, cam, centre, gate)     # [(dots, a cell's ink)], for its props

What `machine.aircraft.course` stands about its line, each a few edges: a tree its trunk and a cone, a
house its walls and its ridge, a car its body and its cabin, a mast its legs and rings; a gate
its frame on two posts, stood where `gate` is given - the one of that number, flown to next, lit
and doubled. And the pole beside the spot, a mark each metre up. Every edge is cut NEAR_M before
the eye and at the view's edges, drawn dimmer the further off and not at all far off; a cell
takes its nearest edge's ink.
"""
import functools
import math

from coaxial.graphics.raster import DOTS_X, DOTS_Y
from machine.aircraft import grounds

#: The ground's grids, (pitch, half extent) m: a metre's about the spot, ten metres' to the
#: horizon's edge; a line is drawn from NEAR_M before the eye.
GROUND, NEAR_M = ((1.0, 10.0), (10.0, 150.0)), 0.2

#: The pole: where it stands, m, how high it is marked, and a mark's half width, the tenth's.
POLE_AT, POLE_TOP_M, TICK_M, TENTH_M = (-2.5, -2.5), 60, 0.06, 0.16

#: The inks: the pole, the trees, the houses, the cars, the masts, a gate and the one flown to
#: next. An edge keeps FAR_INK of its ink where it is drawn FAR_SIZE of its size at the framed
#: point, and is not drawn smaller: a band of every far thing's dots along the horizon.
INKS = {'pole': (40, 130, 140), 'tree': (70, 170, 90), 'house': (150, 165, 200),
        'car': (200, 90, 110), 'mast': (150, 150, 150), 'gate': (235, 110, 40),
        'next': (255, 235, 90), 'line': (80, 200, 235), 'runway': (215, 220, 230)}

#: The line the course asks, drawn a dash of LINE_DASH samples every other.
LINE_DASH = 2
FAR_INK, FAR_SIZE = 0.25, 0.25
#: A dot of the ground's grid: its brightness far off, and what nearness adds.
GROUND_FAR, GROUND_NEAR = 0.2, 0.8


def strokes(ends, m, cam, centre):
    """(ys, xs, w, which): every dot of the world segments `ends` - (2n, 3), a pair a segment -
    in the camera `cam` looking with `m` at `centre`, its depth's 1/z and its segment's number."""
    from tools.cores import raster as c_raster
    got = c_raster.strokes(ends, m, cam, centre, NEAR_M)
    return strokes_twin(ends, m, cam, centre) if got is None else got


def strokes_twin(ends, m, cam, centre):
    """`strokes` in NumPy alone, matching `raster.strokes`."""
    from coaxial.model.blocks import numpy as np
    d = np.asarray(ends, float) - np.asarray(centre, float)
    m3 = np.asarray(m, float).reshape(3, 3)
    q = (d[:, 0:1] * m3[:, 0] + d[:, 1:2] * m3[:, 1]) + d[:, 2:3] * m3[:, 2]
    a, b = q[0::2].copy(), q[1::2].copy()
    limit = cam['distance'] - NEAR_M
    which = np.nonzero((a[:, 2] < limit) | (b[:, 2] < limit))[0]
    a, b = a[which], b[which]
    for p, o in ((a, b), (b, a)):
        cut = p[:, 2] > limit
        t = (limit - p[cut, 2]) / (o[cut, 2] - p[cut, 2])
        p[cut] += (o[cut] - p[cut]) * t[:, None]

    def screen(v):
        w = 1.0 / (cam['distance'] - v[:, 2])
        return (cam['cx'] + cam['scale'] * w * v[:, 0],
                cam['cy'] - cam['scale'] * cam.get('aspect', 0.5) * w * v[:, 1], w)
    (x0, y0, w0), (x1, y1, w1) = screen(a), screen(b)
    lo, hi = np.zeros(len(a)), np.ones(len(a))
    for p, d, top in ((x0, x1 - x0, cam['width'] - 1.0), (y0, y1 - y0, cam['height'] - 1.0)):
        flat = np.abs(d) < 1e-12
        safe = np.where(flat, 1.0, d)
        t0, t1 = (0.0 - p) / safe, (top - p) / safe
        inside = (p >= 0.0) & (p <= top)
        lo = np.maximum(lo, np.where(flat, np.where(inside, 0.0, 1.0), np.minimum(t0, t1)))
        hi = np.minimum(hi, np.where(flat, np.where(inside, 1.0, 0.0), np.maximum(t0, t1)))
    seen = lo < hi
    x0, y0, w0, x1, y1, w1, lo, hi, which = (v[seen] for v in (x0, y0, w0, x1, y1, w1, lo, hi,
                                                              which))
    count = (np.maximum(np.abs(x1 - x0), np.abs(y1 - y0)) * (hi - lo)).astype(int) + 2
    of = np.repeat(np.arange(len(count)), count)
    step = np.arange(int(count.sum())) - np.repeat(np.cumsum(count) - count, count)
    t = lo[of] + (hi - lo)[of] * step / (count[of] - 1)
    xs = np.clip(np.rint(x0[of] + (x1 - x0)[of] * t).astype(int), 0, cam['width'] - 1)
    ys = np.clip(np.rint(y0[of] + (y1 - y0)[of] * t).astype(int), 0, cam['height'] - 1)
    return ys, xs, w0[of] + (w1 - w0)[of] * t, which[of]


def ground(m, cam, centre):
    """The ground's grid lines as a (height, width) brightness, each dot by its depth: 0 none,
    far dimmer."""
    from tools.cores import raster as c_raster
    got = c_raster.ground(grid()[0], m, cam, centre, NEAR_M)
    return ground_twin(m, cam, centre) if got is None else got


def ground_twin(m, cam, centre):
    """`ground` in NumPy alone, matching `raster.ground`."""
    from coaxial.model.blocks import numpy as np
    ys, xs, w, _which = strokes_twin(grid()[0], m, cam, centre)
    out = np.zeros((cam['height'], cam['width']))
    np.maximum.at(out, (ys, xs), GROUND_FAR + GROUND_NEAR * np.clip(w * cam['distance'], 0.0, 1.0))
    return out


@functools.lru_cache(maxsize=None)
def grid():
    """The ground's grid lines: (their ends, (2n, 3); a line's grid's pitch, m)."""
    from coaxial.model.blocks import numpy as np
    ends, pitches = [], []
    for pitch, half in GROUND:
        for t in np.arange(-half, half + 1e-9, pitch):
            ends += [(-half, 0.0, t), (half, 0.0, t), (t, 0.0, -half), (t, 0.0, half)]
            pitches += [pitch, pitch]
    return np.asarray(ends), np.asarray(pitches)


def _loop(points):
    """The edges round `points`, closed."""
    return list(zip(points, points[1:] + points[:1]))


def _box(x, z, wide, deep, low, high, heading=0.0):
    """A box's twelve edges: `wide` across and `deep` along its `heading`, degrees, from `low`
    to `high`."""
    c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
    foot = [(x + a * c + b * s, z - a * s + b * c)
            for a, b in ((-wide / 2, -deep / 2), (wide / 2, -deep / 2), (wide / 2, deep / 2),
                         (-wide / 2, deep / 2))]
    down, up = [(px, low, pz) for px, pz in foot], [(px, high, pz) for px, pz in foot]
    return _loop(down) + _loop(up) + list(zip(down, up))


def _rwy(along, across):
    """A point `(along, across)` m on the aerobat's runway (`airfield.RUNWAY_RAD`), in world `(x, y, z)`."""
    from machine.aircraft import airfield
    x, z = airfield.placed(along, across)
    return (x, 0.01, z)


def _treed(x, z, high, crown):
    """A tree's edges at (x, z): its trunk, its crown's ring, a line from each of that one's points to its top."""
    foot, top = grounds.CROWN * high, (x, high, z)
    ring = [(x + crown * math.cos(k * math.tau / 6), foot, z + crown * math.sin(k * math.tau / 6))
            for k in range(6)]
    return [((x, 0.0, z), (x, foot, z))] + _loop(ring) + [(p, top) for p in ring]


def _hall(x, z, wide, deep, wall, ridge):
    """A house's edges at (x, z): its walls, its ridge, its gables."""
    ends = [(x - wide / 2, ridge, z), (x + wide / 2, ridge, z)]
    return _box(x, z, wide, deep, 0.0, wall) + [tuple(ends)] + [
        (end, (end[0], wall, z + side * deep / 2)) for end in ends for side in (-1.0, 1.0)]


def _pad(x, z, side, heading):
    """A landing pad's edges at (x, z), a centimetre up: its square, its ring and its H, square to its `heading`, degrees;
    known(form: shares of its side)."""
    c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))

    def at(a, b):
        """The point `a` of its side across and `b` along its heading."""
        return x + side * (a * c + b * s), 0.01, z + side * (b * c - a * s)
    return (_loop([at(-0.5, -0.5), at(0.5, -0.5), at(0.5, 0.5), at(-0.5, 0.5)])
            + _loop([at(0.4 * math.cos(k * math.tau / 16), 0.4 * math.sin(k * math.tau / 16)) for k in range(16)])
            + [(at(-0.15, -0.2), at(-0.15, 0.2)), (at(0.15, -0.2), at(0.15, 0.2)), (at(-0.15, 0.0), at(0.15, 0.0))])


@functools.lru_cache(maxsize=16)
def standing(field=grounds):
    """(ends, inks): every edge of what stands whatever is flown on `field` (`grounds`,
    `airfield`) - the pole, the trees, the houses, the cars, the masts - its ends (2n, 3) and
    its ink's name an edge. known(form: a mast's bays and the runway's threshold, m)."""
    edges, f = {name: [] for name in INKS}, field
    x, z = POLE_AT
    for h in range(POLE_TOP_M):
        half = TENTH_M if (h + 1) % 10 == 0 else TICK_M
        edges['pole'] += [((x, float(h), z), (x, h + 1.0, z)),
                          ((x - half, h + 1.0, z), (x + half, h + 1.0, z))]
    for tree in f.TREES:
        edges['tree'] += _treed(*tree)
    for hall in f.HOUSES + f.HALLS:
        edges['house'] += _hall(*hall)
    for g in grounds.windows(f):
        edges['house'] += grounds.gate(*f.GATES[g])[:4]
    wide, high, long_ = grounds.CAR_M
    for x, z, heading in f.CARS:
        edges['car'] += (_box(x, z, wide, long_, grounds.CAR_LOW, grounds.CAR_BODY * high, heading)
                         + _box(x, z, grounds.CAR_CABIN[0] * wide, grounds.CAR_CABIN[1] * long_,
                                grounds.CAR_BODY * high, high, heading))
    for x, z, side, high in f.MASTS:
        edges['mast'] += _box(x, z, side, side, 0.0, high)
        for k in range(1, int(high / 3.5) + 1):
            edges['mast'] += _box(x, z, side, side, 3.5 * k, 3.5 * k)[:4]
    for pad in f.PADS:
        edges['runway'] += _pad(*pad)
    edges['runway'] += ([(_rwy(-20.5, -1.35), _rwy(-20.5, 1.35))]
                        + [(_rwy(-20.0, w), _rwy(-18.4, w)) for w in (-0.9, -0.45, 0.45, 0.9)])
    return _laid(edges)


@functools.lru_cache(maxsize=None)
def runway():
    """(ends, inks) of the runway strip beyond the standing threshold (`airfield.RUNWAY_ALONG`):
    side boundaries, far threshold, piano keys, and dashed centerline.
    known(form: its half width, its keys and its dashes, m)."""
    from machine.aircraft import airfield
    lo, hi = airfield.RUNWAY_ALONG
    return _laid({'runway': (
        [(_rwy(lo, -1.35), _rwy(hi, -1.35)), (_rwy(hi, -1.35), _rwy(hi, 1.35)),
         (_rwy(hi, 1.35), _rwy(lo, 1.35))]
        + [(_rwy(hi - 2.0, w), _rwy(hi - 0.4, w)) for w in (-0.9, -0.45, 0.45, 0.9)]
        + [(_rwy(lo + 3.5 + 3.2 * k, 0.0), _rwy(lo + 5.3 + 3.2 * k, 0.0))
           for k in range(int((hi - lo - 7.7) / 3.2) + 1)])})


@functools.lru_cache(maxsize=64)
def gates(ahead, field=grounds):
    """(ends, inks) of the `field`'s course's gates, the one `ahead` lit and doubled.

    known(form: the doubled frame, a share of the gate's)."""
    edges = {'gate': [], 'next': []}
    framed = grounds.windows(field)
    for k, place in enumerate(field.GATES):
        if k not in framed:
            edges['next' if k == ahead else 'gate'] += grounds.gate(*place)
        if k == ahead:
            edges['next'] += grounds.gate(*place[:4], *(0.94 * v for v in place[4:]))[:4]
    return _laid(edges)


def _laid(edges):
    """{ink: [(a, b)]} as (ends (2n, 3), an ink's number an edge)."""
    from coaxial.model.blocks import numpy as np
    names = list(INKS)
    ends = [end for pairs in edges.values() for pair in pairs for end in pair]
    inks = [names.index(name) for name, pairs in edges.items() for _pair in pairs]
    return np.asarray(ends, float).reshape(-1, 3), np.asarray(inks, int)


def hashable(value):
    try:
        hash(value)
        return True
    except TypeError:
        return False


@functools.lru_cache(maxsize=32)
def _asked_ways(field, ways):
    from coaxial.model.blocks import numpy as np
    from machine.aircraft import course
    tr = (course.track() if ways is None else course.track(ways)) if field is grounds else field.track()
    at = tr['at']
    ends = [end for k in range(0, len(at), 2 * LINE_DASH)
            for end in (at[k], at[(k + LINE_DASH) % len(at)])]
    return np.asarray(ends, float).reshape(-1, 3), np.full(len(ends) // 2, list(INKS).index('line'))


def asked(field=grounds, line_: object = True):
    """(ends, inks) of the line the course asks (`course.track`, or the `field`'s), dashed."""
    ways = line_ if isinstance(line_, tuple) else getattr(line_, 'ways', None)
    if (ways is None or isinstance(ways, tuple)) and hashable((ways, field)):
        return _asked_ways(field, ways)
    from coaxial.model.blocks import numpy as np
    from machine.aircraft import course
    at = (course.track(ways) if field is grounds else field.track())['at']
    ends = [end for k in range(0, len(at), 2 * LINE_DASH)
            for end in (at[k], at[(k + LINE_DASH) % len(at)])]
    return np.asarray(ends, float).reshape(-1, 3), np.full(len(ends) // 2, list(INKS).index('line'))


@functools.lru_cache(maxsize=64)
def edges_cached(gate, has_line, ways, field):
    from coaxial.model.blocks import numpy as np
    parts = [standing(field)]
    if gate is None or field is not grounds:
        parts.append(runway())
    if gate is not None:
        parts.append(gates(gate, field))
    if has_line:
        parts.append(_asked_ways(field, ways))
    return np.vstack([p[0] for p in parts]), np.concatenate([p[1] for p in parts])


def edges(gate=None, line_: object = False, field=grounds):
    """(ends, inks) of every edge that stands on `field` - with the runway strip off the gate
    course, and on an airfield on it too, the course's gates where `gate` is the one flown to
    next, and the line it asks with `line_`."""
    ways = line_ if isinstance(line_, tuple) else getattr(line_, 'ways', None)
    if (ways is None or isinstance(ways, tuple)) and hashable((ways, field)):
        return edges_cached(gate, bool(line_), ways, field)
    from coaxial.model.blocks import numpy as np
    parts = [standing(field)]
    if gate is None or field is not grounds:
        parts.append(runway())
    if gate is not None:
        parts.append(gates(gate, field))
    if bool(line_):
        parts.append(asked(field, line_))
    return np.vstack([p[0] for p in parts]), np.concatenate([p[1] for p in parts])


def drawn(ends, m, cam, centre, reach=None):
    """(ys, xs, which, share): the dots of the edges `ends` worth drawing in `cam`, the
    furthest first - a cell takes its nearest's -, each its edge's number and the share of its
    ink it keeps, FAR_INK to 1; an edge no further off than its `reach`, m, where given."""
    from coaxial.model.blocks import numpy as np
    ys, xs, w, which = strokes(ends, m, cam, centre)
    size = w * cam['distance']
    near = np.argsort(size)
    near = near[(size[near] >= FAR_SIZE) & (
        True if reach is None else w[near] * np.asarray(reach)[which[near]] >= 1.0)]
    ys, xs, which, size = ys[near], xs[near], which[near], size[near]
    return ys, xs, which, FAR_INK + (1.0 - FAR_INK) * np.clip(
        (size - FAR_SIZE) / (1.0 - FAR_SIZE), 0.0, 1.0)


def props(m, cam, centre, gate=None, line_=False, field=grounds):
    """[(dots, inks)] for `lit.braille`: what stands on `field` in the camera `cam` looking
    with `m` at `centre` (`edges`) - its dots and a cell's ink, the nearest edge's, dimmer the
    further off."""
    from coaxial.model.blocks import numpy as np
    ends, inks = edges(gate, line_, field)
    ys, xs, which, share = drawn(ends, m, cam, centre)
    return [marked(ys, xs, np.asarray(list(INKS.values()), float)[inks[which]] * share[:, None], cam)]


def marked(ys, xs, inks, cam):
    """(dots, a cell's ink) of the dots at (`ys`, `xs`) in the camera `cam`, each of its own of `inks`, a cell of its last
    one's: a prop (`lit.braille`)."""
    from coaxial.model.blocks import numpy as np
    dots = np.zeros((cam['height'], cam['width']), bool)
    dots[ys, xs] = True
    ink = np.zeros((cam['height'] // DOTS_Y, cam['width'] // DOTS_X, 3))
    ink[ys // DOTS_Y, xs // DOTS_X] = inks
    return dots, ink
