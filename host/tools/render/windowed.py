"""The dead material taken out of a print: windows up through it where it bears nothing.

    neck = windowed.opened('thigh arm', neck)       # the drawn part [(tri, colour)], its solids one, the windows cut from it
    rows = windowed.stated('thigh arm')              # its windows, `machine/body/windows/`, as `windows_found.py --write` left them

A window is one closed smooth curve in the plane of the print's layers, true arcs that go on into each other (`arcs`), its wall straight up them: nothing hangs, no corner is sharper than
the curve, and the wall between two windows is whole lines of the nozzle. What bears nothing at its rim goes too: the print is kept within one
closed curve more, which runs a little outside its own outline wherever that stays.
The part is cut as the CAD solid it is drawn of, so what is seen, weighed, read by the elements and sent to the printer is the same.
"""
import functools
import math
import os

from tools.render import outlines, primitives

#: Where the build's windows are kept, a build a file; how far a window's tool reaches past the print either way, m.
FOLDER = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'machine', 'body', 'windows')
PAST_M = 0.004
#: How little an arc stands off its chord to be told as a line, m.
STRAIGHT_M = 2e-6
#: The most of a print its windows may leave loose, a share: a shaving of its rim.
CRUMB = 0.02
#: The prints drawn whole all the same: their windows are being looked for.
SHUT: set[str] = set()
#: A print's row with nothing told of it yet.
BARE = {'axis': 0, 'grams': [0.0, 0.0], 'margin': [0.0, 0.0], 'rim': [], 'rings': [], 'roots': []}

primitives.remember()                                    # before a part is drawn: its solids are found again by its triangles


@functools.lru_cache(maxsize=None)
def build(robot):
    """{print: its row} of the build `robot`'s file; {} where it has none."""
    import tomllib
    path = os.path.join(FOLDER, robot + '.toml')
    if not os.path.exists(path):
        return {}
    with open(path, 'rb') as f:
        return tomllib.load(f)


def keep(name, row, robot, told):
    """The print `name`'s `row` laid in the build `robot`'s file as `told` tells it, or taken out of it where there is none."""
    rows = {**build(robot), name: row}
    os.makedirs(FOLDER, exist_ok=True)
    with open(os.path.join(FOLDER, robot + '.toml'), 'w', encoding='utf-8', newline='\n') as f:
        f.write(told({k: v for k, v in rows.items() if v}))
    build.cache_clear()


def stated(name):
    """(the rim the print `name` of the build laid is kept within, (k, 2) m, None where it keeps its own outline; [(k, 2) m] its windows, each a
    closed curve told by points; the axis they go along; [[x, y, z, r]] mm its hollow corners' rounds, `rooted`); None where the build tells of none."""
    from machine.body import mechatronics
    row = build(mechatronics.ROBOT).get(name)
    if row is None or (name in SHUT and not row.get('roots')):
        return None
    return (*laid(dict(row, rim=[], rings=[]) if name in SHUT else row), row.get('roots', []))


def laid(row):
    """A print's `row` of the build's file as it is cut: (its rim or None, its windows, (k, 2) m each, the axis they go along)."""
    import numpy as np
    told = lambda ring: 1e-3 * np.asarray(ring, float)
    return told(row['rim']) if row['rim'] else None, [told(ring) for ring in row['rings']], int(row['axis'])


def arcs(ring):
    """[(from, by, to)] (2,) each, in the ring's units: the closed smooth curve through the points `ring` (k, 2) as true arcs, two between one
    point and the next, each going on the way the one before it came."""
    import numpy as np
    ring = np.asarray(ring, float)
    ahead, behind = np.roll(ring, -1, axis=0) - ring, ring - np.roll(ring, 1, axis=0)
    long, short = np.linalg.norm(ahead, axis=1), np.linalg.norm(behind, axis=1)
    ways = ahead / long[:, None] ** 2 + behind / short[:, None] ** 2     # known(the way of the circle through three points, at the middle one)
    ways /= np.linalg.norm(ways, axis=1)[:, None]

    def bent(p, way, q):                                 # the arc from p along `way` to q: its middle, off the chord's by the turn there
        chord = q - p
        half = 0.5 * math.atan2(way[0] * chord[1] - way[1] * chord[0], way @ chord)
        return 0.5 * (p + q) + 0.5 * math.tan(half) * np.array((chord[1], -chord[0]))
    out = []
    for p, q, t0, t1 in zip(ring, np.roll(ring, -1, axis=0), ways, np.roll(ways, -1, axis=0)):
        v, t = q - p, t0 + t1
        # known(the biarc of two equal arms d: |v|^2 - 2 d v.(t0 + t1) - 2 d^2 (1 - t0.t1) = 0)
        flat, lean, room = 2.0 * (1.0 - t0 @ t1), 2.0 * float(v @ t), float(v @ v)
        d = room / (0.5 * lean + math.sqrt(0.25 * lean * lean + flat * room))
        joint = 0.5 * (p + d * t0 + q - d * t1)
        out += [(p, bent(p, t0, joint), joint), (joint, bent(q, -t1, joint), q)]
    return out


def tool(ring, a, b, axis):
    """The CadQuery solid of a window `ring` (k, 2) m, one closed curve through its points (`arcs`), from `a` to `b` m along `axis`, mm."""
    import cadquery as cq
    import numpy as np
    way = [0.0, 0.0, 0.0]
    way[axis] = 1e3 * (b - a)
    edges = []
    for start, by, end in arcs(ring):
        off = np.linalg.norm(by - 0.5 * (start + end))
        p, m, q = (cq.Vector(*v) for v in 1e3 * outlines.lay(np.array([start, by, end]), a, axis))
        edges.append(cq.Edge.makeThreePointArc(p, m, q) if off > STRAIGHT_M else cq.Edge.makeLine(p, q))
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.assembleEdges(edges)), cq.Vector(*way))


def _one(shape, name):
    """The one solid of what the windows leave: a shaving of the rim they cut loose, CRUMB of it or less, goes; more than that is no shaving."""
    from machine.errors import MachineError
    bodies = sorted(shape.Solids(), key=lambda body: body.Volume())
    if sum(body.Volume() for body in bodies[:-1]) > CRUMB * bodies[-1].Volume():
        raise MachineError('refused: the windows cut the %s in %d bodies' % (name, len(bodies)))
    return bodies[-1]


def through(shape, rim, rings, axis, name):
    """The one solid the CadQuery `shape`, mm, is kept within its `rim` (None: its own) and with its windows `rings` cut, along `axis`."""
    box = shape.BoundingBox()
    a, b = (1e-3 * getattr(box, 'xyz'[axis] + end) + way * PAST_M for end, way in (('min', -1.0), ('max', 1.0)))
    kept = shape if rim is None else shape.intersect(tool(rim, a, b, axis))
    return _one(kept.cut(*(tool(ring, a, b, axis) for ring in rings)) if rings else kept, name)


def _whole(tris, name):
    """The one CadQuery solid, mm, the triangles `tris` (n, 3, 3) m were told of."""
    from machine.errors import MachineError
    from tools.render import softened
    made, loose = softened.solids(tris)
    if len(loose):
        raise MachineError('refused: %d triangles of the %s have no CAD solid behind them to cut' % (len(loose), name))
    return softened.fused(made)


def opened(name, part):
    """The drawn `part` [(tri, colour)] of the print `name` with what is printed of it (`prints.PRINTED`) rounded in its hollow corners, kept within its rim,
    its windows cut from it, one solid, in its first colour, and what is not - its steel - as it came; all as it came where the build tells of none."""
    import numpy as np
    from tools.render import prints, rooted
    row = stated(name)
    if row is None or not part:
        return part
    (rim, rings, axis, roots), inks = row, prints.INKS.get(name, prints.PRINTED)
    ours, others = ([(tri, c) for tri, c in part if (tuple(c) in inks) is printed] for printed in (True, False))
    tris = np.array([tri for tri, _c in ours], float)

    def make():
        return through(rooted.rounded(_whole(tris, name), roots, name), rim, rings, axis, name)
    key = (axis, repr(roots), b'' if rim is None else rim.tobytes(), *(ring.tobytes() for ring in rings))
    return [(tri, ours[0][1]) for tri in primitives.kept('window', make, tris.tobytes(), *key)] + others


def joined(name, parts, names):
    """The sketch's `parts` {part: tris} with those of the print `name` (`names`) as the one solid it is, its windows cut, told under the first of
    them; as they came where the build tells of no window in it."""
    if stated(name) is None:
        return parts
    one = opened(name, [t for part in names for t in parts[part]])
    return {**parts, **{part: [] for part in names}, names[0]: one}
