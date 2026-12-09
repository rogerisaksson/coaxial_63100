"""Stereotype loop fitting, preload bundle adoption and bore-ring decimation checks."""
import math

from coaxial.draw import orientation
from coaxial.graphics import creases, engine, lines, solids, stereotype, wireframe


def test_stereotypes(report):
    """The pre-scan fits each part's loops to the simple geometry it is,
    once: a box's lid and corners are a block of eight segments; a lone
    lid of twelve corners on one radius is a drum; a chamfered square's
    eight corners share a radius too but sit on a box's sides, so it is a
    block; two end profiles of one width and height facing across are one
    block; and two loops on one footprint - a rounded part's base ring and
    lid - are one part.
    """
    pos = []

    def vertex(p):
        pos.extend(p)
        return len(pos) // 3 - 1

    def ring(points, z):
        ids = [vertex((x, y, z)) for x, y in points]
        return [(ids[i], ids[(i + 1) % len(ids)]) for i in range(len(ids))]

    def loop_of(members):
        return (0.4, members)
    top, bottom = 0.0, None
    square = [(-.2, -.2), (.2, -.2), (.2, .2), (-.2, .2)]
    lo = [vertex((x, y, 0.0)) for x, y in square]
    hi = [vertex((x, y, 0.1)) for x, y in square]
    box = [(hi[i], hi[(i + 1) % 4]) for i in range(4)] + [(lo[i], hi[i]) for i in range(4)]
    prims = stereotype._stereotype_loops(pos, [loop_of(box)], top, bottom)
    report.check("stereotype: a box's lid and corners are one block of "
                 "twelve segments", [(k, len(d)) for k, _e, d in prims] == [('block', 12)]
                 and abs(prims[0][1] - 0.4) < 1e-6, str([(k, round(e, 3)) for k, e, d in prims]))
    circle = [(0.2 * math.cos(2 * math.pi * k / 12), 0.2 * math.sin(2 * math.pi * k / 12))
              for k in range(12)]
    prims = stereotype._stereotype_loops(pos, [loop_of(ring(circle, 0.1))], top, bottom)
    report.check('stereotype: a lone lid of twelve corners on one radius is '
                 'a drum of that radius',
                 [k for k, _e, _d in prims] == ['drum']
                 and abs(prims[0][2][2] - 0.2) < 1e-6
                 and abs(prims[0][2][3] - 0.1) < 1e-9, str(prims))
    c = 0.02
    chamfered = [(-.2 + c, -.2), (.2 - c, -.2), (.2, -.2 + c), (.2, .2 - c),
                 (.2 - c, .2), (-.2 + c, .2), (-.2, .2 - c), (-.2, -.2 + c)]
    prims = stereotype._stereotype_loops(pos, [loop_of(ring(chamfered, 0.1))], top, bottom)
    report.check('stereotype: a chamfered square is a block, not a drum',
                 [k for k, _e, _d in prims] == ['block'], str(prims))
    # two end profiles of a rounded extrusion: up, across, down, in the planes
    # y = -0.1 and y = +0.1
    arches = []
    for y in (-0.1, 0.1):
        ids = [vertex(p) for p in ((-.1, y, 0.0), (-.1, y, .08), (-.05, y, .1),
                                   (.05, y, .1), (.1, y, .08), (.1, y, 0.0))]
        arches.append((0.2, [(ids[i], ids[i + 1]) for i in range(5)]))
    prims = stereotype._stereotype_loops(pos, arches, top, bottom)
    report.check('stereotype: two end profiles of one width and height, '
                 'facing across, are one block',
                 [(k, len(d)) for k, _e, d in prims] == [('block', 12)], str(prims))
    base = ring([(-.22, -.22), (.22, -.22), (.22, .22), (-.22, .22)], 0.03)
    lid = ring(square, 0.1)
    prims = stereotype._stereotype_loops(pos, [loop_of(base), loop_of(lid)], top, bottom)
    report.check('stereotype: a base ring and a lid on one footprint are '
                 'one part, one block',
                 [(k, len(d)) for k, _e, d in prims] == [('block', 12)]
                 and abs(prims[0][1] - 0.44) < 1e-6, str([(k, round(e, 3)) for k, e, d in prims]))
    # a lid with a small circle on it - a PE terminal's screw hole - is a block
    # and a ring; a lid with a stray diagonal ridge keeps its own orientation,
    # the box round every point turned the USB shell 60 degrees; a crest
    # narrower than the base leans the legs in, so a rounded shoulder stands
    # inside the lid's edge
    screw = ring([(0.05 * math.cos(2 * math.pi * k / 8), 0.05 * math.sin(2 * math.pi * k / 8))
                  for k in range(8)], 0.1)
    prims = stereotype._stereotype_loops(pos, [loop_of(lid), loop_of(screw)], top, bottom)
    report.check('stereotype: a lid with a small circle on it is a block '
                 'and a ring', [(k, len(d)) for k, _e, d in prims] == [('block', 12), ('ring', 24)],
                 str([(k, round(e, 3)) for k, e, d in prims]))
    stray = ring([(.12, .12), (.22, .12), (.22, .22), (.12, .22)], 0.05)
    prims = stereotype._stereotype_loops(pos, [loop_of(lid), loop_of(stray)], top, bottom)
    edge = prims[0][2][0]
    report.check("stereotype: the block takes its widest loop's "
                 "orientation - a nested loop poking out a corner does "
                 "not turn it",
                 [k for k, _e, _d in prims] == ['block']
                 and abs(edge[1] - edge[4]) < 1e-9, str([(k, round(e, 3)) for k, e, d in prims]) + str(prims[0][2][:1]))
    lo3 = [vertex((x, y, 0.0)) for x, y in square]
    hi3 = [vertex((x * 0.5, y * 0.5, 0.1)) for x, y in square]
    tapered = [(hi3[i], hi3[(i + 1) % 4]) for i in range(4)] + [(lo3[i], hi3[i]) for i in range(4)]
    prims = stereotype._stereotype_loops(pos, [loop_of(tapered)], top, bottom)
    legs = [s for s in prims[0][2] if abs(s[2] - s[5]) > 1e-9]
    report.check('stereotype: a crest narrower than the base is still one '
                 'block over the base - lid 0.4 over a base 0.4, legs '
                 'straight',
                 [k for k, _e, _d in prims] == ['block'] and len(legs) == 4
                 and all(abs(abs(s[0]) - 0.2) < 1e-6 and abs(abs(s[3]) - 0.2) < 1e-6 for s in legs),
                 str(legs))
    lone = [vertex((.5, .5, 0.0)), vertex((.56, .54, .05))]
    prims = stereotype._stereotype_loops(pos, [(0.07, [(lone[0], lone[1])])], top, bottom)
    report.check('stereotype: a loop of one edge is its own stroke, not a '
                 'box round a diagonal',
                 [(k, len(d)) for k, _e, d in prims] == [('stroke', 1)], str(prims))
    # a screw terminal's two profiles per wall: the outer pair 0.5 wide and
    # 0.15 tall at y -0.2 and +0.2, the inner a box 0.4 wide and 0.1 tall - one
    # block, the box round both, to the taller's height
    outer = []
    for y in (-0.2, 0.2):
        ids = [vertex(p) for p in ((-.25, y, 0.0), (-.25, y, .15), (.25, y, .15), (.25, y, 0.0))]
        outer.append((0.5, [(ids[i], ids[i + 1]) for i in range(3)]))
    prims = stereotype._stereotype_loops(pos, [loop_of(box)] + outer, top, bottom)
    tops = sorted(set(round(s[2], 3) for k, e, d in prims for s in d) | set(round(s[5], 3) for k, e, d in prims for s in d))
    report.check('stereotype: a block inside another block is one block, '
                 'the box round both to the taller height',
                 [(k, len(d)) for k, _e, d in prims] == [('block', 12)]
                 and abs(prims[0][1] - 0.5) < 1e-6 and tops == [0.0, 0.15],
                 str([(k, round(e, 3)) for k, e, d in prims]) + str(tops))
    # neighbours whose footprints overlap by a tenth stay two parts
    other = ring([(.15, -.2), (.55, -.2), (.55, .2), (.15, .2)], 0.1)
    prims = stereotype._stereotype_loops(pos, [loop_of(lid), loop_of(other)], top, bottom)
    report.check('stereotype: two lids overlapping by a tenth are two blocks',
                 [k for k, _e, _d in prims] == ['block', 'block'], str([(k, round(e, 3)) for k, e, d in prims]))
    # a hole in a wall: a closed loop in the plane y = -0.2 floating 0.03 over
    # the base, 0.06 wide and 0.03 tall - an oval, not an arch
    ids = [vertex((x, -0.2, z)) for x, z in ((-.03, .045), (0.0, .03), (.03, .045),
                                             (.03, .06), (0.0, .06), (-.03, .06))]
    hole = (0.06, [(ids[i], ids[(i + 1) % 6]) for i in range(6)])
    prims = stereotype._stereotype_loops(pos, [hole], top, bottom)
    report.check('stereotype: a closed loop floating in a wall is a hole, '
                 'an oval of twelve segments in its plane',
                 [(k, len(d[0])) for k, _e, d in prims] == [('hole', 12)]
                 and all(abs(s[1] + 0.2) < 1e-9 and abs(s[4] + 0.2) < 1e-9 for s in prims[0][2][0]),
                 str([(k, round(e, 3)) for k, e, d in prims]))
    # ...and drawn only where its wall faces the camera: face-on the wall is
    # edge-on and the oval a dash, so nothing; tilted 60 degrees about x the
    # wall faces the camera and the oval draws.
    real = stereotype._outline_source
    stereotype._outline_source = lambda: ((pos, [], []), [hole])
    stereotype._STEREO.clear()
    try:
        cam = engine.camera(40, 12, 1.5, distance=3.2, zoom=6.0)
        buf = [0.0] * (40 * 12)

        def drawn(m):
            grid = [[' '] * 40 for _ in range(12)]
            tone = [[None] * 40 for _ in range(12)]
            return lines._outline(grid, tone, buf, cam, m, False)
        flat = drawn((1, 0, 0, 0, 1, 0, 0, 0, 1))
        c, s = math.cos(math.radians(60)), math.sin(math.radians(60))
        tilted = drawn((1, 0, 0, 0, c, -s, 0, s, c))
    finally:
        stereotype._outline_source = real
        stereotype._STEREO.clear()
    report.check('stereotype: a hole in a wall draws nothing edge-on and '
                 'its oval when the wall faces the camera',
                 flat == 0 and tilted > 0, '%d cells flat, %d tilted' % (flat, tilted))


def test_the_preload_is_adopted(report):
    """A preload bundle adopted into the caches is what every later ask
    finds: the LODs are its solids, the outline source its exact index
    and loops, the stereotypes its primitives - by identity, nothing
    rebuilt.
    """
    lods = wireframe._lods()
    exact, loops = creases._outline_source()
    prims = stereotype._stereotypes()
    bundle = {'lods': {d: s for (_z, d), s in zip(solids.LODS, lods)},
              'exact': (exact, loops), 'prims': prims}
    wireframe._forget()
    creases._OUTLINES.clear()
    took = wireframe._adopt(orientation.MODEL, bundle)
    again = wireframe._lods()
    report.check('preload: adopted, the LODs, the outline source and the '
                 'stereotypes are the bundle\'s own objects',
                 took == (len(solids.LODS), len(loops), len(prims))
                 and all(a is b for a, b in zip(again, lods))
                 and creases._outline_source()[1] is loops
                 and stereotype._stereotypes() is prims, str(took))


def test_the_decimate_keeps_the_bore(report):
    """The bore's wall is thinner than a grid-48 cell, so clustering merged
    its rings and the see-through came out smaller and shifted from the
    mesh's circle the art is drawn to - two holes on the bench.
    """
    _edges, solid = wireframe._model(1.2672, wireframe.CREW_LEAST)
    pts = solid[0]
    top = solids._slab_top(pts)
    bottom = solids._slab_bottom(pts, top)
    if bottom is None:
        report.check('the slab has a bottom face to measure the bore between', False)
        return
    ring = inside = 0
    for i in range(len(pts) // 3):
        z = pts[3 * i + 2]
        if not (bottom - 0.005 <= z <= top + 0.005):
            continue
        r = math.hypot(pts[3 * i], pts[3 * i + 1])
        if abs(r - 0.100) < 0.002:
            ring += 1
        elif r < 0.098:
            inside += 1
    report.check('decimate: the bore\'s ring of corners at radius 0.100 '
                 'is kept exact', ring >= 80, '%d corners' % ring)
    report.check('decimate: no corner of the plate inside the bore',
                 inside == 0, '%d inside' % inside)
