"""The robot's eyes (`machine.eyes.sight`). The stereo's depth is held to the renderer's own in test_gaze; here a look
round, posed standing, into its map (`machine.eyes.voxels`), its occupied cells against the
room's walls and things, the chair, the table and the bed told where they stand by what they afford
the robot (`machine.way.affordance`), the bed's turn with it; a way to the chair planned round what the robot
knows, clear of it all; the page's picture of the robot's view (`coaxial.graphics.inset`); its way
round the lodge's furniture walked through its corners (`machine.way.route`)."""
import math
import sys
import time

import numpy as np

from tools.dev.focus import chosen
from gynoid_kit import Report
from machine.eyes import voxels
from machine import sown
import sight_opengl_kit

#: A look round is LOOKS looks, the robot's heading posed a turn about; the look round after the bed is moved told.
LOOKS = 25
#: Each of the robot's plans timed as often (`test_the_robots_way_walked_through`), its time its least: the plan's own
#: where the host let it run, as a step's typical call is its batches' least (`timed_kit`). The slowest plan of all
#: timed once read a loaded host's stall.
PLANNED = 3
BED_MOVED = 'the bed moved and turned 0.5 rad is told within 0.3 m of its new place, its size and its turn'


def _room():
    from machine.world import physics
    physics.ROOM = physics.SIGHT = 1.0
    from machine import Machine
    from machine.rig.modes import DYNAMIC
    body = Machine.discover('gynoid', execution_mode=DYNAMIC)
    world = next(n.world for n in body.others + list(a.node for a in body.actuators.values())
                 if hasattr(n, 'world'))
    return body, world


def stood(world, heading=0.0):
    """The robot's posed standing in the room's middle, headed `heading` rad: nothing walks it."""
    from machine.body import figure
    world.reset(figure.stand(), where=(0.0, figure.standing(), 0.0),
                turn=(math.cos(heading / 2.0), 0.0, math.sin(heading / 2.0), 0.0))


def head(world):
    """The robot's head's pose as the world has it: the robot is posed, its estimate not running."""
    hb = world.model.body('head').id
    return {'pos': np.array(world.data.xpos[hb]), 'quat': np.array(world.data.xquat[hb])}


def _looked_round(world, eyes, keep):
    """The robot's heading posed once about, a look each of LOOKS from its head's pose, matched by its
    stereo."""
    for k in range(LOOKS):
        stood(world, math.tau * k / LOOKS)
        keep.took(*eyes.stereo(world, head(world)))


def nearest(things, affords, at):
    """(its distance from `at`, the thing) of the thing affording `affords` (seat, bed, chair) nearest `at`."""
    from machine.way import affordance
    by = {'seat': affordance.sits, 'bed': affordance.lies,
          'chair': lambda t, ts: affordance.sits(t, ts) and affordance.backed(t, ts)}[affords]
    near = [(math.hypot(t[1][0] - at[0], t[1][2] - at[1]), t) for t in things if by(t, things)]
    return min(near, default=None, key=lambda n: n[0])


def told_as(things, at):
    """What the robot's map told where a thing stands, nearest first - its distance, height, half sizes, a seat,
    backed -: a chair not told a chair on CI's runner (Mesa's renderer) said no more than that, never seen
    here."""
    import numpy as np
    from machine.way import affordance
    near = sorted(((math.hypot(t[1][0] - at[0], t[1][2] - at[1]), t) for t in things), key=lambda n: n[0])[:3]
    return '; '.join('%.2f m: up %.2f, half %s, sits %s, backed %s' % (d, t[1][1], np.round(t[2], 2).tolist(),
                                                                     affordance.sits(t, things), affordance.backed(t, things))
                     for d, t in near if d < 0.6) or 'nothing within 0.6 m'


def test_the_robots_map_is_the_room(report):
    """A look round, posed standing: nine in ten occupied cells within 0.15 m of a wall or a thing
    of the room, a way to the chair found clear of what the robot knows; its view for the page hulls what it
    told. What a thing is, the classifier's own (`test_the_robots_kinds_from_their_boxes`): held to the robot's
    eyes' fragments the chair came and went with 0.05 px of its card's disparity against its CPU's. Where the eyes
    draw few frames (`sight_opengl_kit.few_frames`) the bed's look round after it moved skipped."""
    from machine.world import room
    from machine.eyes import sight
    body, world = _room()
    try:
        eyes, keep = sight.Eyes(world), sight.Keep()
        sight_opengl_kit.the_eyes_draw_on_the_opengl_named(report)
        _looked_round(world, eyes, keep)
        occ = keep.map.occupied().any(axis=1)
        boxes = [((-room.WIDE, (room.FROM + room.TO) / 2.0), (room.THICK, (room.TO - room.FROM) / 2.0)),
                 ((room.WIDE, (room.FROM + room.TO) / 2.0), (room.THICK, (room.TO - room.FROM) / 2.0)),
                 ((0.0, room.FROM), (room.WIDE, room.THICK)), ((0.0, room.TO), (room.WIDE, room.THICK)),
                 (room.CHAIR_AT, (0.25, 0.25)), (room.BED_AT, (room.BED[0], room.BED[2])),
                 (room.TABLE_AT, (0.55, 0.3)), (room.LAMP_AT, (0.15, 0.15)),
                 ((room.LOFT_X, room.LOFT_FROM / 2.0), (room.LOFT[0], room.LOFT_FROM / 2.0))]

        def away(x, z):
            return min(math.hypot(max(abs(x - c[0]) - h[0], 0.0), max(abs(z - c[1]) - h[1], 0.0))
                       for c, h in boxes)

        far = [away(*keep.map.centre(i, j)) for i, j in zip(*np.nonzero(occ))]
        near = sum(d <= 0.15 for d in far)
        report.check('looked round the robot has a map', len(far) >= 100,
                     '%d cells from %d looks' % (len(far), keep.map.looks))
        report.check('nine in ten occupied cells lie within 0.15 m of a wall or a thing',
                     near >= 0.9 * len(far), '%d of %d' % (near, len(far)))
        # the robot's map's boxes and pieces kept from the look before where their voxels and sums are the same
        # (`_once`)
        kept = keep.map.things()[0]
        keep.map._kept, keep.map._was = {}, {}
        anew = keep.map._segmented()[0]
        same = len(kept) == len(anew) and all(a[:3] == b[:3] and np.array_equal(a[3], b[3]) for a, b in zip(kept, anew))
        rng, off = np.random.default_rng(3), 0
        for _ in range(400):
            cols, rows = rng.integers(0, int(rng.choice([1, 2, 8, 160])), 40), rng.integers(0, int(rng.choice([1, 5, 120])), 40)
            off += sight.convex(list(zip(cols.tolist(), rows.tolist()))) != sight.convex(sight._rim(cols, rows))
        report.check('its map\'s boxes kept a look on are those told anew; a hull round its points\' rim the hull round all',
                     same and off == 0, '%d things; %d of 400 hulls off' % (len(anew), off))
        at = (0.0, 0.0)
        to = (room.CHAIR_AT[0], room.CHAIR_AT[1] - 0.6)
        way = sight.plan(keep.map.blocked(), at, to)
        clear = all(away(*p) >= voxels.RADIUS_M - voxels.CELL_M for p in way)
        report.check('a way to the chair\'s target is found, its corners clear of what the robot knows by its radius',
                     bool(way) and clear and math.dist(way[-1], to) < 0.5,
                     ' -> '.join('(%+.1f %+.1f)' % w for w in way) or 'none')
        seen = keep.view()
        report.check('its view for the page is a picture with what the robot told hulled',
                     seen is not None and seen[0].shape == (sight.VIEW[1], sight.VIEW[0], 3)
                     and all(len(h) >= 3 for _k, _i, h in seen[1]),
                     '%d hulls: %s' % (len(seen[1]), ', '.join(k for k, _i, _h in seen[1])) if seen else 'none')
        from coaxial.graphics import inset
        cells = inset.eyes(seen, 120, 40)
        report.check('the picture\'s cells fill its frame', len(cells) >= sight.VIEW[0] * sight.VIEW[1] // 2,
                     '%d cells' % len(cells))
        if sight_opengl_kit.few_frames(report, BED_MOVED):
            return
        moved, yaw = (-0.9, 1.2), 0.5
        bed = world.model.body('bed')
        bed.pos[:], bed.quat[:] = (moved[0], room.BED[1], moved[1]), (math.cos(yaw / 2.0), 0.0, math.sin(yaw / 2.0), 0.0)
        keep.forget()
        _looked_round(world, eyes, keep)
        found = nearest(sight.told(keep), 'bed', moved)
        turn = None if found is None else abs(math.remainder(axis(found[1][2], found[1][3]) - axis((room.BED[0], 0.0, room.BED[2]), _turned(yaw)), math.pi))
        report.check(BED_MOVED,
                     found is not None and found[0] < 0.3 and turn is not None and turn < 0.15
                     and abs(max(found[1][2][0], found[1][2][2]) - room.BED[2]) < 0.2,
                     '%.2f m off, half (%.2f %.2f), turn off %.2f rad' % (found[0], found[1][2][0], found[1][2][2], turn)
                     if found else 'not told')
    finally:
        body.close()


#: The lodge's furniture to lay anywhere: (name, what it affords, where it stands, its seat's facing, rad, as laid);
#: a box its group's within REACH_M of where it stands; DRAWS layings, each moved, turned and sized.
FURNITURE = (('chair', 'chair', 'CHAIR_AT', math.pi), ('low chair', 'chair', 'CHAIR_LOW_AT', math.pi / 2.0),
             ('table', 'seat', 'TABLE_AT', None), ('bed', 'bed', 'BED_AT', None))
REACH_M, DRAWS = 0.7, 8


def test_the_robots_kinds_from_their_boxes(report):
    """The classifier (`machine.way.affordance`) on the room's own boxes (`world.props()`, the stand-in's look) laid
    anywhere: each piece of furniture moved up to 1 m, turned any way and sized 0.8-1.25 along the floor, told what
    it affords where it now stands, its size and its turn, a seat's facing turned with it."""
    import random
    from machine.way import affordance
    from machine.world import room
    body, world = _room()
    try:
        props, rng, worst = world.props(), random.Random(63100), [0.0, 0.0, 0.0]
        told = {name: 0 for name, *_ in FURNITURE}
        for _ in range(DRAWS):
            laid, want = [], []
            for name, affords, at_name, faces in FURNITURE:
                at, yaw, size = getattr(room, at_name), sown.uniform(rng, -math.pi, math.pi), sown.uniform(rng, 0.8, 1.25)
                to = (at[0] + sown.uniform(rng, -1.0, 1.0), at[1] + sown.uniform(rng, -1.0, 1.0))
                R = np.array(_turned(yaw))
                group = [b for b in props if math.dist((b[1][0], b[1][2]), at) <= REACH_M and math.dist(b[1], (0, 0, 0)) > 0]
                for kind, c, h, turn in group:
                    off = R @ (size * np.array([c[0] - at[0], 0.0, c[2] - at[1]]))
                    laid.append((kind, np.array([to[0] + off[0], c[1], to[1] + off[2]]),
                                 np.array([size * h[0], h[1], size * h[2]]), R @ np.asarray(turn)))
                seat = min(group, key=lambda b: math.dist((b[1][0], b[1][2]), at))
                want.append((name, affords, to, np.array([size * seat[2][0], seat[2][1], size * seat[2][2]]),
                             None if faces is None else faces + yaw))
            for name, affords, to, half, faces in want:
                found = nearest(laid, affords, to)
                if found is None:
                    continue
                box = found[1]
                off = abs(math.remainder(affordance.faced(box, laid) - faces, math.tau)) if faces is not None else 0.0
                worst = [max(worst[0], found[0]), max(worst[1], float(np.abs(box[2] - half).max())), max(worst[2], off)]
                told[name] += int(found[0] < 1e-6 and np.allclose(box[2], half) and off < 1e-6)
        report.check('each piece of furniture laid %d ways told what it affords where it stands, its size, its facing'
                     % DRAWS, all(n == DRAWS for n in told.values()),
                     '%s; worst %.1e m, %.1e m, %.1e rad' % (', '.join('%s %d' % kv for kv in told.items()), *worst))
    finally:
        body.close()


#: The robot's map painted whole resolves finer than its eyes fill (`voxels.CELL_M`): at that neither
#: chair was told, the chair's back 0.9 m wide on its 0.7 m seat, the low chair's none.
PAINTED_M = 0.05


def _painted(chart, props):
    """`chart` (`voxels.Map`) painted with the boxes `props` (`world.props()`: kind, centre, half, turn) as the
    robot's looks would tell them filled: each voxel a box overlaps its kind's colour, hit and told - a face on a
    voxel's own face not, as the robot's eyes' points there fall in the next -; the rest seen through."""
    i, j, k = np.meshgrid(np.arange(chart.nx), np.arange(chart.ny), np.arange(chart.nz), indexing='ij')
    at = np.stack([voxels.X_M[0] + (i + 0.5) * chart.voxel, voxels.FLOOR_M + (j + 0.5) * chart.voxel,
                   voxels.Z_M[0] + (k + 0.5) * chart.voxel], axis=-1)
    filled = np.zeros(at.shape[:3], bool)
    for kind, c, h, R in props:
        mine = (np.abs((at - np.asarray(c)) @ np.asarray(R)) < np.asarray(h) + 0.5 * chart.voxel).all(axis=-1)
        mine &= kind in chart.means_of
        chart.hits[mine], chart.told[mine] = voxels.HITS, voxels.TOLD
        chart.colour[mine] = voxels.HITS * np.asarray(chart.means_of.get(kind, (0.0, 0.0, 0.0)), np.float32)
        filled |= mine
    chart.free[~filled] = voxels.TOLD
    chart._made = None
    return chart.things()[0]


def _corners(box):
    """A box's footprint's corners on the floor, (4, 2) x, z."""
    c, half, R = box[1], box[2], np.asarray(box[3])
    return np.array([[c[0], c[2]] + (R[:, 0] * a * half[0] + R[:, 2] * b * half[2])[[0, 2]]
                     for a, b in ((-1, -1), (-1, 1), (1, 1), (1, -1))])


def _hull(boxes):
    """The convex hull of boxes' footprints on the floor, its corners counter-clockwise (monotone chain)."""
    pts = sorted(map(tuple, np.concatenate([_corners(b) for b in boxes])))
    cross = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    half = lambda seq: _chain(seq, cross)
    return np.array(half(pts)[:-1] + half(pts[::-1])[:-1])


def _chain(pts, cross):
    out = []
    for p in pts:
        while len(out) >= 2 and cross(out[-2], out[-1], p) <= 0.0:
            out.pop()
        out.append(p)
    return out


def _apart(a, b):
    """The Hausdorff distance of two convex polygons' boundaries, m: each corner's to the other's nearest edge."""
    def to(p, poly):
        q = np.roll(poly, -1, axis=0)
        d = q - poly
        s = np.clip(((p - poly) * d).sum(axis=1) / np.maximum((d * d).sum(axis=1), 1e-12), 0.0, 1.0)
        return float(np.linalg.norm(poly + s[:, None] * d - p, axis=1).min())
    return max(max(to(p, b) for p in a), max(to(p, a) for p in b))


def test_the_robots_map_from_painted_furniture(report):
    """The robot's map painted with the furniture as MuJoCo has it (`world.props()`, each box's voxels filled in
    its kind's colour, the room seen through round them): the robot's map's things and the classifier tell each
    piece what it affords, its place and its convex hull on the floor - a chair's its seat's and its back's -
    within a voxel's diagonal of MuJoCo's; the bed moved 0.9 m and turned 0.5 rad as well."""
    from machine.way import affordance
    from machine.world import room
    from machine.eyes import sight
    body, world = _room()
    try:
        for label in ('as laid', 'the bed moved'):
            world._mj.mj_forward(world.model, world.data)
            props = world.props()
            things = _painted(voxels.Map(sight.Keep().map.means_of, PAINTED_M), props)
            for name, affords, at in (('chair', 'chair', room.CHAIR_AT), ('low chair', 'chair', room.CHAIR_LOW_AT),
                                      ('table', 'seat', room.TABLE_AT), ('bed', 'bed', room.BED_AT)):
                at = (world.model.body('bed').pos[0], world.model.body('bed').pos[2]) if name == 'bed' else at
                laid = min((b for b in props if b[0] in ('wood', 'bed')), key=lambda b: math.dist((b[1][0], b[1][2]), at)
                           + 10.0 * (b[0] != ('bed' if name == 'bed' else 'wood')))
                found = nearest(things, affords, (laid[1][0], laid[1][2]))
                whole = lambda b, among: [b] + ([affordance.back_of(b, among)] if affords == 'chair' else [])
                told = None if found is None else _hull(whole(found[1], things))
                truth = _hull(whole(laid, props))
                off = math.inf if told is None else math.dist(told.mean(axis=0), truth.mean(axis=0))
                hull = math.inf if told is None else _apart(told, truth)
                cell = math.hypot(PAINTED_M, PAINTED_M)
                report.check('%s: the %s told a %s, its place and hull as MuJoCo has it within a voxel' % (label, name, affords),
                             off <= cell and hull <= cell, '%.3f m off, hull %.3f m' % (off, hull) if found else 'not told')
            yaw = 0.5
            bed = world.model.body('bed')
            bed.pos[:], bed.quat[:] = (-0.9, room.BED[1], 1.2), (math.cos(yaw / 2.0), 0.0, math.sin(yaw / 2.0), 0.0)
            world._room_props = None
    finally:
        body.close()


def axis(half, R):
    """The turn of a box's longer floor axis, rad in [0, pi)."""
    k = 0 if half[0] >= half[2] else 2
    return math.atan2(R[0][k], R[2][k]) % math.pi


def _turned(yaw):
    """A box turned `yaw` about the vertical."""
    return ((math.cos(yaw), 0.0, math.sin(yaw)), (0.0, 1.0, 0.0), (-math.sin(yaw), 0.0, math.cos(yaw)))


def _walked_turn(curve):
    """The robot's curve's fastest turn walked, rad/s: each sample's speed over the radius of the circle
    through it and its neighbours."""
    p = curve[:, :2]
    a, b, c = p[1:-1] - p[:-2], p[2:] - p[1:-1], p[2:] - p[:-2]
    k = 2.0 * np.abs(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]) / np.maximum(np.hypot(*a.T) * np.hypot(*b.T) * np.hypot(*c.T), 1e-12)
    return float((curve[1:-1, 3] * k).max(initial=0.0))


def test_the_robots_way_walked_through(report):
    """The robot's way to the chair's and the bed's stages from house.py's spots on the lodge's cells, costed and
    opened before the dock's face (`route.costs`): every curve's samples lie in free cells, each walked
    within its turn (`route.TURN`: its speed over the circle through it and its neighbours), the
    robot's stops the corners no arc rounds, most rounded, its stage last; to a walled-off goal and from
    inside a grown prop its stops are `route.way`'s corners, no curve; a plan within a look of the robot's
    eyes (`sight.LOOK_S`), timed."""
    from machine.way import dock, furniture, route
    from machine.texts import maneuver
    from machine.world import physics
    from machine.eyes import sight
    from machine.process import worker
    from tools.sim import house
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    s = worker.session()
    g = s['g']
    while g['t'] < 0.1:
        worker.stepped(s)
    floor = min(float(f['sole'][1]) for f in g['s']['feet'])
    here = (float(g['world'].data.qpos[0]), float(g['world'].data.qpos[2]))
    off, turned, last, rounded, kept, took = 0, 0.0, True, 0, 0, []
    for verb in ('sit_chair', 'lie_bed'):
        found = furniture.nearest(g, verb)
        laid = dock.docked(here, g['things'], floor, verb, found[6], maneuver.standoff(verb))
        # a way to no stage is none: walked to a NaN stage the suite died
        report.check('%s docked from the robot\'s start' % verb, laid is not None, 'stage %s' % ((laid or {}).get('stage'),))
        if laid is None:
            continue
        to = laid['stage']
        box = found[6]
        cost = route.costs(g['things'], floor, None, int(box[4]) if box is not None else -1, laid['face'])
        cells = np.isinf(cost)
        for x, z in house.spots():
            corners, spent = route.way((x, z), to, cost), []
            for _ in range(PLANNED):
                t0 = time.perf_counter()
                stops, curve, _held = route.planned((x, z), 0.0, True, to, cost)
                spent.append(time.perf_counter() - t0)
            took.append(min(spent))
            off += int(route.barred(cells, [tuple(q) for q in curve[:, :2]]))
            turned = max(turned, _walked_turn(curve) if len(curve) > 2 else 0.0)
            last = last and stops[-1] == to and stops == corners[len(corners) - len(stops):]
            rounded += len(corners) - len(stops)
            kept += len(stops) - 1
    report.check("no curve's sample blocked past a free one, each walked within the robot's turn", off == 0 and turned <= route.TURN + 1e-9,
                 '%d curves barred, %.3f rad/s of %.3f' % (off, turned, route.TURN))
    report.check("the robot's stops `way`'s corners no arc rounds, most rounded, its stage last", last and rounded > kept,
                 '%d corners rounded, %d kept' % (rounded, kept))
    report.check('a plan within a look (%.1f s)' % sight.LOOK_S, max(took) < sight.LOOK_S,
                 'each its least of %d: median %.1f ms, most %.1f ms over %d plans'
                 % (PLANNED, 1e3 * float(np.median(took)), 1e3 * max(took), len(took)))
    cells = route.blocked(g['things'], floor)
    walled = cells.copy()
    goal = route.cell(-0.2, 1.4)
    walled[goal[0] - 3:goal[0] + 4, goal[1] - 3:goal[1] + 4] = True
    walled[goal[0] - 2:goal[0] + 3, goal[1] - 2:goal[1] + 3] = False
    edge_ = [(-1.9, -1.0), (1.5, 0.8)]
    same = [(route.planned(p, 0.0, True, to_, c)[:2], route.way(p, to_, c)) for p, to_, c in (
        (edge_[0], route.centre(*goal), np.where(walled, np.inf, 1.0)), (edge_[1], (-0.35, 1.8), np.where(cells, np.inf, 1.0)))]
    (walled_, _w), (grown, way_) = same
    report.check("to a walled-off goal `way`'s corners, no curve; from inside the chair's grown cells the robot's stops the corners"
                 " no arc rounds, its curve out through its own cells", walled_[0] == _w and not len(walled_[1])
                 and grown[0] == way_[len(way_) - len(grown[0]):] and not route.barred(cells, [tuple(q) for q in grown[1][:, :2]]),
                 [(stops, len(curve), way) for (stops, curve), way in same])


def test_the_robots_things_fill_its_registry(report):
    """The robot's things into its registry (`machine.eyes.registry`): looked round, each look the room's boxes
    (`world.props()`, the stand-in's) seen from the head that looked, the chair (a seat with a back), the table (a seat)
    and the bed (a bed) hold slots its buses take within 0.3 m of where they stand."""
    from machine.world import physics, room
    from machine.eyes import registry, sight
    body, world = _room()
    try:
        slots = registry.laid()
        for k in range(LOOKS):
            stood(world, math.tau * k / LOOKS)
            registry.seen(slots, world.props(), head(world), k * sight.LOOK_S)
        boxes = registry.boxes(slots)
        kinds = sorted({b[0] for b in boxes})
        for name, affords, at in (('chair', 'chair', room.CHAIR_AT), ('table', 'seat', room.TABLE_AT), ('bed', 'bed', room.BED_AT)):
            found = nearest(boxes, affords, at)
            report.check('the %s holds a slot the robot\'s buses take within 0.3 m of where it stands, a %s' % (name, affords),
                         found is not None and found[0] < 0.3,
                         '%s of %d slots, %s' % ('%.2f' % found[0] if found else 'none', len(boxes), kinds))
    finally:
        physics.SIGHT = 0.0
        body.close()


ROSTER = [test_the_robots_map_is_the_room, test_the_robots_way_walked_through,
          test_the_robots_kinds_from_their_boxes, test_the_robots_map_from_painted_furniture, test_the_robots_things_fill_its_registry]


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
