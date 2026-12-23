"""The robot's eyes against the room: its map's things and slots against props, its way to the chair.

A look round the lodge standing; each prop's nearest told thing, its centre, its sizes and its long
axis' turn off the prop's; the robot's registry's slots; its way to the chair's stage planned on the
robot's things against the props'.

    python -X utf8 tools/sim/eyes.py [--looks 25]       # a look round standing, the robot's things against the props
    python -X utf8 tools/sim/eyes.py --camera           # its fake camera's frames (`sight.Eyes.shot`), not its stereo's
    python -X utf8 tools/sim/eyes.py --at 0 0 --at 1.5 0.3 --column 0.55 -0.8   # round from where it walks
    python -X utf8 tools/sim/eyes.py --objects --near 1.5 0.8                    # its segmenter's objects in its things
    python -X utf8 tools/sim/eyes.py --errand           # its loop: a turn in place, then told to sit, then to lie
"""
import argparse
import math
import sys
import time

import numpy as np

from machine import blas

#: A thing told within this of a prop is its.
NEAR_M = 0.5
#: How far round a point its voxels' column, and its things, are told, m.
COLUMN_M, ROUND_M = 0.2, 0.6


def _room():
    from machine.world import physics
    physics.ROOM = physics.SIGHT = 1.0
    from machine import Machine
    from machine.rig.modes import DYNAMIC
    body = Machine.discover('gynoid', execution_mode=DYNAMIC)
    world = next(n.world for n in body.others + list(a.node for a in body.actuators.values()) if hasattr(n, 'world'))
    return body, world


def _stood(world, heading, at=(0.0, 0.0)):
    from machine.body import figure
    world.reset(figure.stand(), where=(at[0], figure.standing(), at[1]),
                turn=figure.rested(math.cos(heading / 2.0), math.sin(heading / 2.0)))


def _looked(world, sights, keep, slots, a, k):
    """One look at step `k` of `a.looks` in `eyes.py`, at `a.gaze` and the downward row where `a.gaze` is at rest."""
    from machine.eyes import gaze, registry, sight
    _stood(world, math.tau * k / a.looks + math.radians(a.turn), (a.at or [(0.0, 0.0)])[k // a.looks])
    hb = world.model.body('head').id
    head = {'pos': np.array(world.data.xpos[hb]), 'quat': np.array(world.data.xquat[hb])}
    base = tuple(math.radians(v) for v in a.gaze)
    rows = (base, (base[0], gaze.HALF[1], base[2])) if base == (0.0, 0.0, 0.0) and not a.camera else (base,)
    took = 0.0
    for r_idx, gz in enumerate(rows):
        gaze.aimed(world, gz)
        t0 = time.perf_counter()
        keep.took(*(sights.shot(world, head) if a.camera else sights.stereo(world, head, gz)))
        took += time.perf_counter() - t0
        registry.seen(slots, sight.told(keep), head, (2 * k + r_idx) * sight.LOOK_S)
    return took, sight.eye_pose(head)[0]


def axis(half, R):
    """The turn of a box's longer floor axis, rad in [0, pi)."""
    k = 0 if half[0] >= half[2] else 2
    return math.atan2(R[0][k], R[2][k]) % math.pi


def visible(props, eye, floor_m, ceil_m, far_m):
    """The props the robot's eyes could take in from `eye`: standing above `floor_m`, under `ceil_m`, their
    nearest point within `far_m`."""
    from machine.eyes import registry
    out = []
    for p in props:
        if len(p) < 4 or len(p[1]) != 3 or np.size(p[2]) != 3 or np.size(p[3]) != 9:
            continue
        kind, c, h, R = p[0], np.array(p[1], float), np.array(p[2], float), np.array(p[3], float).reshape(3, 3)
        near = registry.nearest(c[None], h[None], R[None], eye)[0]
        if c[1] + h[1] > floor_m and c[1] - h[1] < ceil_m and blas.norm(near - eye) <= far_m:
            out.append((kind, c, h, R))
    return out


def column(chart, x, z, r=COLUMN_M):
    """The robot's map's evidence over the floor within `r` m of (x, z), a layer a row up to a metre: the points
    in its voxels, the looks that told them and that saw through them, how many are occupied - where a thing is
    lost."""
    from machine.eyes import voxels
    cx = voxels.X_M[0] + (np.arange(chart.nx) + 0.5) * chart.voxel
    cz = voxels.Z_M[0] + (np.arange(chart.nz) + 0.5) * chart.voxel
    disc, occ = np.hypot(cx[:, None] - x, cz[None, :] - z) <= r, chart.occupied()
    for j in range(chart.ny):
        lo = voxels.FLOOR_M + j * chart.voxel
        if lo < 1.0:
            print('  %.2f-%.2f m: points %5d, told %3d, free %3d, occupied %d of %d' % (
                lo, lo + chart.voxel, chart.hits[:, j][disc].sum(), chart.told[:, j][disc].sum(),
                chart.free[:, j][disc].sum(), occ[:, j][disc].sum(), disc.sum()))


def near(things, x, z, r=ROUND_M):
    """The robot's things whose footprint lies within `r` m of (x, z): each one's kind, class (`wholes.named`), box,
    top and bottom, whether it is seen clear over, seats the robot, has a back (`affordance`)."""
    from machine.eyes import wholes
    from machine.way import affordance
    names = wholes.named(things)
    for t, name in zip(things, names):
        if affordance.distance(t, (x, z)) <= r:
            print('  %-7s %-9s c(%5.2f %4.2f %5.2f) half(%.2f %.2f %.2f) top %.2f bottom %.2f clear %.0f sits %d backed %d' % (
                t[0], name, *t[1], *t[2], affordance.top(t), affordance.bottom(t), float(t[5]) if len(t) > 5 else 1.0,
                affordance.sits(t, things), affordance.backed(t, things)))


def matched(props, told):
    """[(prop, its nearest told thing or None, centre off (m), sizes off (m), its axis off (rad))]."""
    from machine.way import affordance
    from machine.eyes import voxels
    out = []
    for kind, c, h, R in props:
        best = None
        for t in told:
            tc = np.array(t[1], float)
            d = math.hypot(tc[0] - c[0], tc[2] - c[2])
            # the prop's centre within the told box, a cell round, before the nearest centre
            reach = affordance.within(t, (kind, c, (0.0, 0.0, 0.0), R))
            inside = bool((reach[:, 0] >= -np.array([t[2][0], t[2][2]]) - voxels.CELL_M).all()
                          and (reach[:, 1] <= np.array([t[2][0], t[2][2]]) + voxels.CELL_M).all())
            if best is None or (inside, -d) > (best[2], -best[0]):
                best = (d, t, inside)
        if best is None or (best[0] > NEAR_M and not best[2]):
            out.append(((kind, c, h, R), None, math.inf, math.inf, math.inf))
            continue
        d, t, _inside = best
        th, tR = np.array(t[2], float), np.array(t[3], float).reshape(3, 3)
        sizes = float(np.abs(np.sort(th[[0, 2]]) - np.sort(h[[0, 2]])).max())
        turn = abs(math.remainder(axis(th, tR) - axis(h, R), math.pi)) if abs(h[0] - h[2]) > 0.1 else 0.0
        out.append(((kind, c, h, R), t, d, sizes, turn))
    return out


def _told_props(props, told):
    """Each of `props` beside the thing told nearest it, how far off they are in the middle, and what is told that is none."""
    print('%-8s %-24s %-8s %8s %8s %8s' % ('prop', 'at', 'told', 'off m', 'sizes m', 'turn deg'))
    rows = matched(props, told)
    for (kind, c, _h, _R), t, d, sizes, turn in sorted(rows, key=lambda r: (r[1] is not None, r[2])):
        said = (t[0], '%.2f' % d, '%.2f' % sizes, '%.0f' % math.degrees(turn)) if t else ('-',) * 4
        print('%-8s (%5.2f %4.2f %5.2f) %-8s %8s %8s %8s' % (kind, c[0], c[1], c[2], *said))
    found = [r for r in rows if r[1] is not None]
    strays = [t for t in told if id(t) not in {id(r[1]) for r in found}]
    off, sizes, turn = (np.median([r[k] for r in found]) if found else math.nan for k in (2, 3, 4))
    print('told: %d of %d props within %.1f m; centre off median %.2f m, sizes %.2f, turn %.0f deg; %d things no prop\'s'
          % (len(found), len(props), NEAR_M, off, sizes, math.degrees(turn), len(strays)))
    for t in sorted(strays, key=lambda t: -float(np.prod(t[2]))):
        print('   stray %-7s at (%5.2f %4.2f %5.2f) half (%.2f %.2f %.2f)' % (t[0], *t[1], *t[2]))
    by = {}
    for (kind, *_r), t, *_m in found:
        by.setdefault(kind, []).append(t[0])
    print('kinds told by prop kind: %s' % {k: sorted(set(v)) for k, v in by.items()})


def _told_ways(world, boxes):
    """The robot's way to the chair's stage on its things `boxes` and on the world's props, and where they part."""
    from machine.way import affordance, route
    from machine.world import room
    at, props = (0.0, 0.0), list(world.props())
    seat = min((t for t in props if affordance.sits(t, props) and affordance.backed(t, props)),
               key=lambda t: math.dist((t[1][0], t[1][2]), room.CHAIR_AT))
    hn = affordance.fronts(seat, props)[0]
    out = (math.sin(hn), math.cos(hn))
    dock = (seat[1][0] + affordance.support(seat, hn) * out[0], seat[1][2] + affordance.support(seat, hn) * out[1])
    ways = {}
    for name, things in (('props', world.props()), ('its things', boxes)):
        cells = route.blocked(list(things), 0.0)
        d = route.staged(dock, out, route.STRAIGHT_M, cells)
        stage = (dock[0] + d * out[0], dock[1] + d * out[1])
        ways[name] = (route.way(at, stage, np.where(cells, np.inf, 1.0)), cells)
    truth, robot_own = ways['props'][1], ways['its things'][0]
    crossed = sum(int(truth[route.cell(x, z)]) for x, z in robot_own if 0 <= route.cell(x, z)[0] < truth.shape[0])
    print('its way to the chair on the props: %s' % ' -> '.join('(%+.2f %+.2f)' % w for w in ways['props'][0]))
    print('the robot\'s way on its things:             %s; %d of its corners in the props\' grown cells; blocked cells %d of %d'
          % (' -> '.join('(%+.2f %+.2f)' % w for w in robot_own), crossed, int(ways['its things'][1].sum()), int(truth.sum())))


def _told_near(a, keep, eyes, sources):
    """What was asked of one place: the map's evidence over `--column`, each of `sources`' things round each `--near`."""
    if a.column:
        print('the robot\'s eyes %.2f m up; its map over (%.2f, %.2f):' % (float(np.mean(eyes, axis=0)[1]), *a.column))
        column(keep.map, *a.column)
    for x, z in a.near or ():
        for label, things in sources:
            print('%s round (%.2f, %.2f):' % (label, x, z))
            near(things, x, z)


class _Face:

    """A face of a thing the robot may dock at, heading `hn` out of it: the stages `outs` m out along it, and which of them
    the robot's walk back (`backed`) and its turns from each arrival (`turned`) leave clear of `things`."""

    def __init__(self, box, hn, outs, s_dock, gaps):
        from machine.body import footprint
        from machine.eyes import voxels
        from machine.law import se2
        from machine.way import affordance, dock, wayfinder
        self.hn, self.outs, self.gaps = hn, outs, gaps
        self.n = np.array([math.sin(hn), math.cos(hn)])
        self.edge = np.array([float(box[1][0]), float(box[1][2])]) + affordance.support(box, hn) * self.n
        b = np.arange(s_dock, outs[-1] + 1e-9, 0.5 * voxels.CELL_M)
        ok = gaps(np.column_stack([self.edge + b[:, None] * self.n, np.full(len(b), hn)]),
                  footprint.reach('back')) >= wayfinder.MARGIN
        self.backed = np.array([bool(ok[b <= s + 1e-9].all()) for s in outs])
        self.turned = np.all([np.any([gaps(np.column_stack([self.edge + outs[:, None] * self.n, np.full(len(outs), hn + math.pi + a)]),
                                           footprint.swept(d, w)) >= wayfinder.MARGIN + footprint.spread(d, w)
                                      + se2.STOP_SPREAD_M * max(0.0, math.cos(a)) for w, d in dock.ways(hn + math.pi + a, hn)], axis=0)
                              for a in dock.ARRIVALS], axis=0)

    def worst_gaps(self):
        """At the furthest stage, an arrival each: the best way's gap and what it asks, m."""
        from machine.body import footprint
        from machine.law import se2
        from machine.way import dock, wayfinder
        far_pose, out = np.array([[*(self.edge + self.outs[-1] * self.n), 0.0]]), []
        for a in dock.ARRIVALS:
            far_pose[0, 2] = self.hn + math.pi + a
            out.append(max((round(float(self.gaps(far_pose, footprint.swept(d, w))[0]), 2),
                            round(wayfinder.MARGIN + footprint.spread(d, w) + se2.STOP_SPREAD_M * max(0.0, math.cos(a)), 2))
                           for w, d in dock.ways(self.hn + math.pi + a, self.hn)))
        return out

    def tell_face(self, box, across, cells, far):
        """The face said: its room aside, its stages, the first both leave clear, its cell and the walk to it, m."""
        from machine.way import affordance, route
        fits = self.backed & self.turned
        s = float(self.outs[np.argmax(fits)]) if fits.any() else None
        cell = route.cell(*(self.edge + (s or 0.0) * self.n))
        free = route.cell_free(cells, cell)
        return ('%+.0f deg: lat %.2f, backed %d of %d, turned %d, fits at %s, its cell %s, walked %s; at %.2f m out (gap, '
                'asked) by arrival %s' % (
                    math.degrees(self.hn), affordance.support(box, self.hn + 0.5 * math.pi) - across, self.backed.sum(),
                    len(self.outs), self.turned.sum(), None if s is None else round(s, 2), 'free' if free else 'barred',
                    round(float(far[cell]), 2) if free else None, self.outs[-1], self.worst_gaps()))


def _dock_why(at, things, floor, sc, box, standoff):
    """Why the robot's dock on `box` from `at` is laid or not, `dock.docked`'s steps in turn: its seat past the
    robot's legs' reach, each face's middle - how many of its stages the robot's walk back and its turns
    from each arrival leave clear, the first both do, its cell free, the robot's walk to it, m -; 'no face' without
    one."""
    from machine.body import footprint
    from machine.law import poise, se2
    from machine.moves import seated
    from machine.way import affordance, dock, furniture, route
    from machine.eyes import voxels
    across = dock.docks()[sc][0]
    over = sc == 'sit_chair' and affordance.top(box) > seated.POPLITEAL
    if over and not seated.reaches(affordance.top(box)):
        return 'its seat %.2f m up, the robot\'s legs reach no floor from it' % affordance.top(box)
    across = seated.across() if over else across
    cells = route.blocked(things, floor)
    far, s_dock = dock.walked(at, cells), poise.HALF_M + standoff
    outs = s_dock + np.arange(0.0, max(footprint.carry(180.0, w)[0] for w in (1.0, -1.0)) + voxels.CELL_M + se2.STOP_SPREAD_M,
                              0.25 * voxels.CELL_M)

    def gaps(poses, h):
        return footprint.gaps(poses, h, things, floor).min(axis=1, initial=math.inf)
    out = [_Face(box, hn, outs, s_dock, gaps).tell_face(box, across, cells, far) for hn in furniture.GOES[sc][2](box, things)]
    print_ = affordance.footprint(box)
    return out or 'no face', 'its floor %.3f, its bottom %.3f top %.3f, its footprint %s' % (
        floor, float(box[1][1]) - float(box[2][1]), float(box[1][1]) + float(box[2][1]),
        [np.round(np.asarray(p, float), 2).tolist() for p in print_])


def _looks(a):
    """`--looks`: the robot looks round, and what its map and its buses then hold is told beside the world's props."""
    from machine.way import affordance
    from machine.eyes import registry, sight, voxels
    body, world = _room()
    try:
        sights, keep, slots = sight.Eyes(world), sight.Keep(), registry.laid()
        looks = [_looked(world, sights, keep, slots, a, k) for k in range(a.looks * len(a.at or [None]))]
        took, eyes = [dt for dt, _eye in looks], [eye for _dt, eye in looks]
        props = visible(world.props(), np.mean(eyes, axis=0), voxels.FLOOR_M, voxels.CEIL_M, voxels.FAR_M)
        told, boxes = sight.told(keep), registry.boxes(slots)
        _told_near(a, keep, eyes, (('its map', told), ('its buses', boxes)))
        print('%d looks, %.1f ms each hot, the first %.1f cold; %d props the robot\'s eyes could take in, %d things told, '
              '%d slots taken by its buses (%d live)'
              % (a.looks, 1e3 * float(np.median(took[1:] or took)), 1e3 * took[0], len(props), len(told), len(boxes),
                 int((slots['rows']['on'] > 0.0).sum())))
        _told_props(props, told)
        for name, affords in (('seats', affordance.sits), ('beds', affordance.lies)):
            for label, things in (('its map', told), ('its buses', boxes), ('the props', world.props())):
                mine = [t for t in things if len(t) >= 4 and affords(t, things)]
                print("%s among %s: %d (%s)" % (name, label, len(mine), ', '.join(
                    '%s (%.1f %.1f)%s' % (t[0], t[1][0], t[1][2], '+back' if affordance.backed(t, things) else '') for t in mine)))
        _told_ways(world, boxes)
    finally:
        body.close()


def main(argv=None):
    from machine.process import placed
    # the robot's looks timed where its loop is (`placed`): a cache group of its own, this thread on
    # one core
    placed.placed(True)
    ap = argparse.ArgumentParser()
    ap.add_argument('--looks', type=int, default=25)
    ap.add_argument('--errand', action='store_true')
    ap.add_argument('--still', action='store_true', help='errand: the robot\'s gaze held at rest through its look round')
    ap.add_argument('--seconds', type=float, default=20.0, help='errand: each verb\'s seconds at most')
    ap.add_argument('--camera', action='store_true')
    ap.add_argument('--column', type=float, nargs=2, metavar=('X', 'Z'), help="the robot's map's evidence over (x, z)")
    ap.add_argument('--objects', action='store_true', help="the robot's looks' objects boxed by its segmenter (`instances`)")
    ap.add_argument('--near', type=float, nargs=2, action='append', metavar=('X', 'Z'),
                    help='the robot\'s things round (x, z), its map\'s and its buses\'')
    ap.add_argument('--at', type=float, nargs=2, action='append', metavar=('X', 'Z'),
                    help='a place the robot looks round from, where it walks (the room\'s middle without)')
    ap.add_argument('--turn', type=float, default=0.0, metavar='DEG',
                    help='the robot\'s headings looking round turned on by this: its looks laid another way, the same round')
    ap.add_argument('--gaze', type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=('ACROSS', 'DOWN', 'VERGE'),
                    help='deg: the robot\'s eyes turned so in its head each look (`gaze.aimed`), its stereo laid by it')
    a = ap.parse_args(argv)
    if a.objects:
        import os
        from machine.eyes import instances
        os.environ[instances.SEGMENT] = '1'
    if a.errand:
        from tools.sim.eyes_errand import errand
        errand(_dock_why, seconds=a.seconds, still=a.still)
    else:
        _looks(a)
    return 0


if __name__ == '__main__':
    sys.exit(main())
