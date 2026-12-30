"""The floor's relief as the robot's eyes lay it (`machine.eyes.relief`): a flight told of its looks.

A flight's risers and treads told of a look's points - made here, no picture drawn - and of its stereo's own at the
lodge's loft stair; what is no step told as none; the profile laid into the robot's frame's map on the lane its loop
asks; the C (`vision_relief.c`) and its numpy twins the same bits."""
import math
import sys

import numpy as np

from tools.dev.focus import chosen
from gynoid_kit import Report
import test_sight
from descent_kit import test_a_landing_is_drawn_to_a_treads_own_end_alone, test_a_step_down_is_laid_as_a_humans
from look_laid_kit import test_a_look_is_laid_where_the_estimate_puts_the_robot


def _points(levels, edges, start, end, smear=0.0):
    """A look's points on a floor of `levels` between the risers at `edges` (m along +z from x 0, `start` to `end`), a
    lane 0.4 m wide: its tops on a 1.3 cm lattice, each 4 mm off level by its place, its risers' faces, and `smear` of
    the 4 cm before a riser up told at the level over it - a nosing's edge drawn out by the stereo's window."""
    z, x = np.meshgrid(np.arange(start, end, 0.013), np.arange(-0.2, 0.2, 0.013), indexing='ij')
    z, x = z.ravel(), x.ravel()
    k = np.searchsorted(np.asarray(edges), z, side='right')
    y = np.asarray(levels)[k] + 0.004 * np.sin(12.9898 * np.arange(len(z)))
    ahead = np.asarray(list(edges) + [math.inf])[k] - z
    up = np.asarray(list(levels) + [levels[-1]])[k + 1] > np.asarray(levels)[k]
    y = np.where(up & (ahead < 0.04) & (np.arange(len(z)) % 100 < 100 * smear), np.asarray(list(levels) + [0.0])[k + 1], y)
    faces = [np.column_stack([fx, fy, np.full(fx.shape, e)]).reshape(-1, 3) for e, lo, hi in zip(edges, levels, levels[1:])
             for fx, fy in [[a.ravel() for a in np.meshgrid(np.arange(-0.2, 0.2, 0.013),
                                                           np.arange(min(lo, hi), max(lo, hi), 0.013))]]]
    return np.concatenate([np.column_stack([x, y, z])] + faces)


def test_the_robots_treads_from_its_looks_points(report):
    """The floor's relief (`machine.eyes.relief`) of points alone, no picture drawn: a flight's risers told at their
    places and each tread one level, the floor unseen before it the level the robot stands on; a nosing's smear
    passed; nothing told of a level floor, a sill, a block past the robot's climb and a slope; a flight down told at
    the edges its treads end on; what stood on the way forgotten once the floor is seen there again; the profile laid
    into the robot's frame's map (`relief.laid`) on the lane its loop asked (`relief.asked`), a floor told by a scene
    left as told."""
    from machine.eyes import relief
    from machine.law import modal
    from machine.world.floor import RISE_M, RUN_M, STEPS
    eye, edges = np.array([0.0, 1.57, 0.0]), [0.6 + k * RUN_M for k in range(STEPS)]
    levels = [k * RISE_M for k in range(STEPS + 1)]

    def told(cases, floor: float | None = 0.0, lane=(0.0, 0.0, 0.0, 1.0, 0.0)):
        kept = relief.Relief()
        for pts in cases:
            kept.add(pts, eye)
        return kept, kept.seen(lane + (floor,))

    _kept, flight = told([_points(levels, edges, 0.7, 2.3, smear=0.15)] * 2)
    risers = [(a, flight[n + 1][1] - r) for n, (a, r) in enumerate(flight[:-1]) if flight[n + 1][0] == a]
    report.check('a flight seen from its first tread on tells its upper risers within a cell, each rise within 5 mm',
                 len(risers) == STEPS and all(abs(a - e) <= relief.CELL_M + 1e-9 and abs(rise - RISE_M) <= 0.005
                                              for (a, rise), e in list(zip(risers, edges))[1:]),
                 'risers %s' % [(round(a, 2), round(r, 3)) for a, r in risers])
    report.check('the riser hidden before the first tread seen is told where that tread is first seen, on the floor the robot stands on',
                 len(risers) == STEPS and 0.6 <= risers[0][0] <= 0.7 + relief.CELL_M and abs(risers[0][1] - RISE_M) <= 0.005,
                 'the first riser %s' % (risers[:1],))
    past = _points(levels, edges, 0.7, 2.3)
    _kept, hidden = told([past[past[:, 2] >= 0.7]] * 2)
    report.check('a riser whose face was never seen is told where its tread is first seen',
                 len(hidden) > 2 and abs(hidden[1][0] - 0.7) <= relief.CELL_M + 1e-9, 'the first riser at %s' % (hidden[1:2],))
    kept, _all = told([_points(levels, edges, 0.2, 2.3)] * 2)
    mid = kept.seen((0.0, 1.3, 0.0, 1.0, 0.0, levels[2]))
    report.check('a lane begun on the flight, its sole\'s level given, starts on the treads seen behind it and tells the risers ahead',
                 [abs(a + 1.3 - e) <= relief.CELL_M + 1e-9 for (a, _r), e in zip([p for n, p in enumerate(mid[:-1]) if mid[n + 1][0] == p[0]], edges)] == [True] * STEPS,
                 'risers at %s of the flight' % [round(a + 1.3, 2) for n, (a, _r) in enumerate(mid[:-1]) if mid[n + 1][0] == a])
    report.check('a tread is told one level at both its ends',
                 all(flight[n][1] == flight[n + 1][1] for n in range(0, len(flight), 2)), '%d breakpoints' % len(flight))
    _kept, whole = told([_points(levels, edges, 0.2, 2.3, smear=0.15)] * 2, floor=None)
    first = [a for n, (a, _r) in enumerate(whole[:-1]) if whole[n + 1][0] == a]
    report.check('seen from its floor on, every riser is told within a cell with no floor given',
                 len(first) == STEPS and all(abs(a - e) <= relief.CELL_M + 1e-9 for a, e in zip(first, edges)),
                 'risers at %s' % [round(a, 2) for a in first])
    _kept, high = told([_points([0.025] + levels[1:], edges, 0.3, 2.3)] * 2)
    first = [a for n, (a, _r) in enumerate(high[:-1]) if high[n + 1][0] == a]
    report.check('a floor read 2.5 cm high before the flight is the floor\'s own, no riser\'s face: every riser is told, from the level the robot stands on',
                 len(first) == STEPS and all(abs(a - e) <= relief.CELL_M + 1e-9 for a, e in zip(first, edges)) and high[0][1] == 0.0,
                 'risers at %s, from %s' % ([round(a, 2) for a in first], high[:1]))
    for name, lv, ed in (('a level floor', [0.0], []), ('a sill 3.5 cm high and 4 cm long', [0.0, 0.035, 0.0], [1.0, 1.04]),
                         ('a block past the robot\'s climb', [0.0, 0.4], [1.0]),
                         ('a slope of one in ten', [0.01 * k for k in range(14)], [0.9 + 0.1 * k for k in range(13)]),
                         ('a slope of one in five', [0.004 * k for k in range(60)], [0.9 + 0.02 * k for k in range(59)]),
                         ('a slope of one in two', [0.01 * k for k in range(60)], [0.9 + 0.02 * k for k in range(59)])):
        _kept, got = told([_points(lv, ed, 0.2, 2.3)] * 2)
        report.check('%s tells no riser' % name, got == [], '%d breakpoints' % len(got))
    down = [0.6 - k * RISE_M for k in range(STEPS)]
    shadowed = _points(down, edges[:-1], 0.2, 2.0)
    shadowed = shadowed[~np.any([(shadowed[:, 2] > e) & (shadowed[:, 2] < e + 0.06) for e in edges[:-1]], axis=0)]
    _kept, fell = told([shadowed] * 2, floor=None)
    ends = [(a, fell[n + 1][1] - r) for n, (a, r) in enumerate(fell[:-1]) if fell[n + 1][0] == a]
    report.check('a flight down is told at the edges its treads end on, the floor behind each nosing unseen',
                 len(ends) == STEPS - 1 and all(abs(a - e) <= relief.CELL_M + 1e-9 and abs(rise + RISE_M) <= 0.005
                                                for (a, rise), e in zip(ends, edges)),
                 'risers %s' % [(round(a, 2), round(r, 3)) for a, r in ends])
    box = _points([0.0, 0.2, 0.0], [1.0, 1.3], 0.2, 2.3)
    kept, stood_there = told([box] * 2)
    for _look in range(relief.KEPT // 2):
        kept.add(_points([0.0], [], 0.2, 2.3), eye)
    report.check('what stood on the way is forgotten once the floor is seen there again',
                 len(stood_there) == 6 and kept.seen((0.0, 0.0, 0.0, 1.0, 0.0, 0.0)) == [],
                 '%d breakpoints with the box, %d after' % (len(stood_there), len(kept.seen((0.0, 0.0, 0.0, 1.0, 0.0, 0.0)))))
    g = {'fr': np.zeros(modal.FRAME), 'est': {'pos': np.array([0.02, 0.9, 0.1])}, 'heading': 0.0,
         's': {'feet': [{'sole': (0.0, 0.0, 0.1)}] * 2}}
    lane = relief.asked(g)
    relief.laid(g, (lane, flight, None))
    fr, again = g['fr'], relief.asked({**g, 'est': {'pos': np.array([0.05, 0.9, 0.7])}})
    report.check('the profile is laid into the robot\'s frame\'s map on the lane asked, and the lane kept as it walks on',
                 fr[modal.MAP_N] == len(flight) and tuple(fr[modal.MAP_AT]) == lane[:2] and tuple(fr[modal.MAP_WAY]) == lane[2:4]
                 and np.allclose(fr[modal.MAP_RISE][:len(flight)], [r for _a, r in flight]) and again[:4] == lane[:4]
                 and abs(again[4] - 0.6) < 1e-9, 'MAP_N %d, the lane %s, then %s' % (fr[modal.MAP_N], lane, again))
    from machine.way import flight
    on, off = {**g, 'est': {'pos': np.array([0.02, 0.9, 0.9])}}, {**g, 'est': {'pos': np.array([0.02, 0.9, 2.4])}}
    report.check('laid so the flight tells its pace: no faster than a run a step on it, as asked where less is asked, off it, back and at rest',
                 g['flight'] is not None and abs(g['flight'][6] - RUN_M) <= relief.CELL_M + 1e-9
                 and [flight.paced(on, (v, 0.0, 0.0))[0] for v in (1.17, 0.3)] == [g['flight'][6] * flight.STEPS_HZ, 0.3]
                 and flight.paced(off, (1.17, 0.0, 0.1)) == (1.17, 0.0, 0.1) and flight.paced(on, (-0.3, 0.0, 0.0))[0] == -0.3
                 and flight.paced(on, (0.0, 0.0, 0.0))[0] == 0.0 and flight.paced({**on, 'flight': None}, (1.17, 0.0, 0.0))[0] == 1.17,
                 'the flight %s, paced %.2f m/s' % (None if g['flight'] is None else tuple(round(v, 2) for v in g['flight']), flight.paced(on, (1.17, 0.0, 0.0))[0]))
    aside = relief.asked({**g, 'est': {'pos': np.array([0.27, 0.9, 0.7])}})
    report.check('drifted beside its lane the robot keeps it, moved aside under it, its start along it as it was',
                 abs(aside[0] - 0.27) < 1e-9 and aside[1:4] == lane[1:4] and abs(aside[4] - 0.6) < 1e-9, 'the lane %s' % (aside,))
    steps = [('stairs', (0.3, 0.1, 0.75), (0.05, 0.05, 0.05), None), ('stairs', (0.9, 0.1, 0.75), (0.05, 0.05, 0.05), None),
             ('stool', (0.0, 0.3, 0.75), (0.1, 0.25, 0.1), None)]
    own = relief.trodden(g['floor_feet'], steps)
    report.check('a piece of a tread\'s top within the robot\'s radius of the lane is the floor\'s own, one further off and a stool on the tread are not',
                 [t[1][0] for t in own] == [0.9, 0.0], 'kept as bars: %s' % [(t[0], t[1][0]) for t in own])
    turned = relief.asked({**g, 'heading': 0.5})
    relief.laid(g, (turned, [], 0.5))
    report.check('turned off its lane the robot asks a new one, and with no riser seen its eyes\' floor is forgotten',
                 turned[:2] == (0.02, 0.1) and fr[modal.MAP_N] == 0.0 and g['floor_seen'] is None, 'the lane %s' % (turned,))
    g['floor_told'], fr[modal.MAP_N] = True, 4.0
    relief.laid(g, (lane, flight, None))
    report.check('a floor told by a scene is left as told', fr[modal.MAP_N] == 4.0, 'MAP_N %d' % fr[modal.MAP_N])


def test_the_robots_treads_at_the_loft_stair(report):
    """The lodge's loft stair as the robot's eyes lay it (`machine.eyes.relief`): posed 0.6 m before its first riser
    and headed up it, four looks level and four down by its gaze's lower row, its stereo's points into its map - all
    five risers told within two cells of where they are built, each rise within 2 cm of the stair's own."""
    from machine.world import physics, room
    from machine.world.floor import RISE_M, RUN_M, STEPS
    from machine.body import figure, tipped
    from machine.eyes import gaze, relief, sight, sight_eyes
    body, world = test_sight._room()
    try:
        eyes, keep, before = sight_eyes.Eyes(world), sight.Keep(), 0.6
        world.reset(figure.stand(), where=(room.LOFT_X, figure.standing(), room.LOFT_FROM + before),
                    turn=tipped.rested(math.cos(math.pi / 2.0), math.sin(math.pi / 2.0)))
        for _look in range(4):
            for gz in ((0.0, 0.0, 0.0), (0.0, gaze.HALF[1], 0.0)):
                gaze.aimed(world, gz)
                keep.took(*eyes.stereo(world, test_sight.head(world), gz))
        told = keep.relief.seen((room.LOFT_X, room.LOFT_FROM + before, 0.0, -1.0, 0.0, 0.0))
        risers = [(a, told[n + 1][1] - r) for n, (a, r) in enumerate(told[:-1]) if told[n + 1][0] == a]
        built = [before + k * RUN_M for k in range(STEPS)]
        report.check('the loft stair\'s five risers are told within 4 cm of where they stand, each rise within 2 cm',
                     len(risers) == STEPS and all(abs(a - b) <= 2.0 * relief.CELL_M + 1e-9 and abs(rise - RISE_M) <= 0.02
                                                  for (a, rise), b in zip(risers, built)),
                     'risers %s, built at %s rising %.2f' % ([(round(a, 2), round(r, 3)) for a, r in risers],
                                                             [round(b, 2) for b in built], RISE_M))
    finally:
        physics.SIGHT = 0.0
        body.close()


def test_the_reliefs_c_is_its_twin(report):
    """The relief's C (`tools.cores.vision_relief`) against its numpy twins (`relief.add_twin`, `along_twin`): three
    looks of a flight with points past every bound - too low, too high, too near, too far, off the grid - into rings
    that wrap, then lanes along, across and askew, one off the grid's edge: the rings, their next places and the bins'
    tops the same bits."""
    from machine.eyes import relief, voxels
    from machine.world.floor import RISE_M, RUN_M, STEPS
    from tools.cores import vision_relief
    eye = np.array([0.0, 1.57, 0.0])
    flight = _points([k * RISE_M for k in range(STEPS + 1)], [0.6 + k * RUN_M for k in range(STEPS)], 0.2, 2.3, smear=0.15)
    stray = np.array([[0.0, -2.0, 1.0], [0.0, 2.0, 1.0], [0.0, 1.5, 0.1], [0.0, 0.0, 4.0], [9.0, 0.0, 1.0], [0.0, 0.0, -9.0],
                      [voxels.X_M[0], 0.1, 1.0], [0.3, math.nan, 1.0]])
    c, twin = relief.Relief(), relief.Relief()
    if vision_relief.add(flight[:1], eye, c.y, c.to, relief._BOUNDS) is None:
        report.skip('the relief\'s C is its twin', 'no C compiler here')
        return
    relief.add_twin(flight[:1], eye, twin.y, twin.to)
    for look in range(3):
        pts = np.ascontiguousarray(np.concatenate([flight + 0.001 * look, stray, flight[::3]]))
        vision_relief.add(pts, eye, c.y, c.to, relief._BOUNDS)
        relief.add_twin(pts, eye, twin.y, twin.to)
    report.check('three looks leave the same rings and next places, bit for bit',
                 c.y.tobytes() == twin.y.tobytes() and c.to.tobytes() == twin.to.tobytes(),
                 '%d heights kept, %d cells written past their ring' % (int((~np.isnan(c.y)).sum()), int((~np.isnan(c.y)).all(axis=2).sum())))
    told = (voxels.X_M[0], voxels.Z_M[0], relief.CELL_M, relief.SHARE)
    for name, at, way in (('along', (0.0, 0.0), (0.0, 1.0)), ('across', (-0.5, 1.0), (1.0, 0.0)),
                          ('askew', (0.1, 0.3), (math.sin(0.4), math.cos(0.4))), ('off the grid\'s edge', (3.4, 4.0), (0.6, 0.8))):
        bins = (-50, 175, int(round(relief.LANE_M / relief.CELL_M)), relief.SEEN)
        got, want = vision_relief.along(c.y, at + way, bins, told), relief.along_twin(twin.y, at, way, bins)
        report.check('a lane %s is told the same tops' % name, got is not None and np.array_equal(got, want, equal_nan=True),
                     '%d of %d bins seen' % (int((~np.isnan(want)).sum()), len(want)))


def _stood_at(where, yaw, seconds, asked=0.0, on=1.5):
    """The robot's loop with its eyes on in the lodge, set down at `where` (x, z) headed `yaw` rad and standing `seconds`,
    then `asked` m/s ahead for `on` s where one is: (its floor's map as it stood, [(time, the bow asked, rad)] each
    pass, whether it fell, its neck's angle off its posture's - the one that holds its head level as it stands, its
    back hollow or straight -, how far it then went, m)."""
    from machine.world import physics
    physics.ROOM = physics.SIGHT = 1.0
    from machine.process import set_down, worker
    s = worker.session()
    try:
        g = s['g']
        set_down.place_robot(s, where=(where[0], float(g['world'].data.qpos[1]), where[1]), yaw=yaw, zero_vel=True)
        bows, until = [], g['t'] + seconds
        while g['t'] < until and s['fallen_at'] is None:
            worker.stepped(s)
            bows.append((float(g['t']), float(g.get('bow', 0.0))))
        data = g['world'].data
        neck = float(data.qpos[int(g['world'].model.joint('neck').qposadr[0])]) - float(g['posture'][g['cervical'][0]])
        stood, fr = data.qpos[:3].copy(), g['fr'].copy()
        worker.apply(s, {'twist': (asked, 0.0, 0.0)})
        while asked and g['t'] < until + on and s['fallen_at'] is None:
            worker.stepped(s)
        return fr, bows, s['fallen_at'] is not None, neck, math.hypot(data.qpos[0] - stood[0], data.qpos[2] - stood[2])
    finally:
        worker.close_session(s)
        physics.ROOM = physics.SIGHT = 0.0


def test_the_robots_head_bows_to_a_stairs_foot(report):
    """The robot's loop at the loft stair (`foot.footing`, `motion.control`): set down 0.3 m before the first riser and
    headed up it, its eyes show the lane from the second tread on; its head bows to the veiled foot, 20 degrees at the
    most, and its floor's map then holds all five risers within 4 cm of where they are built, each rise within 2 cm.
    Asked ahead it goes on to the stair, its treads the floor's own to its cocoon. Toward the stool, whose foot no look
    unveils, the head bows once and is up again, and the cocoon holds it short as ever; on the open floor never."""
    from machine.eyes import foot
    from machine.law import modal
    from machine.world import room
    from machine.world.floor import RISE_M, RUN_M, STEPS
    fr, bows, fell, neck, went = _stood_at((room.LOFT_X, room.LOFT_FROM + 0.3), math.pi, 4.0, asked=0.5)
    most = max(b for _t, b in bows)
    n, along, rise = int(fr[modal.MAP_N]), fr[modal.MAP_ALONG], fr[modal.MAP_RISE]
    told = [(float(fr[modal.MAP_AT][1] + along[k] * fr[modal.MAP_WAY][1]), float(rise[k + 1] - rise[k]))
            for k in range(n - 1) if along[k] == along[k + 1]]
    built = [room.LOFT_FROM - k * RUN_M for k in range(STEPS)]
    report.check('before the stair its head bows to the foot, 8 to 20 degrees, its neck there with it, and it stands',
                 math.radians(8.0) <= most <= foot.BOW_RAD + 1e-9 and abs(neck - bows[-1][1]) < math.radians(3.0) and not fell,
                 'the bow at most %.1f deg, the neck %.1f at the end' % (math.degrees(most), math.degrees(neck)))
    report.check('its floor\'s map then holds the stair\'s five risers within 4 cm, each rise within 2 cm',
                 len(told) == STEPS and all(abs(z - b) <= 0.04 and abs(r - RISE_M) <= 0.02 for (z, r), b in zip(told, built)),
                 'risers %s, built at z %s' % ([(round(z, 2), round(r, 3)) for z, r in told], [round(b, 2) for b in built]))
    report.check('asked ahead it goes on to the stair, its treads no bar to it (`relief.trodden`)', went >= 0.1,
                 '%.2f m in 1.5 s' % went)
    _fr, bows, fell, _neck, went = _stood_at((-0.2, -0.5), math.pi / 2.0, 7.0, asked=0.5, on=4.0)
    short = room.STOOL_AT[0] - room.STOOL_R + 0.2 - 0.1
    most, last = max(b for _t, b in bows), bows[-1][1]
    report.check('toward the stool its head bows once and is up again, and asked ahead it is held short of it',
                 most > math.radians(8.0) and last == 0.0 and not fell and went < short,
                 'the bow at most %.1f deg, %.1f at the end; %.2f m gone of the %.2f to 0.1 m before the stool' % (
                     math.degrees(most), math.degrees(last), went, short))
    _fr, bows, fell, _neck, _went = _stood_at((0.0, 0.0), 0.0, 3.0)
    report.check('on the open floor its head never bows', max(b for _t, b in bows) == 0.0 and not fell,
                 '%d passes' % len(bows))


ROSTER = [test_the_robots_treads_from_its_looks_points, test_the_robots_treads_at_the_loft_stair, test_the_reliefs_c_is_its_twin,
          test_a_look_is_laid_where_the_estimate_puts_the_robot,
          test_the_robots_head_bows_to_a_stairs_foot, test_a_step_down_is_laid_as_a_humans,
          test_a_landing_is_drawn_to_a_treads_own_end_alone]


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
