"""The robot's wayfinder and its map (docs/todo/protocol.md). A gap's width across its way, what its looks told it.

The gauge's width through a doorway and the trunk's twist that fits the robot through it; the robot's
registry's slots by its looks, in and out of its eyes' frustum."""
import sys

from tools.dev.focus import chosen
from felt_kit import test_what_was_felt_cuts_the_way_into_it_alone
from gynoid_kit import Report
from machine import sown
from way_begun_kit import (test_a_turn_ended_is_not_begun_again, test_a_way_begun_beside_a_bed_goes_round_it,
                           test_the_planner_and_errand_rows_do_not_toggle)
from wayfinder_rest_kit import (test_contorted_width_impassable_and_no_oscillation_before_doorway,
                                test_crural_foothold_guard_places_foot_off_chair_crossbar,
                                test_flow_bends_by_sherman_morrison_and_bakes_past_140_ms)
from test1_doorway_kit import test_test1_door_sill_and_table_corner

#: How many rooms of boxes the narrow cells are asked in, the first with none; how many cells a side of the map.
NARROW_ROOMS, NARROW_CELLS = 8, 9


def test_the_wayfinder_gauges_the_robots_way(report):
    """The wayfinder's gauge (`machine.way.wayfinder`): the free width across the robot's way through a
    doorway and inside its post; the trunk's twist that fits the robot through a gap - none square on, past
    twice atan(depth / across) under its shoulders, the text's most past its contorted
    width."""
    import math
    import numpy as np
    from machine.way import wayfinder as w
    centre = np.array([[-0.6, 1.0, 0.0], [0.6, 1.0, 0.0], [0.0, 0.3, 0.0]])
    half = np.array([[0.1, 1.0, 0.1], [0.1, 1.0, 0.1], [0.5, 0.3, 0.5]])
    R = np.repeat(np.eye(3)[None], 3, 0)
    widths = (w.gap(centre, half, R, (0.0, 0.0), (0.0, 1.0), 0.0, 2.0), w.gap(centre, half, R, (0.0, 1.0), (0.0, 1.0), 0.0, 2.0),
              w.gap(centre, half, R, (-0.6, 0.0), (0.0, 1.0), 0.0, 2.0))
    across, depth = w.NOMINAL, w.DEPTH
    first = 2.0 * math.atan2(depth, across)
    twists = [w.sliced(f * across, across, depth) for f in (1.2, 0.99, 0.8, 0.3)]
    report.check('a doorway 1.0 m between its posts (a low box under the band not), 4.0 past them, 0 in a post; '
                 'its chest %.0f mm across, %.0f deep: twists %s deg at 1.2, 0.99, 0.8, 0.3 of it'
                 % (1e3 * across, 1e3 * depth, [round(math.degrees(t), 1) for t in twists]),
                 bool(np.allclose(widths, (1.0, 4.0, 0.0))) and twists[0] == 0.0 and twists[1] >= first
                 and twists[1] < twists[2] <= w.TWIST and twists[3] == w.TWIST
                 and math.isclose(across * math.cos(twists[2]) + depth * math.sin(twists[2]), 0.8 * across), '')
    # the room's boxes laid to a doubling's capacity (`schema.room`), the last told again: every gap the same bits
    from machine.law import schema
    rng, off, counts = np.random.default_rng(7), 0, {}
    for n in (0, 1, 3, 5, 12, 64, 65, 107):
        turn = np.linalg.qr(rng.normal(size=(n, 3, 3)))[0]
        props = [('wood', c, h, r) for c, h, r in zip(sown.uniform(rng, -3.0, 3.0, (n, 3)), sown.uniform(rng, 0.05, 0.8, (n, 3)), turn)]
        laid, plain = schema.room(props), [np.array([p[k] for p in props], float).reshape(shape)
                                           for k, shape in ((1, (-1, 3)), (2, (-1, 3)), (3, (-1, 3, 3)))]
        counts[n] = len(laid['centre'])
        for at in sown.uniform(rng, -3.0, 3.0, (24, 2)):
            way = rng.normal(size=2)
            way /= np.linalg.norm(way)
            a, b = (float(w.gap(c, h, r, at, way, 0.0, w.NOMINAL)) for c, h, r in ((laid['centre'], laid['half'], laid['R']), plain))
            off += a != b
    report.check('its room\'s boxes laid to a doubling\'s capacity gauge every gap the same to the bit: %s' % counts,
                 off == 0 and counts == {0: 0, 1: 1, 3: 4, 5: 8, 12: 16, 64: 64, 65: 128, 107: 128}, '%d gaps off' % off)


def test_the_robots_map_keeps_what_its_looks_told(report):
    """The robot's registry (`machine.eyes.registry`): three things before its looked at thrice
    confirmed, none behind it; a chair shoved at 1 m/s under the stand-in's looks (8 ms apart) kept one
    slot, moving once its drift passes the text's chi2, its velocity within 5 %; a pane 1.1 m from its twin
    never takes its slot; a thing before the robot's unseen pruned at the text's rate, its head aside;
    the lamp out of its view kept 45 s, swollen 1.5 mm/s to 120 mm, missed past them; 256 kinds in one
    look, a 257th takes the least salient's slot, not the thrice-seen one's; its buses' boxes the
    slots at 1.8."""
    import math
    import numpy as np
    from machine.eyes import registry
    from machine.law import schema
    head = {'pos': np.array([0.0, 1.6, 0.0]), 'quat': np.array([1.0, 0.0, 0.0, 0.0])}
    eye = np.eye(3)
    before = [('chair', (0.3, 0.4, 2.0), (0.2, 0.4, 0.2), eye), ('table', (-0.5, 0.7, 2.5), (0.6, 0.02, 0.4), eye),
              ('lamp', (0.8, 1.0, 2.8), (0.1, 0.5, 0.1), eye)]
    behind = [('bed', (0.0, 0.3, -2.0), (0.5, 0.2, 1.0), eye)]
    slots = registry.laid()
    for k in range(3):
        registry.seen(slots, before + behind, head, 0.1 * k)
    r = slots['rows']
    first = r['salience'][:3].tolist()
    dt, flagged = schema.REFRESH_S, None
    for n in range(1, 41):
        chair = [('chair', (0.3, 0.4, 2.0 + 1.0 * n * dt), (0.2, 0.4, 0.2), eye)]
        registry.seen(slots, chair + before[1:], head, 0.2 + n * dt)
        flagged = n if flagged is None and r['moving'][0] else flagged
    speed = float(np.linalg.norm(r['vel'][0]))
    panes = registry.laid()
    registry.seen(panes, [('glass', (0.0, 1.2, 3.0), (0.01, 1.0, 0.5), eye)], head, 0.0)
    registry.seen(panes, [('glass', (1.1, 1.2, 3.0), (0.01, 1.0, 0.5), eye)], head, 0.1)
    report.check("three things before the robot's thrice looked at: salience %.2f each, confirmed, the bed behind its none; the "
                 "chair shoved at 1 m/s one slot, moving from its %s. look at %.2f m/s; a pane's twin 1.1 m off its own slot"
                 % (first[0], flagged, speed),
                 first == [3 * registry.HIT] * 3 and all(v >= registry.CONFIRM for v in first) and int(r['on'].sum()) == 3
                 and slots['kinds'].count('chair') == 1 and flagged is not None and r['moving'][0] == 1.0
                 and math.isclose(speed, 1.0, rel_tol=0.05) and float(r['drift'][0]) > registry.MOVING
                 and slots['kinds'][:3] == ['chair', 'table', 'lamp'] and panes['kinds'].count('window') == 2
                 and panes['rows']['moving'][:2].sum() == 0.0, '%s %s %s' % (first, flagged, speed))
    looks, had, lamp = 0, float(r['salience'][1]), float(r['salience'][2])
    aside = {'pos': head['pos'], 'quat': np.array([math.cos(-0.3), 0.0, math.sin(-0.3), 0.0])}
    turned = {'pos': head['pos'], 'quat': np.array([0.0, 0.0, 1.0, 0.0])}
    while r['on'][1] and looks < 1000:
        registry.seen(slots, [], aside, 1.5 + 0.1 * (looks + 1))
        looks += 1
    t = 1.5 + 0.1 * looks
    registry.passed(slots, turned, registry.KEPT_S)
    swell_kept, sal_kept = float(r['swell'][2]), float(r['salience'][2])
    registry.seen(slots, [], turned, t + registry.KEPT_S + 1.0)
    registry.passed(slots, turned, 100.0)
    report.check('the table unseen before the robot\'s pruned after %d looks from %.2f, its head aside; the lamp out of view kept at '
                 '%.2f, swollen %.1f mm after 45 s, then missed once, %.0f mm at most'
                 % (looks, had, sal_kept, 1e3 * swell_kept, 1e3 * float(r['swell'][2])),
                 looks == math.ceil((had - registry.PRUNE) / -registry.MISS)
                 and sal_kept == lamp and math.isclose(swell_kept, registry.SWELL_MPS * registry.KEPT_S)
                 and math.isclose(float(r['salience'][2]), sal_kept + registry.MISS) and r['swell'][2] == registry.SWELL_M,
                 str(r['salience'][:3]))
    full, at = registry.laid(), (0.0, 1.0, 1.5)
    registry.seen(full, [('thing%d' % k, at, (0.1, 0.1, 0.1), eye) for k in range(registry.SLOTS)], head, 0.0)
    for n in range(2):
        registry.seen(full, [('thing0', at, (0.1, 0.1, 0.1), eye)], head, 0.1 * (n + 1))
    registry.seen(full, [('new', at, (0.1, 0.1, 0.1), eye)], head, 0.3)
    taken = registry.boxes(full)
    report.check("%d slots full: a new thing takes the least salient's, not the thrice-seen one's; the buses take %d at %.1f"
                 % (registry.SLOTS, len(taken), registry.TAKEN),
                 full['kinds'][:2] == ['thing0', 'new'] and full['kinds'].count('') == 0
                 and len(taken) == 1 and taken[0][0] == 'thing0' and tuple(taken[0][1]) == at, str(full['kinds'][:3]))


def test_the_robots_wayfinder_apart(report):
    """The robot's wayfinder apart (`machine.way.planner`): the lodge's chair docked by its planner's process at
    once, as answered here, its way to it watched LATENCY_S on, none before; what affords a verb kept of the
    robot's own and of things given it each (`furniture_boxes.afforded_boxes`); a table top it goes to opened to the
    robot's reach ahead before its face, behind it the robot's reach across (`:affordance-aperture`); the text's
    clothoid its arc's, its rate the robot's arc over a step (smooth_interactive_wayfinder.lisp as fitted)."""
    import math
    import numpy as np
    from machine.way import furniture, furniture_boxes, obstacles, planner, route
    from machine.texts import maneuver
    from machine.world import physics
    from machine.law import se2
    from machine.process import worker
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    s = worker.session()
    g = s['g']
    while g['t'] < 0.1:
        worker.stepped(s)
    floor = min(float(f['sole'][1]) for f in g['s']['feet'])
    box = furniture.nearest(g, 'sit_chair')[6]
    # the robot's errand's look asks of its own and of things given it each pass (`words.seen_for`,
    # `words._glimpsed`): each kept
    given, anew = list(g['things']), furniture_boxes.afforded_boxes({'things': g['things']}, 'sit_chair')
    robot_own, theirs = furniture_boxes.afforded_boxes(g, 'sit_chair'), furniture_boxes.afforded_boxes(g, 'sit_chair', given)
    kept = furniture_boxes.afforded_boxes(g, 'sit_chair') + furniture_boxes.afforded_boxes(g, 'sit_chair', given)
    alike = lambda a, b: len(a) == len(b) and all(p is q and own == mine for (p, own), (q, mine) in zip(a, b))
    report.check('what affords the robot\'s sitting told of its own and of things given it, each kept: neither anew for the other',
                 all(a is b for a, b in zip(kept, robot_own + theirs)) and bool(anew[1])
                 and alike(robot_own[1], anew[1]) and alike(theirs[1], anew[1]), '%d afford it' % len(anew[1]))
    ask = {'kind': 'dock', 'at': (0.0, 0.0), 'yaw': 0.0, 'still': True, 'things': list(g['things']), 'floor': floor,
           'seen': None, 'slot': int(box[4]) if box is not None else -1, 'face': None, 'to': None, 'warm': (),
           'dock': ('sit_chair', box, maneuver.standoff('sit_chair')), 'passed': 0.0, 'way': ()}
    here: dict = planner.answered(ask)
    laid = here.get('laid') or {}
    told = early = watched = None
    # no dock laid, no way to watch: a watch of none killed the robot's planner's process and the suite with
    # it
    if 'stage' in laid:
        watch = dict(ask, kind='watch', to=laid['stage'], face=laid['face'], way=[(0.0, 0.0), laid['stage']])
        p = planner.Planner()
        try:
            p.ask(1.0, ask)
            told = p.answer(1.0)
            p.ask(2.0, watch)
            early, watched = p.answer(2.0 + 0.5 * planner.LATENCY_S), p.answer(2.0 + planner.LATENCY_S)
        finally:
            p.close()
    report.check('a dock answered at once as here, stage %s; a watch %.2f s on, none before' % (laid.get('stage'), planner.LATENCY_S),
                 told is not None and told.get('laid') == laid and told.get('stops') == here.get('stops')
                 and early is None and watched is not None, '%s %s' % (told, watched) if laid else 'no dock laid: %s' % here)
    top = [('wood', (0.0, floor + 0.9, 0.0), (0.4, 0.05, 0.3), np.eye(3), 7)]
    at = [(0.0, 0.3 + d) for d in (0.3, 0.36)] + [(0.0, -0.3 - d) for d in (0.3, 0.36)]
    plain, opened = (np.isinf(obstacles.costed(at, top, floor, np.ones(4), 7, f)) for f in (None, (0.0, 1.0)))
    report.check('the top before its face blocked 0.30 m out, free 0.36 (0.38 plain); behind it blocked both',
                 list(plain) == [True, True, True, True] and list(opened) == [True, False, True, True], '%s %s' % (plain, opened))
    c = obstacles.laws()['clothoid']
    report.check('the clothoid within the robot\'s arc (%.2f /m), its rate the robot\'s arc over a step (%.2f /m s)' % (c['kappa-max'], c['dkappa-max']),
                 math.isclose(c['kappa-max'], 1.0 / route.ARC_M, abs_tol=0.01)
                 and math.isclose(c['dkappa-max'], 1.0 / route.ARC_M / (0.5 * se2.BRAKE_S), abs_tol=0.01), str(c))


def test_what_is_too_narrow_is_barred_at_once(report):
    """A cost map's cells too narrow for the robot's chest turned any way (`pullback.bar_impassable`), barred in C all at once and cell by cell: one map, bit for bit, among boxes square, turned
    and tipped, a cell within one, no box at all - over all its finite cells, and over those alone that another map shuts."""
    import numpy as np
    from machine.law import schema
    from machine.way import pullback
    from tools.cores import way
    dice, off, shut, real = np.random.default_rng(1), [], 0, (schema.room, way.barred)
    points = np.stack(np.meshgrid(np.linspace(-3.0, 3.0, NARROW_CELLS), np.linspace(-3.0, 3.0, NARROW_CELLS), indexing='ij'), -1).reshape(-1, 2)
    try:
        for room in range(NARROW_ROOMS):
            count = 24 * (room > 0)
            turns = [_turned(y, x * (room % 2)) for y, x in zip(sown.uniform(dice, 0.0, 6.28, count), sown.uniform(dice, -0.3, 0.3, count))] if room != 2 else [np.eye(3)] * count
            boxes = {'centre': sown.uniform(dice, -3.0, 3.0, (count, 3)) * (1.0, 0.33, 1.0) + (0.0, 1.0, 0.0), 'half': sown.uniform(dice, 0.05, 0.6, (count, 3)),
                     'R': np.array(turns).reshape(count, 3, 3), 'count': max(1, count)}
            schema.room = lambda _things, boxes=boxes: boxes
            cost, base = sown.uniform(dice, 0.0, 1.0, (NARROW_CELLS, NARROW_CELLS)), np.zeros((NARROW_CELLS, NARROW_CELLS))
            cost[cost > 0.9], base[sown.uniform(dice, 0.0, 1.0, base.shape) > 0.4] = np.inf, np.inf
            for under in (None, base):
                maps = [cost.copy(), cost.copy()]
                for answers, one in zip((real[1], lambda *_asks: False), maps):
                    way.barred = answers
                    pullback.bar_impassable(one, points, ['a thing'], 0.0, base=under)
                off += [(room, under is None)] * (not np.array_equal(*maps))
                shut += int(np.isinf(maps[0]).sum() - np.isinf(cost).sum())
    finally:
        schema.room, way.barred = real
    report.check('a map is barred in C as cell by cell', not off and shut > 0, 'off in %s; %d cells barred' % (off, shut))


def _turned(y, x):
    """A box's turn, `y` rad about the vertical after `x` about its side."""
    import numpy as np
    (cy, sy), (cx, sx) = (np.cos(y), np.sin(y)), (np.cos(x), np.sin(x))
    return np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]]) @ np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]])


def test_the_robots_gaps_as_numpys_einsums(report):
    """The robot's gaps to its things (`footprint.gaps`, its sums over pairs written out, the robot's things'
    arrays laid once a list) and its floor's distances to them (`obstacles.apart`, the same) as numpy's einsums
    give them (`footprint.gaps_twin`, `obstacles.apart_twin`), bit for bit at every read its planner makes
    docking at the lodge's chair, its bed and its door; each box's top clear under the lodge's seat and bed slabs read
    of all at once (`affordance.Boxes`) as one by one."""
    import numpy as np
    from machine.body import footprint
    from machine.way import affordance, furniture, furniture_boxes, obstacles, planner
    from machine.texts import maneuver
    from machine.world import physics
    from machine.process import worker
    was, tally = (physics.ROOM, physics.SIGHT), {'calls': 0, 'apart': 0, 'cells': 0, 'costs': 0, 'clears': 0}
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    real, real_apart = footprint.gaps, obstacles.apart

    def differ(got, twin):
        return got.shape != twin.shape or not np.array_equal(got.view(np.int64), twin.view(np.int64))

    def beside(poses, h, things, floor):
        got = real(poses, h, things, floor)
        tally['apart'] += differ(got, footprint.gaps_twin(poses, h, things, floor))
        tally['calls'] += 1
        tally['cells'] += got.size
        return got

    def apart(points, things):
        got = real_apart(points, things)
        tally['apart'] += differ(got, obstacles.apart_twin(points, things))
        tally['costs'] += 1
        return got
    footprint.gaps, obstacles.apart = beside, apart
    try:
        s = worker.session()
        g = s['g']
        while g['t'] < 0.1:
            worker.stepped(s)
        floor = min(float(f['sole'][1]) for f in g['s']['feet'])
        boxes = furniture_boxes.boxes_at(g['things'], range(len(g['things'])))
        for box in boxes:
            for slab in (affordance.SEAT_CLEAR, affordance.BED_CLEAR):
                both = np.array([affordance.clear(box, boxes, slab), affordance.clear(box, list(boxes), slab)])
                tally['clears'] += 1
                tally['apart'] += both[0].tobytes() != both[1].tobytes()
        for verb in ('sit_chair', 'lie_bed', 'exit_door'):
            box = furniture.nearest(g, verb)[6]
            if box is None:
                tally['apart'] += 1
                continue
            standoff = maneuver.standoff(verb) if verb in maneuver.PLAYED else 0.0
            for at in ((0.0, 0.0), (1.0, 1.5), (-1.0, 2.5), (1.5, -0.5)):
                planner.answered({'kind': 'dock', 'at': at, 'yaw': 0.0, 'still': True, 'things': list(g['things']),
                                  'floor': floor, 'seen': None, 'slot': int(box[4]) if len(box) > 4 else -1,
                                  'face': None, 'to': None, 'warm': (), 'dock': (verb, box, standoff), 'passed': 0.0,
                                  'way': ()})
    finally:
        footprint.gaps, obstacles.apart = real, real_apart
        physics.ROOM, physics.SIGHT = was
    report.check('its gaps and the robot\'s floor\'s distances as numpy\'s einsums docking at the chair, the bed and the door: '
                 '%(calls)d reads, %(cells)d gaps, %(costs)d floors; %(clears)d tops clear at once' % tally,
                 tally['calls'] > 100 and tally['costs'] > 5 and tally['clears'] > 100 and not tally['apart'],
                 '%(apart)d apart' % tally)


ROSTER = (test_the_wayfinder_gauges_the_robots_way, test_what_is_too_narrow_is_barred_at_once, test_what_was_felt_cuts_the_way_into_it_alone,
          test_the_robots_map_keeps_what_its_looks_told, test_the_robots_wayfinder_apart,
          test_the_robots_gaps_as_numpys_einsums, test_the_planner_and_errand_rows_do_not_toggle,
          test_a_way_begun_beside_a_bed_goes_round_it, test_a_turn_ended_is_not_begun_again,
          test_flow_bends_by_sherman_morrison_and_bakes_past_140_ms,
          test_contorted_width_impassable_and_no_oscillation_before_doorway,
          test_crural_foothold_guard_places_foot_off_chair_crossbar,
          test_test1_door_sill_and_table_corner)


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
