"""The quad's kept lines: held to their bounds, flown at the pace the rotors' pull leaves.

And left where that is too little. The routine flown once round, a row a pass, for the quad's suite."""
import functools
import math

#: A spent pack's stand on the floor before it is fit again, s, in the flights flown here; a line's turn told faster than
#: this, rad/s, is a flip's or a roll's; one stand beside another, m.
FLOOR_S, FAST_RAD_S, ASIDE_M = 2.0, 20.0, 5.0
#: How far off its line the quad is flown in still air, m rms and at the most, on the suite's passes of 10 ms and on these, s.
OFF_RMS_M, OFF_M, PASSES_S = 0.09, 0.30, (0.008, 0.0125, 0.02, 0.03)


@functools.lru_cache(maxsize=None)
def flown(share=1.0, spent_at=None, weak_at=0.0, dt=0.01):
    """The routine once round, a row a pass of `dt` s (`streams.asked`, `streams.flew`):
    machine.aircraft.quad's frame in MuJoCo on the core and its ideal rotors, on `share` of their pull from `weak_at` s on;
    its pack spent from `spent_at` s until it has stood FLOOR_S on the floor, and the flight ended as it lifts again."""
    from machine.aircraft import aerobatics, aerokin, airfield, planned, quad
    from tools.sim import streams
    card, plan = aerobatics.CARD, planned.kept('figures')
    flight = streams.Flight()
    route, law = streams.begun(flight, card)
    t, rows, flat, stood = 0.0, [], False, 0.0
    s, c = math.sin(airfield.RUNWAY_RAD), math.cos(airfield.RUNWAY_RAD)
    while t < 120.0:
        flat = flat or (spent_at is not None and t >= spent_at and stood < FLOOR_S)
        pull = (1.0, share)[int(t >= weak_at)]
        name, row = streams.asked(flight, route, law, t, dt, ('spent' if flat else 'fit',), pull)
        if flat and name == card[0][0]:
            stood += dt
            flat = stood < FLOOR_S
        if rows and name == card[2][0] and stood >= FLOOR_S:
            break
        if rows and rows[-1]['name'] == card[-1][0] and name == card[0][0] and spent_at is None:
            break
        streams.flew(flight, route, law, row, dt, pull)
        state = flight.sky.state()
        x, y, z = float(state['at'][0]), state['h'], float(state['at'][2])
        k = int(route['run']['t'] / planned.STEP_S) if 'told' in row else None
        told = row['told']['turn'] if 'told' in row else (0.0, 0.0, 0.0)
        fast = math.sqrt(planned.dot(told, told))
        rows.append({'t': t, 'name': name, 'h': y, 'v': state['v'], 'x': x, 'z': z, 'along': x * s + z * c, 'across': x * c - z * s,
                     'fast': math.sqrt(sum(float(v) ** 2 for v in state['vel'])),
                     'pull': [float(a) for a in state['acc']], 'up': [float(state['turn'][r][1]) for r in range(3)],
                     'tilt': math.degrees(math.acos(max(-1.0, min(1.0, float(state['turn'][1][1]))))),
                     'thrust': sum(quad.K_THRUST * w * w for w in flight.w), 'least': min(flight.w),
                     'off': None if k is None else min(math.dist((x, y, z), p) for p in plan['at'][max(0, k - 30):k + 30]),
                     'pace': route['run']['pace'] if 'told' in row else None, 'flat': flat, 'hit': flight.sky.hit,
                     'round': planned.dot(law['about'], told) / fast if fast >= FAST_RAD_S else None})
        t += dt
    return tuple(rows)


def off_pad(row):
    """How far `row`'s quad is off its flight's pad, over the floor, m."""
    from machine.aircraft import runway
    return math.dist((row['x'], row['z']), runway.PAD)


def began():
    """When the flight's line begins, s: its rotors spooled on the pad."""
    return next(r['t'] for r in flown() if r['off'] is not None)


def spans(rows):
    """[(name, its rows)] as the routine flew them, in order."""
    out = []
    for row in rows:
        if not out or out[-1][0] != row['name']:
            out.append((row['name'], []))
        out[-1][1].append(row)
    return out


def test_too_weak_for_its_line_it_comes_home(report):
    """The rotors on a third of their pull, less than any pace of the figures' line takes: from its first figure, falling in
    the split-S, 30 m out in the sprint. The line is left at once, the quad flown home to its stand over the pad, and landed."""
    from machine.aircraft import planned
    ends = dict(planned.kept('figures')['stages'])
    for name, at in (('punch', 0.0), ('split-s', began() + ends['roll'] + 0.8), ('sprint', began() + ends['hairpin'] + 1.2)):
        rows = flown(share=0.3, weak_at=at)
        flight, last = spans(rows), rows[-1]
        way = [r for r in rows if r['t'] >= at and r['name'] in ('descend', 'land')]
        report.check('too weak in the %s: home from there, held over the pad, down on it' % name,
                     [n for n, _rows in flight][-3:] == [name, 'descend', 'land'] and not any(r['hit'] for r in rows)
                     and abs(last['h']) <= 0.005 and off_pad(last) <= 0.10,
                     '%.1f m off its pad and falling at %.1f m/s at the most, down %.3f m off it after %.1f s' % (
                         max(map(off_pad, way)), -min(r['v'] for r in way),
                         off_pad(last), last['t'] - at))


def test_its_line_is_flown_alike_on_any_pass(report):
    """The routine on passes of PASSES_S: as near its line on each. The change of the axis's turn read at one instant a pass,
    passes of 9 to 12.5 ms went 0.26 to 0.48 m off it as they met the flick's end."""
    off = {dt: [r['off'] for r in flown(dt=dt) if r['off'] is not None] for dt in PASSES_S}
    rms = {dt: math.sqrt(sum(m * m for m in row) / len(row)) for dt, row in off.items()}
    report.check('on passes of 8 to 30 ms off its line %.2f m rms and %.2f at the most, nothing struck' % (OFF_RMS_M, OFF_M),
                 max(rms.values()) <= OFF_RMS_M and max(map(max, off.values())) <= OFF_M
                 and not any(r['hit'] for dt in PASSES_S for r in flown(dt=dt)),
                 {'%g ms' % (1e3 * dt): '%.3f m rms, %.2f' % (rms[dt], max(off[dt])) for dt in PASSES_S})


def test_a_told_turn_goes_its_own_way_round(report):
    """The way round the core is sent in every turn told past FAST_RAD_S - the flip's, the roll's, the cube's, the flick's,
    the double flip's -: the line's own. By where the axis would stop, braked from all of its spin, the double flip was
    sent 77 degrees back in its middle, for as long as chance had it: 0.44 m off its line at the most, or 0.83."""
    from machine.aircraft import planned
    plan, turned = planned.kept('figures'), {}
    for row in flown():
        if row['round'] is not None:
            turned[row['name']] = min(row['round'], turned.get(row['name'], 1.0))
    report.check('sent round the way its line turns in every figure told past %.0f rad/s, never back' % FAST_RAD_S,
                 {'flip', 'roll', 'cube', 'flick', 'tumble'} <= set(turned) <= set(dict(plan['stages'])) and min(turned.values()) > 0.0,
                 {name: '%.0f deg off it' % math.degrees(math.acos(max(-1.0, min(1.0, least)))) for name, least in turned.items()})


def test_a_stand_is_held_where_it_is_asked(report):
    """Two stands over the floor, the second ASIDE_M beside the first, each left as soon as it is held: the quad there and
    still. Judged where the law's own spot had come to on its way there, the second was held in the pass it was asked in."""
    from machine.aircraft import aerobatics, quad, runway
    from tools.sim import streams
    x, z = runway.PAD
    stands = [(name, dict(quad.STUNTS['hover'], x=at, z=z), 0.0, 0.0, 'held') for name, at in (('first', x), ('second', x + ASIDE_M))]
    flight, t, left = streams.Flight(), 0.0, {}
    route, law = streams.begun(flight, (*aerobatics.CARD[:2], *stands, aerobatics.CARD[-1]))
    while t < 20.0:
        name, row = streams.asked(flight, route, law, t, 0.02)
        if name == aerobatics.CARD[-1][0]:
            break
        streams.flew(flight, route, law, row, 0.02)
        state, t = flight.sky.state(), t + 0.02
        left[name] = (math.dist((float(state['at'][0]), float(state['at'][2])), (row['x'], row['z'])),
                      math.sqrt(sum(float(v) ** 2 for v in state['vel'])), t)
    report.check('a stand %g m beside the one before it is left once the quad is there and still, not on the way' % ASIDE_M,
                 {'first', 'second'} <= set(left) and t < 12.0 and max(left[name][0] for name in ('first', 'second')) <= 0.35
                 and max(left[name][1] for name in ('first', 'second')) <= 0.5,
                 {name: '%.2f m off it at %.2f m/s after %.1f s' % left[name] for name in ('first', 'second') if name in left})


def test_its_lines_hold_their_bounds(report):
    """Every kept line as it was solved (`tools.sim.quad_lines.held`): the quad's pull inside its own, its axis turned no
    faster than the frame follows, every window crossed, the floor and what stands clear, each figure on its pull; and
    no slower than it was laid. The figures' least pace the one their line gives."""
    from machine.aircraft import line_rows
    from tools.sim import quad_lines
    got, most = quad_lines.held(), {'figures': 23.0, 'lap': 8.7, 'off': 1.8, 'out': 2.3}
    report.check("the figures', the lap's and both its ways' bounds held, each no longer than %s s" % most,
                 all(holds and seconds <= most[name] for name, (seconds, holds, _broken) in got.items()) and set(got) == set(most),
                 {name: ('%.2f s' % seconds, 'holds' if holds else 'BROKEN', broken) for name, (seconds, holds, broken) in got.items()})
    kept, least = line_rows.LINES['figures']['slowest'], quad_lines.slowest(line_rows.LINES['figures'])
    report.check("the figures' least pace the one under which their axis is asked a faster turn than at their own",
                 kept == least and 0.5 < kept < 0.9, '%.2f kept, %.2f worked out' % (kept, least))


def _circled(seconds, radius, n):
    """A stand, a run up onto a circle of `radius` m flown round once in `seconds`, as a line's places and times."""
    times = [seconds * k / n for k in range(n + 1)]
    angle = [math.tau * (u ** 3 * (10.0 - 15.0 * u + 6.0 * u * u)) for u in (t / seconds for t in times)]
    return [(radius * math.sin(a), 2.0, radius * (1.0 - math.cos(a))) for a in angle], times


def test_a_line_goes_at_the_pace_its_pull_leaves(report):
    """A line's table (`planned.laid`) against its own differences - its speed its places', its axis's turn its pull's -; at
    a slower pace the axis's turn that of the pull f = pace^2 F + g; its pace whole on the pull
    it was laid for and less on less; its clock put to where the frame is, never back, never past its end."""
    from machine.aircraft import planned, quad
    plan, step = planned.laid(*_circled(4.0, 6.0, 80)), planned.STEP_S

    def way(s, pace):
        """The rotors' axis `s` steps into the line at `pace`."""
        f = [pace * pace * x for x in planned.on(plan['pull'], s)]
        f[1] += quad.GRAVITY
        size = math.sqrt(sum(x * x for x in f))
        return [x / size for x in f]
    slow, turned = 0.0, 0.0
    for k in range(40, 361, 8):
        a, b = plan['at'][k - 1], plan['at'][k + 1]
        slow = max(slow, max(abs((q - p) / (2.0 * step) - v) for p, q, v in zip(a, b, plan['vel'][k])))
        for pace in (1.0, 0.6):
            before, here, after = (way(k + d, pace) for d in (-1, 0, 1))
            rate = [pace * (q - p) / (2.0 * step) for p, q in zip(before, after)]
            turned = max(turned, max(abs(x - y) for x, y in zip(planned.cross(here, rate), planned.turning(plan, k, pace))))
    report.check("a line's speed its places' differences, its axis's turn its pull's, at its own pace and at 0.6 of it",
                 slow < 0.01 and turned < 0.01, '%.1e m/s, %.1e rad/s off' % (slow, turned))
    whole = planned.line_rows.PULL_G[1] * quad.GRAVITY
    paces = [planned.paced({'pull': share * whole}) for share in (1.3, 1.0, 0.7, 0.4, 0.05)]
    report.check('whole on the pull a line was laid for and more, slower on less, never stood still',
                 paces[0] == paces[1] == 1.0 and paces[1] > paces[2] > paces[3] > paces[4] == planned.LEAST_PACE,
                 [round(p, 3) for p in paces])
    rest = quad.SKID_M + quad.FOOT_M

    def seen(s):
        """The frame where the line is at `s` seconds."""
        x, y, z = planned.on(plan['at'], s / step)
        return {'dt': 0.02, 'at': (x, y + rest, z)}
    clock = [2.0]
    for _ in range(60):
        clock.append(planned.clocked(plan, clock[-1], 0.0, seen(2.2)))
    back, end = planned.clocked(plan, 2.0, 0.0, seen(1.7)), planned.clocked(plan, 3.99, 1.0, seen(4.0))
    report.check("the clock comes to where the frame is, never back, never past the line's end",
                 abs(clock[-1] - 2.2) < 0.01 and clock == sorted(clock) and back == 2.0 and end <= plan['seconds'],
                 '%.3f s for 2.2, %.3f told behind, %.3f at its end' % (clock[-1], back, end))
