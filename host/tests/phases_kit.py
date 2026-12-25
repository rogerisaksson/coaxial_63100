"""The errand's phases, each held to what it states: its body, its time, where it goes then."""
import math

#: Every phase's word that ends the errand there, by its name; the phases an errand docks through.
ENDS = ('ended', 'given_up', 'halted', 'over', 'stunt', 'at_hand')
OF_A_DOCK = ('settle', 'room', 'turn', 'place', 'done', 'corner', 'plan', 'walk')


def test_every_phase_states_its_body_and_its_end(report):
    """The table an errand steps: a phase names what its body does, a time it lasts at most, and a phase and a word it ends
    by then; every phase led to stands in the table, and none goes from a tread to walking with no stop between."""
    from machine.way import errand, phases
    table = errand.on_rows()
    short = [n for n, row in table.items() if not isinstance(row, phases.Phase) or not isinstance(row.body, phases.Body)
             or not 0.0 < row.most_s < phases.MOST_S or not callable(row.meanwhile)
             or not all(callable(on) and nxt in table and callable(say) for on, nxt, say in row.rows + ((max,) + row.late,))]
    report.check('%d phases each state a body, a time under the errand\'s own, and a phase and a word they end by' % len(table),
                 len(table) >= 20 and not short, str(short))
    trod = {n for n, row in table.items() if row.body is phases.Body.TREADS}
    into = [(n, nxt) for n in trod for nxt in [r[1] for r in table[n].rows] + [table[n].late[0]]
            if table[nxt].body is phases.Body.GOES]
    report.check('no phase that treads leads to one that walks', trod >= {'place', 'away', 'abreast'} and not into, str(into))


def test_a_phase_out_of_time_ends(report):
    """No row of a phase true, it goes on for its time and then ends by its late row; an errand longer than any may be is
    given up from whatever phase; a phase come to by any way begins its own clock."""
    from machine.way import errand, phases
    bare = {n: row._replace(rows=()) for n, row in errand.on_rows().items()}
    kept, late, over = [], [], []
    for n, row in bare.items():
        er = {'phase': n, 'clock': (n, 0.0), 'begun': 0.0}
        kept += [phases.taken(bare, None, er, row.most_s) == (n, row.meanwhile)]
        late += [phases.taken(bare, None, er, row.most_s + 1e-6) == row.late]
        over += [phases.taken(bare, None, dict(er, clock=(n, phases.MOST_S)), phases.MOST_S + 1e-6)[1].__name__ == 'given_up']
    report.check('every phase lasts its time and no longer, and no errand longer than %.0f s' % phases.MOST_S,
                 all(kept) and all(late) and all(over), str((kept.count(False), late.count(False), over.count(False))))


def _stepped(s, seconds, until=lambda _g: False, seen=lambda _g: None):
    """`s` stepped `seconds` s, or until it falls or `until(g)`; `seen(g)` asked each pass."""
    from machine.process import worker
    for _ in range(round(seconds / worker.DT)):
        worker.stepped(s)
        seen(s['g'])
        if s['fallen_at'] is not None or until(s['g']):
            return


def test_a_phase_that_stands_ends_a_tread(report):
    """Treading as its errand comes to a phase that stands, by whatever way, the robot stands; so too with the tread still to
    come, said in a turn's brake. The stop told it there was dropped while an errand ran, and a robot whose dock was out of
    its reach trod against the loft for good."""
    from machine.law import se2
    from machine.process import sprung, worker
    from machine.way import words
    from machine.world import physics
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()
    g = s['g']
    _stepped(s, 0.5)
    worker.apply(s, {'say': 'place'})
    _stepped(s, 1.5)
    trod = sprung.doing(g)
    g['_errand'] = dict(words.looking(g, 'caught', None), phase='freed', was=None, key=None, heading=(0.0, 0.0))
    _stepped(s, 4.0, until=lambda g_: g_.get('_errand') is None)
    report.check('a tread ends as its errand comes to a phase that stands, and the errand goes on',
                 trod == 'tread' and g.get('_errand') is None and sprung.doing(g) in ('stand', 'rest') and s['fallen_at'] is None,
                 '%s, then %s, errand %s' % (trod, sprung.doing(g), (g.get('_errand') or {}).get('phase')))
    worker.apply(s, {'twist': (0.0, 0.0, -se2.YAW_RATE)})
    _stepped(s, 1.5)
    worker.apply(s, {'say': 'place', '_errand_cmd': True})
    _stepped(s, 0.2)
    braked, doings = sprung.doing(g), set()
    g['_errand'] = dict(words.looking(g, 'caught', None), phase='freed', was=None, key=None, heading=(0.0, 0.0))
    _stepped(s, 4.0, seen=lambda g_: doings.add(sprung.doing(g_)))
    report.check('a tread still to come after a turn\'s brake never begins once a phase that stands is come to',
                 braked == 'brake' and g.get('_errand') is None and 'tread' not in doings and s['fallen_at'] is None,
                 '%s, then %s' % (braked, sorted(doings)))


def test_beside_the_bed_the_robot_treads_out_to_turn(report):
    """Stopped 0.17 m from the bed's edge and along it, told to lie down on it: the robot treads out to where a turn clears
    the bed, turns its back to it there and lies down. Turned where it stood it trod on the bed's frame and fell, 13 of 14."""
    from machine.process import sprung, worker
    from machine.way import furniture
    from machine.world import physics
    prev = physics.ROOM, physics.SIGHT
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    try:
        s = worker.session()
        g = s['g']
        worker.apply(s, {'say': 'lie_bed'})
        _stepped(s, 2.0, until=lambda g_: 'docks' in (g_.get('_errand') or {}) and bool(g_['_errand']['docks']))
        er = dict(g['_errand'])
        yaw = er['hdd'] - 0.5 * math.pi
        worker.apply(s, {'say': 'stand'})
        sprung.relaid(g, (er['x_dock'] + 0.17 * er['nx'], er['z_dock'] + 0.17 * er['nz']), yaw)
        _stepped(s, 0.6)
        g['_errand'], out, phases_ = dict(er, phase='settle', way=[], curve=(), k=0), [9.0], []

        def seen(g_):
            now, q = g_.get('_errand') or {}, furniture.where(g_)
            if not phases_ or phases_[-1] != now.get('phase'):
                phases_.append(now.get('phase'))
            if now.get('phase') == 'turn':
                out[0] = min(out[0], (float(q[0]) - now['x_dock']) * now['nx'] + (float(q[2]) - now['z_dock']) * now['nz'])
        _stepped(s, 18.0, until=lambda g_: g_.get('_errand') is None, seen=seen)
        _stepped(s, 3.0)
        report.check('0.17 m from the bed the robot treads out, turns its back to it 0.25 m off and more, and lies down',
                     s['fallen_at'] is None and [p for p in phases_ if p not in ('settle', 'done')] == ['room', 'turn', 'place', None]
                     and 0.25 <= out[0] < 9.0 and sprung.doing(g) not in ('stand', 'rest', 'tread'),
                     '%s, turned %.2f m out at the least, then %s, fallen %s' % (phases_, out[0], sprung.doing(g), s['fallen_at']))
    finally:
        physics.ROOM, physics.SIGHT = prev


def _docked_at(verb):
    """The session of the robot stood docked at the lodge's thing `verb` goes to, its back to it, its errand settling."""
    from machine.process import sprung, worker
    s = worker.session()
    g = s['g']
    worker.apply(s, {'say': verb})
    _stepped(s, 3.0, until=lambda g_: bool((g_.get('_errand') or {}).get('docks')))
    er = dict(g['_errand'])
    worker.apply(s, {'say': 'stand'})
    sprung.relaid(g, (er['x_dock'], er['z_dock']), er['hdd'])
    _stepped(s, 0.6)
    g['_errand'] = dict(er, phase='settle', way=[], curve=(), k=0)
    return s


def _lost_behind(g):
    """The robot's looks without the thing its errand goes to, till the robot faces where it stood."""
    from machine.senses import edge
    from machine.way import affordance, furniture
    vision, er, found = g['vision'], dict(g['_errand']), [False]
    at, join, boxes = (er['x_dock'], er['z_dock']), vision.join, vision.boxes

    def left(things):
        q, yaw = furniture.where(g), edge.yaw(g['sense'])
        way = [float(er['box_at'][k]) - float(q[k]) for k in (0, 2)]
        found[0] |= way[0] * math.sin(yaw) + way[1] * math.cos(yaw) > 0.8 * math.hypot(*way)
        return things if found[0] else [t for t in things if affordance.distance(t, at) > 0.1]
    vision.join, vision.boxes = lambda: left(join()), lambda g_, least: left(boxes(g_, least))
    g['things'] = left(g['things'])


def test_a_chair_lost_behind_the_robot_is_sought(report):
    """Docked with its back to its chair and the chair gone from the robot's things: the robot turns to where it saw the
    chair last, finds it, docks again and sits; sought twice and lost still, its stunt is told and refused by name. Told so at
    once its errand was over, the robot left standing before its chair."""
    from machine.process import sprung
    from machine.way import errand
    from machine.world import physics
    prev, (physics.ROOM, physics.SIGHT) = (physics.ROOM, physics.SIGHT), (1.0, 0.0)
    try:
        s = _docked_at('sit_chair')
        g, phases_ = s['g'], []
        _lost_behind(g)

        def seen(g_):
            now = (g_.get('_errand') or {}).get('phase')
            if not phases_ or phases_[-1] != now:
                phases_.append(now)
        _stepped(s, 30.0, until=lambda g_: g_.get('_errand') is None, seen=seen)
        _stepped(s, 3.0)
    finally:
        physics.ROOM, physics.SIGHT = prev
    report.check('its chair lost behind it, the robot looks for it, docks anew and sits',
                 phases_[:3] == ['settle', 'look', 'plan'] and sprung.doing(g) == 'seated' and s['fallen_at'] is None,
                 '%s, %s, fallen %s' % (phases_, sprung.doing(g), s['fallen_at']))
    c = {'idle': True, 'still': True, 'ready': True, 'even': True, 'lost': True, 's_par': 0.0, 'off': False, 'off_dock': False,
         'away': False, 'beside': False, 'turns': 0.0, 'far': None, 'astray': False}
    told = [[next(say.__name__ for on, _nxt, say in errand.on_rows()[phase].rows if on(c, {'d_stage': 0.4, 'through': False, 'sought': n}))
             for n in range(errand.REROUTES + 1)] for phase in ('settle', 'done')]
    report.check('it is sought %d times an errand at the most' % errand.REROUTES,
                 told == [['sought'] * errand.REROUTES + ['stunt']] * 2, str(told))


def test_a_turn_goes_where_it_clears_first(report):
    """Stood off its dock's heading, the robot turns where a turn clears its things; where none does it treads to where one
    does, else walks to its stage, and turns where none clears only stood at its stage with nowhere better known."""
    import itertools
    from machine.way import errand
    rows, told = errand.on_rows()['settle'].rows, {}
    for turns, away, off_dock, beside, far, astray in itertools.product((0.0, 1.0), *[(False, True)] * 5):
        c = {'idle': True, 'still': True, 'ready': True, 's_par': 0.3, 'off': True, 'turns': turns, 'away': away,
             'off_dock': off_dock, 'beside': beside, 'far': 0.13 if far else None, 'astray': astray, 'even': True}
        told[turns != 0.0, away, beside, far, astray] = next(nxt for on, nxt, _say in rows if on(c, {'d_stage': 0.42, 'through': False}))
    shut = {k[3:]: nxt for k, nxt in told.items() if not (k[0] or k[1] or k[2])}
    report.check('no turn clears: the robot treads to where one does, walks to its stage, and turns stood there alone',
                 shut == {(True, True): 'room', (True, False): 'room', (False, True): 'plan', (False, False): 'turn'}
                 and all(nxt == 'turn' for k, nxt in told.items() if k[0] and not k[2])
                 and all(nxt == 'plan' for k, nxt in told.items() if k[2]), str(shut))


def test_the_nearest_place_to_turn_is_found_either_way(report):
    """`standing.clearing`: how far along the robot treads to turn - the nearest place with a turn clear half a stop's spread
    either side of it, in no further than its stage and never less than twice that off -, none where none is."""
    from machine.way import standing
    step = standing.NEAR_M

    def asked(at, clear, stage=0.42):
        lo, hi = -4, 5
        return standing.clearing([clear(at + k * step) for k in range(lo, hi + 1)], lo, (stage - at) / step)
    got = {'out from the bed': asked(0.20, lambda s: s >= 0.32), 'in from a thing behind': asked(0.57, lambda s: s <= 0.51),
           'here and all about': asked(0.42, lambda s: True), 'nowhere': asked(0.42, lambda s: False),
           'only where it stands': asked(0.42, lambda s: abs(s - 0.42) < 0.07), 'only nearer than its stage': asked(0.42, lambda s: s < 0.37),
           'a gap too narrow to stop in': asked(0.20, lambda s: 0.38 < s < 0.47)}
    report.check('told the nearest place a turn clears, out or in, or that none is',
                 list(got.values()) == [3 * step, -2 * step, 2 * step, None, None, None, None], str(got))


def test_an_unchanged_world_settles_the_errand(report):
    """Nothing about the robot changing, an errand comes to a phase that stays or ends, and to none twice: stood at its
    stage with no turn that cleared it asked its way, was told none, stood there again and gave up in 10 ms, six phases."""
    import itertools
    from machine.way import errand, phases

    class Context(dict):
        """A pass's context, no session behind it."""
        g: dict = {}

    table, yes = errand.on_rows(), (False, True)
    round_, seen = [], 0
    for idle, still, off, off_dock, beside, away, turns, far, astray, placed in itertools.product(*[yes] * 10):
        # what stands about the dock as it can: beside it, off it and its stage; placed, on it; not off its heading, away; a
        # way walked, off its stage; a place further out, not come to
        if beside and not (off_dock and astray) or placed and off_dock or not off and not away or far and (turns or away or not off):
            continue
        c = Context(idle=idle, still=still, even=still, ready=still, off=off, off_dock=off_dock, beside=beside, away=away,
                    turns=float(turns and off), far=0.13 if far else None, there=not far, astray=astray, placed=placed, s_par=0.4,
                    corner=False, stops_in=not astray, answer={'stops': ()}, other=None, sees=False, err_yaw=1.0 * off,
                    lost=False)
        for k in range(2 * len(OF_A_DOCK)):
            er = {'d_stage': 0.42, 'through': bool(k % 2), 'scanned': True, 'turn_aborts': 9, 'swept': 0.0}
            been, seen = [OF_A_DOCK[k // 2]], seen + 1
            while True:
                nxt, say = phases.taken(table, c, dict(er, phase=been[-1], clock=(been[-1], 0.0), begun=0.0), 0.0)
                if nxt == been[-1] or say.__name__ in ENDS or nxt == 'out':
                    break
                been.append(nxt)
                if nxt in been[:-1]:
                    round_.append('>'.join(been))
                    break
    report.check('no phase comes round again while nothing changes, over %d ways a pass may stand' % seen,
                 seen > 2000 and not round_, '%d, %s' % (len(round_), sorted(set(round_))[:4]))


def test_an_errand_that_flips_is_given_up(report):
    """Two phases each led to by the other every pass, neither lasting its time: given up after `phases.FLIPS` changes. An
    errand's settling and its tread out came round 1000 times a second for 35 s, each time with a clock begun anew."""
    from machine.way import phases
    to = lambda nxt: phases.Phase(((lambda c, er: True, nxt, max),), max, phases.Body.KEEPS, 10.0, (nxt, max))
    table, er, said, n = {'a': to('b'), 'b': to('a')}, {'phase': 'a'}, max, 0
    while said is max and n < 1000:
        phases.entered(table, {'t': 0.001 * n}, (), er, None, None)
        er['phase'], said = phases.taken(table, None, er, 0.001 * n)
        n += 1
    slow = {'phase': 'a'}
    for k in range(40):
        phases.entered(table, {'t': 0.5 * k}, (), slow, None, None)
        slow['phase'], kept = phases.taken(table, None, slow, 0.5 * k)
    report.check('an errand flipping between two phases is given up in %d passes, one that changes twice a second goes on' % n,
                 said.__name__ == 'given_up' and n == phases.FLIPS + 1 and kept is max, '%s, %d' % (said.__name__, n))
