"""What the robot goes on with in a move: the phase that takes it as it is, and no table without one."""

#: A move of four phases: down on the knees, over to a side, up from there and the end; what the last asks is said by each test.
NUMBERS = {'tol': 1.0, 'strokes': 3.0}


def _built(*phases_, **numbers):
    """The tables of a move of `phases_`, each (its name, its fields), its end after them where none is told."""
    from machine.texts import defmove
    said = [dict({'name': ':' + name, 'ends': ':reached'}, **fields) for name, fields in phases_]
    said += [] if said[-1]['name'] == ':done' else [{'name': ':done', 'ends': ':reached'}]
    return defmove.built('kit', {'constants': {**NUMBERS, **numbers}, 'phases': tuple(said)})


def _onto(tb, k, due=True, short=0.0, angles=(), **senses):
    """The name of the phase the robot goes on with from phase `k` of `tb`, its senses, how short it is and its parts'
    `angles` told."""
    from machine.moves import phases, sensed
    z = sensed.where(phases.Senses(**senses), short, _pose(angles), 0)
    return tb.names[sensed.onward(tb, k, due, z)]


def _pose(angles):
    """The robot's joints, deg, its left side near, at 0 but its parts' `angles`."""
    import numpy as np
    from machine.body.figure import JOINTS
    from machine.moves import phases, sensed
    q = np.zeros(len(JOINTS))
    for part, deg in dict(angles).items():
        for p in phases.places(part):
            q[phases.JOINT[sensed.PLACE[0][p]]] = deg
    return q


def test_the_robot_goes_on_with_the_phase_that_takes_it_as_it_is(report):
    """Over, a phase gives way to the first after it that takes the robot as it lies, else to the nearest before; it goes on
    while what it keeps holds, and gives way at once where that breaks or a later one begins at once; short of where it goes
    with strokes left the robot is held back, with none it goes on."""
    folded, flat = {'goals': {'knee': (90.0, 50.0)}}, {'goals': {'knee': (0.0, 50.0)}}
    tb = _built(('kneel', folded), ('turn', {**folded, 'from': {'chest': (0.0, 90.0)}, 'while': {'pitch': (-70.0, 90.0)}}),
                ('lift', {**flat, 'from': {'knee': (60.0, 120.0), 'chest': (-90.0, 0.0)}, 'while': {'pitch': (-70.0, 90.0)}}),
                ('done', {'from': {'short': (-9.0, 0.1), 'knee': (-10.0, 30.0)}}))
    bent = {'knee': 90.0}
    got = [_onto(tb, 0, chest=40.0), _onto(tb, 0, chest=-40.0, angles=bent), _onto(tb, 0, chest=-40.0, short=0.5),
           _onto(tb, 2, short=0.05), _onto(tb, 2, short=0.5, chest=40.0), _onto(tb, 2, short=0.5, chest=-40.0)]
    report.check('over, it goes on with the first after that takes it, else the nearest before',
                 got == ['turn', 'lift', 'kneel', 'done', 'turn', 'kneel'], got)
    got = [_onto(tb, 1, due=False, short=0.5, chest=40.0), _onto(tb, 1, due=False, short=0.5, chest=-40.0),
           _onto(tb, 1, due=False, short=0.5, chest=40.0, pitch=-80.0)]
    report.check('it goes on while what it keeps holds, whatever it asked as it began', got == ['turn', 'turn', 'kneel'], got)
    got = [_onto(tb, 3, due=due, short=0.5, chest=40.0, pitch=-80.0) for due in (False, True)]
    report.check('done, it is done, however it lies', got == ['done', 'done'], got)
    sudden = _built(('kneel', folded), ('lift', {**flat, 'from': {'knee': (60.0, 120.0)}}),
                    ('catch', {**flat, 'from': {'hands': (0.2, 9.0)}, 'at-once': True}), ('rest', flat))
    got = [_onto(sudden, 0, due=False), _onto(sudden, 0, due=False, hands=0.5), _onto(sudden, 3, due=False, hands=0.5)]
    report.check('one that begins at once is gone to as soon as it takes the robot, from before it alone',
                 got == ['kneel', 'catch', 'rest'], got)


def test_sat_short_of_the_beds_edge_its_feet_draw_the_robot_on(report):
    """Sat up at the bed's edge the robot is done where the edge is near its pelvis; a palm and more off, its centre of mass
    behind its heels, its feet draw it on first: from there it leant for good, 2 of 25 tours."""
    from machine.moves import sensed
    tb = sensed.move('bed-exit').tables
    sat = {'knee': 108.0, 'shoulder': 20.0, 'elbow': 19.0}
    seat, draw = tb.names.index('seat'), tb.names.index('draw')
    got = [_onto(tb, seat, short=short, angles=sat, pitch=-7.0, soles=0.4) for short in (0.18, 0.05)]
    got += [_onto(tb, draw, short=short, angles=sat, pitch=4.0, soles=0.4) for short in (0.05, sensed.SPENT)]
    report.check('0.18 m short its feet draw it on, 0.05 it is done; drawn there it is done, and with no stroke left it',
                 got == ['draw', 'done', 'done', 'done'], got)


def test_a_table_that_could_leave_the_robot_nowhere_is_refused(report):
    """Laid, a move's table is refused where its first phase asks something, where one asks nothing as it begins though another
    may break off into it, where nothing leads to one, where one that begins at once may find nothing after it, where it goes
    round whatever the robot senses, and where it asks more than a phase may; every move of the suite's is let."""
    from machine.errors import MachineError
    from machine.texts import defmove
    from machine.process import joints
    folded, flat = {'goals': {'knee': (90.0, 50.0)}}, {'goals': {'knee': (0.0, 50.0)}}
    up, kept = {'chest': (0.0, 90.0)}, {'chest': (-90.0, 30.0)}
    bad = {
        'asks something': [('kneel', {**folded, 'from': up})],
        'asks nothing as it begins': [('kneel', folded), ('turn', {**folded, 'from': up, 'while': {'pitch': (-70.0, 90.0)}}), ('lift', flat)],
        'no phase leads to': [('kneel', folded), ('lift', {**flat, 'from': {'knee': (120.0, 160.0)}}), ('done', {'from': up})],
        'may find nothing after it': [('kneel', folded), ('catch', {**flat, 'from': up, 'at-once': True}),
                                      ('lift', {**flat, 'from': kept}), ('done', {'from': {'soles': (0.1, 9.0)}})],
        'goes round for good': [('kneel', folded), ('out', {'goals': {'knee': (25.0, 50.0)}, 'from': up}),
                                ('lift', {**flat, 'from': {'knee': (60.0, 120.0)}}),
                                ('drop', {**folded, 'from': {'knee': (-10.0, 10.0)}}), ('done', {'from': {'knee': (15.0, 35.0)}})],
        'asks 5 spans': [('kneel', folded), ('lift', {**flat, 'from': {'knee': (0.0, 1.0), 'hip': (0.0, 1.0), 'pitch': (0.0, 1.0)}})]}
    told = {}
    for why, table in bad.items():
        try:
            _built(*table)
            told[why] = 'laid'
        except MachineError as fault:
            told[why] = str(fault)
    report.check('a table that could leave the robot nowhere is refused, each for its own fault',
                 all(why in fault for why, fault in told.items()), told)
    names = [name.replace('_', '-') for name, by in joints.MOVES.items() if by == 'tools.cores.sensed']
    laid = {name: len(defmove.tables(name).names) for name in names}
    report.check('every sensed move of the robot is laid', len(laid) >= 7, laid)


def test_what_it_lies_as_reads_each_side(report):
    """How the robot lies reads its parts by the side near: its left knee the near one with its left near, the far one with
    its right, a turn of its trunk toward the near side the same either way."""
    import numpy as np
    from machine.body.figure import JOINTS
    from machine.moves import phases, sensed
    q = np.zeros(len(JOINTS))
    q[JOINTS.index('left_knee')], q[JOINTS.index('waist')] = 50.0, 7.0
    at = {side: dict(zip(phases.WHERE, sensed.where(phases.Senses(soles=0.5), 0.2, q, side).tolist())) for side in (0, 1)}
    got = [(z['knee'], z['knee_far'], z['waist'], z['soles'], z['short']) for z in at.values()]
    report.check('its parts by the side near', got == [(50.0, 0.0, 7.0, 0.5, 0.2), (0.0, 50.0, -7.0, 0.5, 0.2)], got)
