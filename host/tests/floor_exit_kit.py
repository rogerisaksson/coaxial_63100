"""The robot's way up off the floor (`machine.moves.sensed`, floor_exit.lisp).

Over onto its front, up on its knees and hands, rocked back onto its soles and stood up by its law: from lies its own text
never lays it in, limp as a fall leaves it, and from its seat. And what its phases may ask - ends, turns and falls by how
it lies, ankles that hold its balance.
"""
import math
from typing import Any

#: How the robot lies as it is told to rise: rolled about its length off its back (deg), its shoulders', elbows', hips' and
#: knees' angles (left, right, deg) as it is let go limp. On its front, its arms down its sides, it presses itself up; let go
#: a little off that it comes to rest leant 34 deg past its side, its lower arm behind it, and folds that arm where it is; on
#: its left side it is on its front by itself; on its back it rolls. 106 lies at random were risen from, 106 of 106.
LIES = {'on its front, its arms down': (180.0, (-46.0, -32.0), (91.0, 32.0), (-9.0, -8.0), (18.0, 16.0)),
        'leant toward its front, an arm behind it': (177.0, (-43.0, -33.0), (92.0, 34.0), (-6.0, -10.0), (18.0, 17.0)),
        'on its side, its knees bent': (90.0, (46.0, 59.0), (38.0, 69.0), (-28.0, -56.0), (71.0, 89.0)),
        'on its back, a leg out': (12.0, (-27.0, 68.0), (44.0, 40.0), (-12.0, -24.0), (65.0, 45.0))}
#: Told to rise it stands on its soles within UP_S (7-10 s from most lies, 14 where it tries by its other side), having
#: stepped STEPPED times at most to catch itself (none from any of the 106) and gone WENT m at most from where its law took
#: it over (under 0.2).
UP_S, STEPPED, WENT = 14.0, 1, 0.35


def _laid(roll, shoulders, elbows, hips, knees):
    """The robot's session, the robot limp on the floor as told, its other joints as it stands, and at rest."""
    import mujoco
    import numpy as np
    from machine.body import figure
    from machine.process import sprung, worker
    from machine.world import physics
    prev, (physics.ROOM, physics.SIGHT) = (physics.ROOM, physics.SIGHT), (0.0, 0.0)
    try:
        s = worker.session()
    finally:
        physics.ROOM, physics.SIGHT = prev
    g = s['g']
    w, m, d = g['world'], g['world'].model, g['world'].data
    worker.apply(s, {'say': 'lie_floor'})
    while g['t'] < 12.0 and sprung.doing(g) != 'floor_rest':
        worker.stepped(s)
    about = lambda axis, deg: np.array([math.cos(math.radians(0.5 * deg)),
                                        *(math.sin(math.radians(0.5 * deg)) * np.asarray(axis, float))])
    lay = np.zeros(4)
    mujoco.mju_mulQuat(lay, about((1, 0, 0), -90.0), about((0, 1, 0), roll))
    d.qpos[:7], d.qvel[:] = (0.0, 0.32, 0.0, *lay), 0.0
    for joint, deg in figure.stand().items():
        d.qpos[m.joint(joint).qposadr[0]] = math.radians(deg)
    for joint, pair in (('shoulder', shoulders), ('elbow', elbows), ('hip', hips), ('knee', knees)):
        for side, deg in zip(('left_', 'right_'), pair):
            d.qpos[m.joint(side + joint).qposadr[0]] = math.radians(deg)
    mujoco.mj_forward(m, d)
    own = m.body_rootid[m.geom_bodyid] == m.body('pelvis').rootid[0]
    while any(c.dist < 0.0 and own[c.geom].sum() == 1 for c in (d.contact[i] for i in range(d.ncon))) and d.qpos[1] < 1.0:
        d.qpos[1] += 0.02                                       # none of it in the floor: dropped limp from there
        mujoco.mj_forward(m, d)
    t0 = g['t']
    while g['t'] < t0 + 3.0:
        worker.stepped(s)
    return s, w


def rose(s, w, tossed=0.0):
    """{stood: s till it stands still on its soles, steps: the steps it took once its law had it, went: how far it went, m,
    trims: the drives its wear told a share of their torque} of its rise from where `s` has it lie, None where it does not;
    `tossed` m off the floor as its move begins."""
    from machine.law import modal
    from machine.process import sprung, worker
    g, d, trunk = s['g'], w.data, w.model.body('torso').id
    worker.apply(s, {'say': 'rise_floor'})
    t0, still, was, off, tossed = g['t'], 0, 0.0, None, float(tossed)
    out: dict[str, Any] = dict(stood=None, steps=0, went=0.0, trims=0)
    while out['stood'] is None and g['t'] < t0 + UP_S and s['fallen_at'] is None:
        worker.stepped(s)
        if g.get('played') is not None:
            d.qpos[1], tossed = d.qpos[1] + tossed, 0.0
        if g.get('played') is None and sprung.doing(g) in ('stand', 'rest'):
            at, swings = d.qpos[[0, 2]].copy(), float(g['a'][modal.SWINGS].max())
            off = at if off is None else off
            out['steps'] += int(swings > 0.0 >= was)
            out['went'], was = max(out['went'], math.hypot(*(at - off))), swings
        up = d.qpos[1] > 0.86 and d.xmat[trunk].reshape(3, 3)[1, 1] > 0.98 and sum(g['loads']) > 0.8 * float(g['fr'][modal.WEIGHT])
        still = still + 1 if up else 0
        out['stood'] = g['t'] - t0 if still > 500 else None
    out['trims'] = int((w.trim != 1.0).sum())
    return out


def test_the_robot_rises_off_the_floor_however_it_lies(report):
    """Limp on its front, leant toward it, on its side and its back, told to rise it stands within UP_S, its law taking it over
    flat on its soles;
    its wear reads nothing into the torques of its limbs lying on each other, and off the floor for a moment as it lies on its
    back it is not taken for up, nor for fallen as it comes down."""
    for how, (roll, *pose) in LIES.items():
        o = rose(*_laid(roll, *pose), tossed=0.03 * how.startswith('on its back'))
        report.check('off the floor, %s: on its soles in %.0f s' % (how, UP_S),
                     o['stood'] is not None and o['steps'] <= STEPPED and o['went'] <= WENT and o['trims'] == 0,
                     ', '.join('%s %s' % (k, v if v is None else '%.2f' % v) for k, v in o.items()))


def test_sat_on_the_floor_it_lets_itself_down_and_rises(report):
    """Sat on its fists, its scoot held: told to rise it folds its arms, lies back and rises as off its back; told a chair as it
    lies there, the errand waits till it stands."""
    from machine.process import sprung, worker
    from machine.world import physics
    prev, (physics.ROOM, physics.SIGHT) = (physics.ROOM, physics.SIGHT), (0.0, 0.0)
    try:
        s = worker.session()
    finally:
        physics.ROOM, physics.SIGHT = prev
    g = s['g']
    worker.apply(s, {'say': 'scoot_floor'})
    while g['t'] < 9.0:
        worker.stepped(s)
    sat = (g.get('played') or {}).get('name') == 'scoot'
    worker.apply(s, {'say': 'sit_chair'})
    waits, did, t0 = [], [], g['t']
    while g['t'] < t0 + UP_S and s['fallen_at'] is None and (g.get('_errand') or {}).get('said'):
        waits, did = waits + [g['_errand']['phase']], did + [sprung.doing(g)]
        worker.stepped(s)
    now = dict(g.get('_errand') or {})
    report.check('sat, told a chair: it rises first, its errand waiting', sat and list(dict.fromkeys(waits))[:2] == ['down', 'risen']
                 and list(dict.fromkeys(did)) == ['floor_rest', 'wake', 'get_up', 'stand'] and now.get('kind') == 'sit_chair'
                 and s['fallen_at'] is None and float(g['world'].data.qpos[1]) > 0.86,
                 'scooting %s, errand %s over %s; %.1f s on errand %s, pelvis %.2f, fallen %s' % (
                     sat, list(dict.fromkeys(waits)), list(dict.fromkeys(did)), g['t'] - t0, now.get('phase'),
                     g['world'].data.qpos[1], s['fallen_at']))


def test_fallen_the_robot_gets_up_where_it_lies(report):
    """Knocked off its feet, its session letting it, the robot lies RECOVER_S and gets up where it fell, its epoch the same;
    not let, its world is laid anew."""
    from machine.process import sprung, worker
    from machine.world import physics
    prev, (physics.ROOM, physics.SIGHT) = (physics.ROOM, physics.SIGHT), (0.0, 0.0)
    try:
        s = worker.session()
        for lets in (True, False):
            s['gets_up'], g, was = lets, s['g'], s['epoch']
            t0, fell, at = g['t'], None, (0.0, 0.0)
            worker.apply(s, {'push': (0.0, 0.0, -300.0), 'seconds': 0.3})
            while s['epoch'] == was and g['t'] < t0 + UP_S + 6.0 and not (fell and s['fallen_at'] is None and sprung.doing(g) == 'rest'
                                                                         and g['t'] > fell + sprung.RECOVER_S + 1.0):
                worker.stepped(s)
                if s['fallen_at'] is not None:
                    fell, at = s['fallen_at'], (float(g['world'].data.qpos[0]), float(g['world'].data.qpos[2]))
            d = s['g']['world'].data
            off = math.hypot(float(d.qpos[0]) - at[0], float(d.qpos[2]) - at[1])
            up = s['fallen_at'] is None and float(d.qpos[1]) > 0.86
            report.check('fallen, %s' % ('up by itself where it fell' if lets else 'not let, a new epoch'),
                         fell is not None and up and (s['epoch'] == was and off < 1.5 if lets else s['epoch'] == was + 1),
                         'fell %s, epoch %d after %d, %.1f s on, %.2f m off, pelvis %.2f, fallen %s' % (
                             fell and round(fell, 2), s['epoch'], was, s['g']['t'] - t0, off, d.qpos[1], s['fallen_at']))
    finally:
        physics.ROOM, physics.SIGHT = prev


def test_a_phase_ends_and_turns_by_how_the_robot_lies(report):
    """A phase over as the robot comes onto its side, lies level or its capture point comes back over its soles; gone on from
    to the phase it says as its chest faces down past its own threshold, begun anew as it faces up past another; its near side
    the one on top, as it begins and whenever it lies on its side; a joint that yields and is blocked as far as it goes; an
    ankle's goal where it holds the capture point."""
    from bed_exit_kit import _on, _table
    from machine.moves import sensed
    from machine.process import joints
    from tools.cores import sensed as c_sensed
    far = {'goals': {'knee': (90.0, 1.0)}}
    ends = [(':sided', 'chest', 40.0, 20.0, {'sided': 30.0}), (':level', 'up', 60.0, 10.0, {'flat': 25.0}),
            (':poised', 'poise', 0.2, 0.05, {'poised': 0.06})]
    got = [tuple(int(_on(_table({**far, 'ends': end}, **said), 1, **{sense: v})[1][sensed.PHASE]) for v in (no, yes))
           for end, sense, no, yes, said in ends]
    report.check('over on its side, level, balanced', got == [(1, 2)] * 3, 'phases %s' % got)
    turns = _table({**far, 'turns': ':back', 'on-front': -50.0, 'falls': ':done', 'on-back': 30.0},
                   **{'on-front': -20.0, 'on-back': 40.0, 'fallen': -200.0})
    got = [int(_on(turns, 1, chest=c)[1][sensed.PHASE]) for c in (0.0, -30.0, -60.0, 35.0)]
    report.check('on its front it goes on, on its back it begins anew, by its phase\'s own', got == [1, 1, 0, 2], 'phases %s' % got)
    top = _table({'near': {'knee': (20.0, 100.0)}}, topmost=45.0)
    sides = [_on(top, 100, left=v)[0] for v in (30.0, -30.0)]
    report.check('its near side is the one on top', [s['left_knee'] > 5.0 for s in sides] == [True, False]
                 and [s['right_knee'] > 5.0 for s in sides] == [False, True],
                 'knees %s' % [(round(s['left_knee'], 1), round(s['right_knee'], 1)) for s in sides])
    sides = [int(_on(top, 1, left=v, freer=r)[1][sensed.SIDE]) for v, r in ((30.0, -0.4), (30.0, 0.4), (-80.0, -0.4), (-80.0, 0.4))]
    report.check('it rolls over toward the side with more room, on its side already by the one on top', sides == [0, 1, 1, 1],
                 'sides %s' % sides)
    begun = _on(top, 1, left=30.0)[1]
    sides = [int(_on(top, 1, begun=begun, left=v)[1][sensed.SIDE]) for v in (30.0, -30.0, -80.0)]
    report.check('its near side turns to the other as that one lies on top', sides == [0, 0, 1], 'sides %s' % sides)
    blocks = [_table({'goals': {'shoulder': (90.0, 60.0)}, 'yields': y, 'ends': ':stilled'}, still=0.1) for y in (True, False)]
    got = [int(_on(tb, 3, lag=2.0 * float(sensed.REACH.max()))[1][sensed.PHASE]) for tb in blocks]
    report.check('stilled, a joint that yields is as far as it goes where it is blocked', got == [2, 1], 'phases %s' % got)
    ankle = _table({'goals': {'ankle': (0.02, 90.0, ':poise')}}, **{'poise-gain': 1000.0, 'ankle-lo': -40.0, 'ankle-hi': 30.0})
    fore, held, long = (_on(ankle, n, poise=p)[0]['left_ankle'] for n, p in ((200, 0.05), (200, 0.02), (4000, -0.1)))
    report.check('its ankles hold its capture point, within their range', fore > 2.0 and abs(held) < 1e-6 and abs(long + 40.0) < 1.0,
                 'ahead %.1f, there %.1f, long behind %.1f' % (fore, held, long))
    report.check('the floor\'s move is one the robot\'s loop plays', joints.MOVES['floor_exit'] == 'tools.cores.sensed'
                 and len(sensed.tables('floor-exit').names) <= c_sensed.P, str(sensed.tables('floor-exit').names))


def test_the_robot_knows_its_side_with_more_room(report):
    """Lying on its back with a cabinet 0.8 m off its left side, then its right: the other side has more room, by its pelvis's
    own IMU whatever way its head lies; none beside it, or one far off, both have."""
    import numpy as np

    from machine.senses import edge
    from machine.way import cocoon, sides
    was, got = cocoon.standing, []
    try:
        for yaw in (0.0, 70.0, 200.0):
            half = math.radians(0.5 * yaw)
            turn, back = (math.cos(half), 0.0, math.sin(half), 0.0), (math.cos(0.25 * math.pi), -math.sin(0.25 * math.pi), 0.0, 0.0)
            w, x, y, z = turn
            a, b = back[0], back[1]
            sense = np.zeros(edge.SENSED)
            sense[edge.QUAT] = (w * a - x * b, w * b + x * a, y * a + z * b, z * a - y * b)
            left = (math.cos(math.radians(yaw)), -math.sin(math.radians(yaw)))
            world = type('World', (), {'data': type('Data', (), {'qpos': np.array([0.3, 0.1, -0.2])})})
            for off in (0.8, -0.8, 6.0):
                cabinet = ('cabinet', (0.3 + off * left[0], 0.5, -0.2 + off * left[1]), (0.2, 0.5, 0.2), np.eye(3))
                cocoon.standing = lambda g, cabinet=cabinet: [cabinet]
                got.append(int(np.sign(round(sides.freer({'sense': sense, 'world': world}), 3))))
            cocoon.standing = lambda g: []
            got.append(int(sides.freer({'sense': sense, 'world': world})))
    finally:
        cocoon.standing = was
    report.check('its side with more room, whatever way it lies', got == [-1, 1, 0, 0] * 3, str(got))


def test_how_the_robot_lies_and_leans_is_its_pelvis_own(report):
    """`waits.lies`: its chest, its left side and its head up, deg, whatever way it faces; `waits.poised`: its capture point
    ahead of its soles' middle, the way its feet point, on its back and on its front alike."""
    import numpy as np
    from machine.law import modal, waits
    about = lambda axis, deg: np.array([math.cos(math.radians(0.5 * deg)),
                                        *(math.sin(math.radians(0.5 * deg)) * np.asarray(axis, float))])
    turned = lambda a, b: np.array([a[0] * b[0] - a[1:] @ b[1:], *(a[0] * b[1:] + b[0] * a[1:] + np.cross(a[1:], b[1:]))])
    y, fr, got = np.zeros(modal.SENSED), np.zeros(modal.FRAME), []
    lies = {'upright': (0.0, 0.0), 'on its back': (-90.0, 0.0), 'on its front': (90.0, 0.0), 'on its left side': (-90.0, 90.0)}
    for yaw in (0.0, 137.0):
        for pitch, roll in lies.values():
            y[modal.QUAT][:4] = turned(about((0, 1, 0), yaw), turned(about((1, 0, 0), pitch), about((0, 1, 0), roll)))
            got.append(tuple(round(v) for v in waits.lies(y)))
    want = [(0, 0, 90), (90, 0, 0), (-90, 0, 0), (0, -90, 0)]
    report.check('its chest, its left side and its head up as it lies, whatever way it faces',
                 [tuple(abs(a - b) <= 1 for a, b in zip(g, w)) for g, w in zip(got, want + want)] == [(True,) * 3] * 8, str(got))
    fr[modal.OMEGA], y[modal.COM], y[modal.VCOM] = 4.0, (0.1, 0.5, 0.3), (0.0, 0.0, 0.4)
    y[modal.SOLE] = (0.1, 0.0, 0.2, -0.1, 0.0, 0.2)
    ways = []
    for pitch in (0.0, -60.0, 100.0):
        y[modal.QUAT][:4] = about((1, 0, 0), pitch)
        ways.append(round(waits.poised(y, fr), 6))
    report.check('its balance ahead of its soles, leant either way', ways == [0.2] * 3, str(ways))
