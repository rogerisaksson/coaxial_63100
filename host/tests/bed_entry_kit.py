"""The robot's way into bed (`machine.moves.sensed`, bed_entry.lisp).

Caught on its hands and wriggled to the middle, each joint's speed carried, a push held back to what its feet bear, its
pelvis shifted toward the middle.
"""
import math

#: The ways it is laid at the bed's end, m aside of its middle; a way in at most, s; its landing's head at most, m/s (0.95
#: to 1.03 over 10 starts; laid back straight 2.3); how near the middle it ends along the bed and across it, m (0.06 and
#: 0.11 there), and the farthest its trunk rolls on the way, deg (34).
ASIDE_M, IN_S, HEAD_M_S, ALONG_M, ACROSS_M, ROLLED = (0.0, -0.08), 26.0, 1.4, 0.12, 0.18, 50.0


def _put(aside):
    """(the robot's session at the lodge bed's end facing away, `aside` m of its middle, told to lie down)."""
    from machine.law import poise
    from machine.process import sprung, worker
    from machine.way import dock
    from machine.world import room
    s = worker.session()
    out = poise.HALF_M + dock.standoff('lie_bed', 2.0 * room.BED[1])
    sprung.relaid(s['g'], (room.BED_AT[0] + aside, room.BED_AT[1] - room.BED[2] - out), math.pi)
    for _ in range(500):
        worker.stepped(s)
    worker.apply(s, {'say': 'lie_bed', 'at': room.BED_AT})
    return s


def went(aside):
    """({caught: the most its hands bore before its back did, head: its head's speed as its back came down, m/s, along, across:
    how far of the bed's middle it lies, m, rolled: the most its trunk rolled, deg}, the sides that led a wave, ended)."""
    import numpy as np
    from machine.law import modal
    from machine.moves import sensed
    from machine.texts import defmove
    from machine.process import worker
    from machine.senses import edge
    from machine.world import physics, room
    prev, (physics.ROOM, physics.SIGHT) = (physics.ROOM, physics.SIGHT), (1.0, 0.0)
    try:
        s = _put(aside)
        g, w = s['g'], s['g']['world']
        d, head, trunk = w.data, w.model.body('head').id, w.model.body('torso').id
        hands = [edge.SKIN.index(side + part) for side in ('left', 'right') for part in ('_hand', '_fingers')]
        names, was, begun, led = defmove.tables('bed-entry').names, None, False, []
        out = dict(caught=0.0, head=0.0, rolled=0.0, along=9.0, across=9.0)
        while g['t'] < IN_S and s['fallen_at'] is None and not (begun and g.get('played') is None):
            worker.stepped(s)
            p = g.get('played')
            if p is None or p.get('state') is None:
                continue
            begun, name = True, names[int(p['state'][sensed.PHASE])]
            felt = np.linalg.norm(g['sense'][edge.TOUCH].reshape(-1, 3), axis=1) / float(g['fr'][modal.WEIGHT])
            at = d.xpos[head].copy()
            speed = 0.0 if was is None else float(np.linalg.norm(at - was)) / worker.DT
            was = at
            if name in ('tip', 'down', 'back'):
                out['caught'] = max(out['caught'], float(felt[hands].sum()))
            if name in ('back', 'draw'):
                out['head'] = max(out['head'], speed)
            if name == 'push':
                led.append(int(p['state'][sensed.SIDE]))
            up = d.xmat[trunk].reshape(3, 3)
            out['rolled'] = max(out['rolled'], abs(math.degrees(math.atan2(up[1, 0], math.hypot(up[1, 1], up[1, 2])))))
        out.update(along=abs(float(d.qpos[2]) - room.BED_AT[1]), across=abs(float(d.qpos[0]) - room.BED_AT[0]))
        ended = begun and g.get('played') is None and s['fallen_at'] is None
    finally:
        physics.ROOM, physics.SIGHT = prev
    return out, sorted(set(led)), ended


def test_the_robot_lands_on_its_hands_and_wriggles_to_the_beds_middle(report):
    """Off the bed's end it leans back onto its hands and folds down over them, its head no faster than HEAD_M_S as its back
    comes down, then goes up the bed in waves and lies at its middle."""
    for aside in ASIDE_M:
        o, led, ended = went(aside)
        report.check('into bed %+.2f m aside: caught on its hands, down softly, waved to its middle' % aside,
                     ended and o['caught'] >= 0.1 and o['head'] <= HEAD_M_S and o['along'] <= ALONG_M
                     and o['across'] <= ACROSS_M and o['rolled'] <= ROLLED,
                     '%s, led %s, ended %s' % (', '.join('%s %.2f' % kv for kv in o.items()), led, ended))


def _table(ends=':reached', **said):
    """A move of one phase that opens the near knee 60 deg at 100 deg/s and folds the far one, over by `ends`, `said` its numbers'
    own."""
    from machine.texts import defmove
    numbers = {'tol': 1.0, 'home': 100.0, **said}
    return defmove.built('kit', {'constants': numbers, 'holds': False, 'phases': (
        {'name': ':go', 'ends': ends, 'swaps': True, 'grips': 'grip-lo' in said, 'shifts': True,
         'near': {'knee': (60.0, 100.0)}, 'far': {'knee': (20.0, 100.0)}, 'goals': {'waist': (5.0, 50.0), 'hip-roll': (8.0, 100.0)}},
        {'name': ':done', 'ends': ':reached'})})


def _played(tb, passes, **senses):
    """(each pass's knees (left, right), waist and hips' rolls (left, right), deg, the state left) of `passes` of `tb` from every joint at 0."""
    import numpy as np
    from machine.body.figure import JOINTS
    from machine.moves import phases, sensed
    cmd, state, out = np.zeros(len(JOINTS)), sensed.laid(tb, None, 0.0), []
    told = {**dict.fromkeys(phases.SENSED, 0.0), 'soles': 1.0, 'half': 1.1, **senses}
    for _ in range(passes):
        sensed.step(tb, state, cmd, cmd, 0.0, 1e-3, *(told[k] for k in phases.SENSED))
        out.append([cmd[JOINTS.index(j)] for j in ('left_knee', 'right_knee', 'waist', 'left_hip_roll', 'right_hip_roll')])
    return np.array(out), state


def test_a_moves_speed_is_carried_its_push_gripped_its_pelvis_shifted(report):
    """A joint comes up to its rate in RAMP and in to its goal without a step in its speed, never past it; a phase that grips opens the knees
    none under GRIP-LO of the robot on its soles and half as fast halfway to GRIP-HI, and is over there once the robot is still;
    the near and far sides go to their own goals, and change over; aside of the middle the hips roll together, 100 deg a metre,
    to shift the pelvis there."""
    import numpy as np
    from machine.moves import sensed
    eased, _state = _played(_table(ramp=0.2, arrive=0.1), 900)
    v = np.diff(eased[:, 0]) / 1e-3
    stepped = float(np.abs(np.diff(v)).max())
    straight, _state = _played(_table(), 100)            # told no ramp: at its rate from its first pass
    report.check('each side to its own goal, a speed up in its ramp and no step in it',
                 abs(eased[-1, 0] - 60.0) < 1.0 and abs(eased[-1, 1] - 20.0) < 1.0 and eased[:, 0].max() <= 60.0 and v.max() <= 100.0 + 1e-9
                 and stepped <= 100.0 / 0.2 * 1e-3 * 1.01 + 1e-9 and abs(v[99] - 50.0) < 1.0 and abs(straight[99, 0] - 10.0) < 1e-9,
                 'ends %s, a pass changes it %.2f deg/s, at 0.1 s %.1f' % (eased[-1].round(1).tolist(), stepped, v[99]))
    grip = {'grip-lo': 0.4, 'grip-hi': 0.6, 'still': 0.02}
    slack, half, whole = (_played(_table(**grip), 100, soles=x)[0][-1, 0] for x in (0.4, 0.5, 0.6))
    report.check('a push opens its knees only as fast as its feet bear', slack == 0.0 and abs(half / whole - 0.5) < 1e-9,
                 '%.2f %.2f %.2f deg in 0.1 s' % (slack, half, whole))
    over = [_played(_table(':middle', **grip), 50, along=1.0, soles=soles, speed=speed)[1][sensed.PHASE]
            for soles, speed in ((0.4, 0.0), (0.4, 0.1), (0.6, 0.0))]
    report.check('a push its feet hold back is over once the robot is still, not on a bounce', over == [1.0, 0.0, 0.0], over)
    rolled = [_played(_table(), 700, aside=o)[0][-1, 3:].round(1).tolist() for o in (0.0, 0.05, -0.5)]
    turned, state = _played(_table(), 700)
    report.check('the sides change over, and the hips turn together toward the middle, SHIFTED at most',
                 state[sensed.SIDE] == 1.0 and turned[40, 2] > 0.0 and rolled == [[8.0, 8.0], [13.0, 3.0], [-4.0, 20.0]],
                 'near side %d, hips %s' % (state[sensed.SIDE], rolled))
