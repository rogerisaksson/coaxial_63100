"""The robot's way out of bed (`machine.moves.sensed`, bed_exit.lisp).

Up onto its hands, lifted to its heels between them and its feet, over the edge ahead and seated: from its lie as the bed's
entry leaves it, and what its phases may ask - joints that yield, hips that hold the trunk, a phase it falls back to.
"""
import math
from typing import Any

#: Where it is laid at the bed's end before it lies down, m aside of its middle: its lies then 3 cm down the bed and 6 cm up
#: it, 18 deg askew. Told to rise, on its soles within UP_S (10.1 and 11.4 s; 22 before), its trunk rolled no farther than
#: ROLLED deg (9, 10; it rolled off the bed in 5 of 11 while it was tuned), no joint it drives past FAST deg/s (180).
ASIDE_M, UP_S, ROLLED, FAST = (0.0, 0.08), 14.0, 30.0, 220.0


def rose(aside):
    """{stood: s till it stands on its soles, rolled: the most its trunk rolled, deg, fast: the fastest joint its move drives,
    deg/s, borne: the most its hands and arms bore of it, freed: the least its pelvis and thighs did as they do, waves: strokes
    it counted} of its rise from where it lies `aside` m off the bed's middle, its standing None where it does not."""
    import numpy as np
    import bed_entry_kit
    from machine.law import modal
    from machine.moves import phases, sensed
    from machine.process import sprung, worker
    from machine.senses import edge
    from machine.world import physics
    prev, (physics.ROOM, physics.SIGHT) = (physics.ROOM, physics.SIGHT), (1.0, 0.0)
    try:
        s = bed_entry_kit._put(aside)
        g, w, begun = s['g'], s['g']['world'], False
        while g['t'] < bed_entry_kit.IN_S and s['fallen_at'] is None and not (begun and g.get('played') is None):
            worker.stepped(s)
            begun = begun or g.get('played') is not None
        for _ in range(int(1.0 / worker.DT)):
            worker.stepped(s)
        worker.apply(s, {'say': 'rise_bed'})
        t0, trunk, joints = g['t'], w.model.body('torso').id, phases.JOINT
        arms, seat = ([i for i, k in enumerate(edge.SKIN) if k.endswith(ends)] for ends in (
            ('_arm', '_forearm', '_hand', '_fingers'), ('pelvis', '_thigh')))
        out: dict[str, Any] = dict(stood=None, rolled=0.0, fast=0.0, borne=0.0, freed=9.0, waves=0)
        while out['stood'] is None and g['t'] < t0 + UP_S and s['fallen_at'] is None:
            worker.stepped(s)
            up, p = w.data.xmat[trunk].reshape(3, 3), g.get('played')
            out['rolled'] = max(out['rolled'], abs(math.degrees(math.atan2(up[1, 0], math.hypot(up[1, 1], up[1, 2])))))
            if p is not None and p.get('state') is not None:
                out['fast'] = max(out['fast'], float(np.degrees(np.abs(g['sense'][edge.QD][joints]).max())))
                felt = np.linalg.norm(g['sense'][edge.TOUCH].reshape(-1, 3), axis=1) / float(g['fr'][modal.WEIGHT])
                more = felt[arms].sum() > max(out['borne'], 0.3)
                out.update({'borne': float(felt[arms].sum()), 'freed': min(out['freed'], float(felt[seat].sum()))} if more else {})
                out['waves'] = int(p['state'][sensed.COUNT])
            if sprung.doing(g) in ('stand', 'tread', 'rest') and sum(g['loads']) > 0.9 * float(g['fr'][modal.WEIGHT]):
                out['stood'] = g['t'] - t0
    finally:
        physics.ROOM, physics.SIGHT = prev
    return out


def test_the_robot_rises_out_of_bed_over_its_hands_and_heels(report):
    """From the lies its way into bed leaves it in, one of them up the bed and askew, it is borne off the foam between its arms
    and its feet, comes to the edge ahead of its feet and stands."""
    for aside in ASIDE_M:
        o = rose(aside)
        report.check('out of bed, laid %+.2f m aside: borne off the foam, on its soles in %.0f s' % (aside, UP_S),
                     o['stood'] is not None and o['rolled'] <= ROLLED and o['fast'] <= FAST and o['borne'] >= 0.4 and o['freed'] <= 0.1,
                     ', '.join('%s %s' % (k, v if v is None else '%.2f' % v) for k, v in o.items()))


def _table(phase, done=None, **said):
    """A move of one phase `phase` that goes on to its end, `done` what that asks, `said` its numbers' own."""
    from machine.texts import defmove
    numbers = {'tol': 1.0, 'ramp': 0.1, 'arrive': 0.1, 'strokes': 9.0, 'trunk-gain': 4.0, 'hip-lo': -100.0, 'hip-hi': 0.0,
               'yield-from': 0.5, **said}
    return defmove.built('kit', {'constants': numbers, 'phases': (
        {'name': ':back', 'ends': ':reached', 'goals': {'waist': (5.0, 50.0)}},
        {'name': ':go', 'ends': ':reached', **phase}, {'name': ':done', 'ends': ':reached', **(done or {})})})


def _on(tb, passes, lag=0.0, begun=None, **senses):
    """(the command, deg, the state) after `passes` of `tb` from its phase :go, begun or from the state `begun`, every joint
    `lag` deg behind its command."""
    import numpy as np
    from machine.body.figure import JOINTS
    from machine.moves import phases, sensed
    cmd, state = np.zeros(len(JOINTS)), sensed.laid(tb, None, 0.0) if begun is None else begun.copy()
    state[sensed.PHASE] = 1.0
    told = {**dict.fromkeys(phases.SENSED, 0.0), **senses}
    for _ in range(passes):
        sensed.step(tb, state, cmd, cmd - lag, 0.0, 1e-3, *(told[k] for k in phases.SENSED))
    return dict(zip(JOINTS, cmd.tolist())), state


def test_a_joint_yields_its_hips_hold_the_trunk_it_falls_back(report):
    """A joint whose command runs ahead of it is told less of its rate from half its drive's torque on, CREEP of it at all of it;
    the hips fold as the trunk leans back past its pitch and open as it comes past it, within their range; fallen back past what
    a phase keeps the move begins anew; going out, a stroke is due while the edge ahead is farther than the next phase asks."""
    from machine.moves import phases, sensed
    reach = float(sensed.REACH[phases.SIDES.index('knee') * 2])
    yields = _table({'goals': {'knee': (90.0, 100.0)}, 'yields': True})
    free, half, whole = (_on(yields, 400, lag=k * reach)[0]['left_knee'] for k in (0.0, 0.75, 1.5))
    report.check('a joint is told less of its rate as its drive nears its torque', abs(half / free - 0.5) < 0.02
                 and abs(whole / free - sensed.CREEP) < 0.02, '%.1f %.1f %.1f deg in 0.4 s, reach %.1f' % (free, half, whole, reach))
    holds = _table({'goals': {'hip': (-30.0, 90.0, ':trunk')}})
    back, there, on = (_on(holds, 300, pitch=p)[0]['left_hip'] for p in (-50.0, -30.0, -10.0))
    folded = _on(holds, 4000, pitch=-60.0)[0]['right_hip']
    report.check('its hips hold its trunk at its pitch, within their range', back < -10.0 and there == 0.0 and on == 0.0
                 and abs(folded + 100.0) <= 1.0, 'leant back 20 deg %.1f, there %.1f, past it %.1f, long back %.1f' % (back, there, on, folded))
    leant = {'pitch': (-70.0, 90.0)}
    falls = _table({'goals': {'knee': (90.0, 100.0)}, 'while': leant}, {'from': leant})
    up, down = (int(_on(falls, 1, pitch=p)[1][sensed.PHASE]) for p in (-60.0, -80.0))
    report.check('fallen back past what its phase keeps it begins anew', (up, down) == (1, 0), 'phases %d, %d' % (up, down))
    out = _table({'goals': {'knee': (2.0, 100.0)}, 'counts': True}, {'from': {'short': (-9.0, 0.3)}}, outward=1.0)
    far, near = (_due(out, m) for m in (0.5, 0.2))
    report.check('going out a stroke is due while the edge ahead is farther than the next phase asks', (far, near) == (0, 2),
                 'phases %d, %d' % (far, near))


def _due(tb, ahead):
    """The phase `tb` goes to as its :go ends with the edge `ahead` m off."""
    from machine.moves import sensed
    for passes in range(1, 200):
        at = int(_on(tb, passes, ahead=ahead)[1][sensed.PHASE])
        if at != 1:
            return at
    return 1
