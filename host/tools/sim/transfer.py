#!/usr/bin/env python3
"""The robot's transfer on what bears it: each part's load, shear against its friction, and slip.

    python tools/sim/transfer.py --errand --rows 11.4 17.0              # test_errands' sit and rise from a chair
    python tools/sim/transfer.py --trial chair_behind --wobble -0.0002  # test_chair_seated's trial (or lodge)
    python tools/sim/transfer.py --scene chair_behind --say sit_chair rise_chair@8.97 --rows 8.9 16
    python tools/sim/transfer.py --scene flat --say scoot_floor --rows 4 9 --every 0.05
    python tools/sim/transfer.py --trial chair_behind --ask STANCE LET_GO --joints left_hip left_knee

A run read by the hook the robot's loop calls each pass (`introspect.Tap`) - read only, nothing wrapped: test_errands'
own F sit and rise as the test steps it (`--errand`: walked 2 s, stopped 4 s, a chair laid behind the robot,
sit_chair 5 s, rise_chair 6 s), or words said in a scene (`scenarios`). A row every `--every` s: the robot's doing
and its step (the upright one, or its closed chains' `chain.chained`); for each part (hands, pelvis, thighs, feet)
what bears it as the world has it (`struck.rubbing`: N, its shear over its friction times its load, its slip m/s);
how high each hand and each foot is over what lies under it and what that is (a ray straight down past its own
body); each arm's drives' (or `--joints`') targets against their angles, deg; the robot's centre of mass ahead of
its feet's middle, m, and how far across from its right foot to its left it stands (0 over the right, 1 over the left); the law's ask's fields named (`--ask`, `modal`'s), and its step's ask's or its
law's own values by key (`--said`, e.g. hand_cap or sat). Nothing on a chair or a bed is named: what
bears and what is under is the world's.
"""
import argparse
import math
import os
import sys

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [HOST, os.path.join(HOST, 'tests')]

from tools.dev import arithmetic

arithmetic.hold()

#: The parts a row reads, the robot's bodies by side.
PARTS = (('Lhand', ('left_hand', 'left_fingers')), ('Rhand', ('right_hand', 'right_fingers')), ('pelvis', ('pelvis',)),
         ('thighs', ('left_thigh', 'right_thigh')), ('Lfoot', ('left_foot', 'left_toes')),
         ('Rfoot', ('right_foot', 'right_toes')))
#: The limbs whose height over what is under them a row reads.
REACHING = ('left_hand', 'right_hand', 'left_foot', 'right_foot')
#: The arms' drives whose targets a row reads against their angles.
ARMS = ('left_shoulder', 'left_elbow', 'right_shoulder', 'right_elbow')
#: The errand's sit, s, before its rise is said; a trial's passes stood first, and its sit's most in the lodge, s.
SAT_S, STOOD, LODGE_S = 5.0, 500, 35.0


def under(m, d, mj, body, root):
    """(m, the name of what is under it) of robot body `body`: the nearest thing straight down from its origin that is
    not the robot (`root` its tree), a ray cast again past each of the robot's own geoms it meets; (inf, '-') none."""
    import numpy as np
    at, down, went = np.array(d.xpos[body], float), np.array([0.0, -1.0, 0.0]), 0.0
    for _ in range(8):
        geom = np.array([-1], dtype=np.int32)
        far = mj.mj_ray(m, d, at, down, None, 1, body, geom)
        if geom[0] < 0:
            return math.inf, '-'
        if m.body_rootid[m.geom_bodyid[int(geom[0])]] != root:
            return went + far, m.geom(int(geom[0])).name or 'geom%d' % geom[0]
        at, went = at + (far + 1e-4) * down, went + far + 1e-4
    return math.inf, '-'


def _short(name):
    """A side's body or joint said short."""
    return name.replace('left_', 'L').replace('right_', 'R')


def _borne(rub):
    """Each of PARTS: its load, N, its shear over what its friction holds, its slip, m/s, off the contacts `rub` by body."""
    parts = []
    for name, bodies in PARTS:
        fn, ft, slip, mu = (sum(rub.get(b, (0.0,) * 4)[k] for b in bodies) for k in range(4))
        seen = sum(b in rub for b in bodies)
        ratio = ft / (mu / max(seen, 1) * fn) if fn > 1e-6 and mu > 0.0 else 0.0
        parts.append('%s %4.0f %.2f %.3f' % (name, fn, ratio, slip))
    return parts


def _limbs(m, d, mj):
    """Each of REACHING: its height over what is under it, and that."""
    root = m.body_rootid[m.body('pelvis').id]
    return ['%s %.3f %s' % (_short(name), *under(m, d, mj, m.body(name).id, root)) for name in REACHING]


def _targets(m, d, cmd, joints):
    """Each of `joints`: its drive's target against its angle, deg."""
    return ['%s %+.0f/%+.0f' % (_short(n), math.degrees(cmd['target'].get(n, 0.0)),
                                math.degrees(float(d.qpos[m.jnt_qposadr[m.joint(n).id]]))) for n in joints]


def _balanced(m, d):
    """(the way the robot's pelvis faces, level; its centre of mass ahead of its feet's middle that way, m; how far over its
    left foot that is, 0 over the right)."""
    import numpy as np
    from machine import blas
    pelvis = m.body('pelvis').id
    R = d.xmat[pelvis].reshape(3, 3)
    ahead = R[:, 2] * np.array([1.0, 0.0, 1.0])
    ahead /= blas.norm(ahead)
    lf, rf = d.xpos[m.body('left_foot').id], d.xpos[m.body('right_foot').id]
    feet, com = 0.5 * (lf + rf), d.subtree_com[m.body_rootid[pelvis]]
    across = np.array([ahead[2], 0.0, -ahead[0]])
    return ahead, float(blas.mm(com - feet, ahead)), float(blas.mm(com - rf, across) / blas.mm(lf - rf, across))


def _values(g, names):
    """{name: the step's ask's value, else the law's own, nan without either} of `names`."""
    import numpy as np
    step_ask = g.get('ask') or {}
    return {k: np.asarray(step_ask.get(k, g.get(k, np.nan)), float) for k in names}


def _asks(ask, names):
    """`names`' values out of `ask`, each said."""
    import numpy as np
    return ['%s %s' % (k, ' '.join('%+.2f' % v for v in np.ravel(ask[k]))) for k in names]


def _outs(outs, names):
    """The latent's output fields `names`, each said, one of its parts a name each."""
    import numpy as np
    return ['%s %s' % (k, ' '.join('%s %+.3f' % (n, float(np.ravel(v)[0])) for n, v in outs[k].items())
                       if isinstance(outs[k], dict) else ' '.join('%+.3f' % v for v in np.ravel(outs[k])))
            for k in names]


def reading(window, every, asked=(), joints=ARMS, said=(), seat=None, chained=False, *, latent=()):
    """`each(s)`: a row every `every` s within `window` (s, s) - the parts' loads, shears and slips, the limbs'
    heights over what is under them, `joints`' targets and angles, the centre of mass ahead of the feet, the law's
    ask's fields `asked`, the step's ask's or the law's values `said`; on the seat geom `seat` as test_chair_seated
    measures it (`sat`); the closed chains' own lines on the pass (`chained`, `chain_trace.bodily` and
    `kinematics`); the latent's output fields named (`latent`, its OUT's)."""
    from machine.process import introspect, sprung
    from machine.stack import chain
    tap, at = introspect.Tap(), [window[0]]
    print('ROW t doing step | part N shear/mu slip ... | limb height over-what ... | joint target/angle ... | com-feet over-left'
          ' | ask ...')

    def each(s):
        g = s['g']
        if not window[0] <= g['t'] <= window[1] or g['t'] < at[0]:
            return
        snap = tap.passed(s)
        if snap is None:
            return
        at[0] = g['t'] + every
        world = g['world']
        m, d = world.model, world.data
        ahead, com_ahead, over = _balanced(m, d)
        step = 'chain' if chain.chained(g.get('ask') or {'stance': (False, False)}) else 'upright'
        told = _asks(snap['impedance']['ask'], asked) + _asks(_values(g, said), said) + _outs(snap['latent']['out'], latent)
        told += [sat(m, d, seat, ahead)] if seat else []
        print('ROW %.3f %-20s %-7s | %s | %s | %s | %+.3f %.2f | %s' % (
            g['t'], sprung.doing(g), step, '  '.join(_borne(snap['rubbing'])), '  '.join(_limbs(m, d, world._mj)),
            ' '.join(_targets(m, d, snap['drives']['cmd'], joints)), com_ahead, over, '  '.join(told)))
        if chained:
            from tools.cores import step as glue
            from tools.sim import chain_trace
            chain_trace.bodily(g, m, d)
            chain_trace.kinematics(snap, g, m, d, glue.regime())
    return each


def sat(m, d, seat, ahead):
    """The robot on the seat geom `seat` as test_chair_seated measures it: its pelvis's depth past the seat's front
    edge and its offset across, m; the seat's tilt and the trunk's from plumb, deg, and the trunk's lean along the
    robot's way `ahead` (+ forward); each hand on its thigh (1 a contact) and its gap to it, m."""
    from machine import blas
    import test_chair_seated as judged
    from machine.body import figure
    gid = m.geom(seat).id
    frame = d.geom_xmat[gid].reshape(3, 3)
    pel = blas.mm(frame.T, d.xpos[m.body('pelvis').id] - d.geom_xpos[gid])
    up = d.xmat[m.body('torso').id].reshape(3, 3)[:, 1]
    hands = judged.hand_thigh_stats(m, d, figure)
    return 'seat depth %.3f aside %+.3f tilt %.2f trunk %.2f lean %+.3f hands L %d %.4f R %d %.4f' % (
        pel[2] + m.geom_size[gid][2], pel[0], math.degrees(math.acos(min(1.0, float(frame[1, 1])))),
        math.degrees(math.acos(min(1.0, float(up[1])))), float(blas.mm(up, ahead)), hands['left'][0], hands['left'][1],
        hands['right'][0], hands['right'][1])


def errand(each):
    """test_errands' F sit and rise as the test steps it, `each(s)` after every step: the session."""
    import test_errands as errands
    from machine.law import modal
    from machine.moves import leap
    from machine.process import worker
    from machine.world import floor
    s = worker.session()

    def run(seconds):
        for _ in range(int(round(seconds / worker.DT))):
            worker.stepped(s)
            each(s)
    worker.apply(s, {'scenario': 'flat'})
    run(0.5)
    worker.apply(s, {'twist': errands.WALK})
    run(2.0)
    worker.apply(s, {'twist': errands.STOP})
    run(4.0)
    x, _, z = s['g']['y'][modal.SOLE].reshape(2, 3).mean(axis=0)
    floor.mocap(s['g']['world'], 'chair', (float(x), 0.0, float(z) - leap.MIDDLE + floor.behind('sit_chair', floor.CHAIR_SEAT[2])),
                math.pi)
    errands.forwarded(s)
    worker.apply(s, {'say': 'sit_chair'})
    run(SAT_S)
    worker.apply(s, {'say': 'rise_chair'})
    run(6.0)
    return s


def chair(each):
    """test_errands' chair case as the test steps it (`test_chair_and_bed_seated_and_rising`): the chair behind the
    robot's scene, a second, sit_chair, six seconds, rise_chair and seven more - `each(s)` after every step: the
    session."""
    from machine.process import worker
    from machine.world import physics
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()

    def run(seconds):
        for _ in range(int(round(seconds / worker.DT))):
            worker.stepped(s)
            each(s)
    worker.apply(s, {'scenario': 'chair_behind'})
    run(1.0)
    worker.apply(s, {'say': 'sit_chair'})
    run(6.0)
    worker.apply(s, {'say': 'rise_chair'})
    run(7.0)
    return s


def _sat(s, each, until, hold_s):
    """The session stepped till the robot has sat `hold_s`, or to `until` s or its fall: when its sit was held, None where
    it was not."""
    from machine.process import sprung, worker
    g, held = s['g'], None
    while g['t'] < until and s['fallen_at'] is None and s['epoch'] == 0:
        worker.stepped(s)
        each(s)
        if held is None and sprung.doing(g) == 'seated' and g.get('played') is None:
            held = g['t']
        if held is not None and g['t'] > held + hold_s:
            break
    return held


def _rose(s, each, rise_s, share):
    """The session stepped till the robot stands on its soles with `share` of its weight on them, or for `rise_s`."""
    from machine.law import modal
    from machine.process import sprung, worker
    g = s['g']
    t0, weight = g['t'], float(g['fr'][modal.WEIGHT])
    while g['t'] < t0 + rise_s and s['fallen_at'] is None and s['epoch'] == 0:
        worker.stepped(s)
        each(s)
        if (sprung.doing(g) in ('stand', 'rest') and g.get('played') is None and g['t'] >= t0 + 1.0
                and sum(g['loads']) / weight >= share):
            break


def trial(each, scene, wobble):
    """test_chair_seated's trial as it steps it (`_run_trial`): `scene` chair_behind on its own or the lodge's loose
    chair in the room, laid turned `wobble` rad, half a second, sit_chair, its hold HOLD_S once seated, rise_chair till
    it stands on its soles' share or RISE_S - `each(s)` after every step: the session."""
    import test_chair_seated as seated
    from machine.process import worker
    from machine.world import physics, room
    from tools.sim.engram_scenes import apply_wobble
    room_on = scene == 'lodge'
    physics.ROOM, physics.SIGHT = float(room_on), 0.0
    s = worker.session()
    if not room_on:
        worker.apply(s, {'scenario': scene})
    apply_wobble(s['g']['world'], wobble)
    for _ in range(STOOD):
        worker.stepped(s)
        each(s)
    worker.apply(s, {'say': 'sit_chair', **({'at': room.CHAIR_AT} if room_on else {})})
    held = _sat(s, each, (LODGE_S if room_on else 10.0) + seated.HOLD_S, seated.HOLD_S)
    if s['fallen_at'] is None and held is not None:
        worker.apply(s, {'say': 'rise_chair'})
        _rose(s, each, seated.RISE_S, seated.BOUNDS['rise_soles_min_frac'])
    print('held at %s, rise said %s' % (held, 'yes' if held is not None else 'no'))
    return s


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--errand', action='store_true', help="test_errands' F sit and rise from a chair, as the test steps it")
    p.add_argument('--chair', action='store_true', help="test_errands' chair case, as the test steps it")
    p.add_argument('--trial', default=None, help="test_chair_seated's trial: chair_behind or lodge")
    p.add_argument('--scene', default='flat', help='else the scene the words are said in (`scenarios`)')
    p.add_argument('--say', nargs='*', default=None, help='the words said, each WORD@S (at SAID_S where none)')
    p.add_argument('--secs', type=float, default=None, help="the said words' run, s (the window's end where none)")
    p.add_argument('--wobble', type=float, default=0.0, help='the robot laid turned this rad about up')
    p.add_argument('--rows', nargs=2, type=float, default=(11.4, 17.0), help='the window read, from..to s')
    p.add_argument('--every', type=float, default=0.1, help='s between rows')
    p.add_argument('--ask', nargs='*', default=(), help="the law's ask's fields a row reads (`modal`'s, e.g. STANCE)")
    p.add_argument('--said', nargs='*', default=(), help="the step's ask's or the law's values a row reads, by key")
    p.add_argument('--seat', default=None, help="the seat geom a row reads the robot on, as test_chair_seated does "
                                                "(chair_seat; the lodge's seat)")
    p.add_argument('--latent', nargs='*', default=(), help="the latent's output fields a row reads (its OUT's, e.g. ASKED)")
    p.add_argument('--chain', action='store_true', help="the closed chains' own lines after each row (chain_trace.bodily, kinematics)")
    p.add_argument('--joints', nargs='*', default=ARMS, help="the drives whose targets a row reads against their angles")
    args = p.parse_args(argv)
    from tools.sim.footing import SAID_S
    each = reading(tuple(args.rows), args.every, args.ask, args.joints, args.said, args.seat, args.chain, latent=args.latent)
    if args.errand or args.trial or args.chair:
        s = errand(each) if args.errand else chair(each) if args.chair else trial(each, args.trial, args.wobble)
        fell = s['fallen_at']
    else:
        from tools.sim import scenarios
        said = [(float(w.split('@')[1]) if '@' in w else SAID_S, {'say': w.split('@')[0]}) for w in (args.say or ())]
        scenarios.SCENARIOS['said'] = (args.scene, said, args.secs or args.rows[1], 'stands', None)
        fell = scenarios.ran('said', wobble=args.wobble, laid=each)['fell_at']
    print('fell %s' % fell)
    return 0


if __name__ == '__main__':
    sys.exit(main())
