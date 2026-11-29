#!/usr/bin/env python3
"""The robot's transfer on what bears it: each part's load, shear against its friction, and slip.

    python tools/sim/transfer.py --errand --rows 11.4 17.0              # test_errands' sit and rise from a chair
    python tools/sim/transfer.py --scene chair_behind --say sit_chair rise_chair@8.97 --rows 8.9 16
    python tools/sim/transfer.py --scene flat --say scoot_floor --rows 4 9 --every 0.05

A run read by the hook the robot's loop calls each pass (`introspect.Tap`) - read only, nothing wrapped: test_errands'
own F sit and rise as the test steps it (`--errand`: walked 2 s, stopped 4 s, a chair laid behind the robot,
sit_chair 5 s, rise_chair 6 s), or words said in a scene (`scenarios`). A row every `--every` s: the robot's doing
and its step (the upright one, or its closed chains' `chain.chained`); for each part (hands, pelvis, thighs, feet)
what bears it as the world has it (`struck.rubbing`: N, its shear over its friction times its load, its slip m/s);
how high each hand and each foot is over what lies under it and what that is (a ray straight down past its own
body); each arm's drives' targets against their angles, deg; the robot's centre of mass ahead of its feet's middle,
m. Nothing on a chair or a bed is named: what bears and what is under is the world's.
"""
import argparse
import math
import os
import sys

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [HOST, os.path.join(HOST, 'tests')]

#: The parts a row reads, the robot's bodies by side.
PARTS = (('Lhand', ('left_hand', 'left_fingers')), ('Rhand', ('right_hand', 'right_fingers')), ('pelvis', ('pelvis',)),
         ('thighs', ('left_thigh', 'right_thigh')), ('Lfoot', ('left_foot', 'left_toes')),
         ('Rfoot', ('right_foot', 'right_toes')))
#: The limbs whose height over what is under them a row reads.
REACHING = ('left_hand', 'right_hand', 'left_foot', 'right_foot')
#: The arms' drives whose targets a row reads against their angles.
ARMS = ('left_shoulder', 'left_elbow', 'right_shoulder', 'right_elbow')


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


def reading(window, every):
    """`each(s)`: a row every `every` s within `window` (s, s) - the parts' loads, shears and slips, the limbs'
    heights over what is under them, the arms' targets and angles, the centre of mass ahead of the feet."""
    import numpy as np
    from machine.process import introspect, sprung
    from machine.stack import chain
    tap, at = introspect.Tap(), [window[0]]
    print('ROW t doing step | part N shear/mu slip ... | limb height over-what ... | arm target/angle ... | com-feet')

    def each(s):
        g = s['g']
        if not window[0] <= g['t'] <= window[1] or g['t'] < at[0]:
            return
        snap = tap.passed(s)
        if snap is None:
            return
        at[0] = g['t'] + every
        world = g['world']
        m, d, mj = world.model, world.data, world._mj
        rub, root = snap['rubbing'], m.body_rootid[m.body('pelvis').id]
        parts = []
        for name, bodies in PARTS:
            fn, ft, slip, mu = (sum(rub.get(b, (0.0,) * 4)[k] for b in bodies) for k in range(4))
            seen = sum(b in rub for b in bodies)
            ratio = ft / (mu / max(seen, 1) * fn) if fn > 1e-6 and mu > 0.0 else 0.0
            parts.append('%s %4.0f %.2f %.3f' % (name, fn, ratio, slip))
        limbs = []
        for name in REACHING:
            far, hit = under(m, d, mj, m.body(name).id, root)
            limbs.append('%s %.3f %s' % (name.replace('left_', 'L').replace('right_', 'R'), far, hit))
        cmd = snap['drives']['cmd']
        arms = ['%s %+.0f/%+.0f' % (n.replace('left_', 'L').replace('right_', 'R'),
                                    math.degrees(cmd['target'].get(n, 0.0)),
                                    math.degrees(float(d.qpos[m.jnt_qposadr[m.joint(n).id]]))) for n in ARMS]
        R = d.xmat[m.body('pelvis').id].reshape(3, 3)
        ahead = R[:, 2] * np.array([1.0, 0.0, 1.0])
        ahead /= np.linalg.norm(ahead)
        feet = 0.5 * (d.xpos[m.body('left_foot').id] + d.xpos[m.body('right_foot').id])
        com = d.subtree_com[m.body_rootid[m.body('pelvis').id]]
        step = 'chain' if chain.chained(g.get('ask') or {'stance': (False, False)}) else 'upright'
        print('ROW %.3f %-20s %-7s | %s | %s | %s | %+.3f' % (g['t'], sprung.doing(g), step, '  '.join(parts),
                                                                 '  '.join(limbs), ' '.join(arms), float((com - feet) @ ahead)))
    return each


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
    errands._forwarded(s)
    worker.apply(s, {'say': 'sit_chair'})
    run(5.0)
    worker.apply(s, {'say': 'rise_chair'})
    run(6.0)
    return s


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--errand', action='store_true', help="test_errands' F sit and rise from a chair, as the test steps it")
    p.add_argument('--scene', default='flat', help='else the scene the words are said in (`scenarios`)')
    p.add_argument('--say', nargs='*', default=None, help='the words said, each WORD@S (at SAID_S where none)')
    p.add_argument('--secs', type=float, default=None, help="the said words' run, s (the window's end where none)")
    p.add_argument('--wobble', type=float, default=0.0, help='the robot laid turned this rad about up')
    p.add_argument('--rows', nargs=2, type=float, default=(11.4, 17.0), help='the window read, from..to s')
    p.add_argument('--every', type=float, default=0.1, help='s between rows')
    args = p.parse_args(argv)
    from tools.sim.footing import SAID_S
    each = reading(tuple(args.rows), args.every)
    if args.errand:
        s = errand(each)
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
