"""A bench row traced through the robot's chain QP: joints, contacts, the way chosen, laws met or not.

The python twin stands in for wbc_chain.c as `chain_bounded.py` runs it (a variant, a turned start); each line counts
the passes whose QP met its laws and those it could not (the least squares alone, the robot's torques shrunk).

    python -X utf8 tools/sim/chain_trace.py bed_leg --variant twin --wobble 8 --since 5 --until 11
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import arithmetic

arithmetic.hold()

import numpy as np

from machine import blas

#: A contact's mode (`chain_qp.unknowns`): a sled at rest; one that slides, its friction along its way.
STATIC, SLIDING = 1, 2

#: The joints a line shows: the robot's left hip, left knee and spine.
SHOWN = ('left_hip', 'left_knee', 'spine')


def _named(m, k):
    """Body `k`'s name, a sole's by its side where `k` counts under 0."""
    return m.body(k).name if k >= 0 else 'sole%d' % (-1 - k)


def _arc(turn, x):
    """`turn` (math.asin, math.acos) of `x`, deg, `x` held to a unit's."""
    return math.degrees(turn(max(-1.0, min(1.0, x))))


def _driven(names):
    """Those of the joints `names` a drive turns, in order."""
    from machine.body import drives
    return [j for j in names if drives.passive(j) is None]


def _posed(g, m, d, driven):
    """A line: the robot's hips' roll, its trunk off plumb and as asked, its joints against its posture."""
    from machine.stack import chain
    # the robot's hips' line off level (+ its right hip up: on its left side) and its trunk off plumb, deg
    # (`stunts`'s)
    hips = d.xpos[m.body('right_thigh').id] - d.xpos[m.body('left_thigh').id]
    trunk = d.xpos[m.body('head').id] - d.xpos[m.body('pelvis').id]
    roll = _arc(math.asin, float(hips[1]) / max(float(blas.norm(hips)), 1e-9))
    plumb = _arc(math.acos, float(trunk[1]) / max(float(blas.norm(trunk)), 1e-9))
    # the robot's joints' angle and its posture's target for each, deg (its driven joints' order, `wbc.Body`'s: no
    # passive spring)
    ask = g.get('ask', {})
    q, want = g.get('s', {}).get('q'), ask.get('posture')
    joints = ' '.join('%s %+4.0f>%+4.0f' % (j, math.degrees(float(q[driven.index(j)])), math.degrees(float(want[driven.index(j)])))
                      for j in SHOWN) if q is not None and want is not None else ''
    # the robot's trunk's turn as its chain is asked it (`chain.tasks`' second turn), off plumb, deg
    turns = ask.get('turns', ())
    asked = _arc(math.acos, float(chain.ways(np.asarray(turns[1], float))[1][1])) if len(turns) > 1 else math.nan
    print('       hips roll %+4.0f trunk off plumb %3.0f asked %3.0f %s' % (roll, plumb, asked, joints), flush=True)


def _borne(g, m):
    """A line of the robot's let-go feet (`borne.LET`'s patches), a side each: the cap its release lays on them
    (`g['let_cap']`, `cascade.released`), how far each leg is released (`g['emancipated']`), what they feel and what its
    step put on them (`got['borne']`, its step's contacts in `s['contacts']`' order), N up. {body: (felt, its step's
    share, the give its skin reads)} of all that bears the robot."""
    from machine.senses.borne import LET
    z = np.asarray(g.get('got', {}).get('borne', np.zeros((0, 3))), float).reshape(-1, 3)
    felt_up, step_up, by = [0.0, 0.0], [0.0, 0.0], {}
    for i, c in enumerate(g.get('s', {}).get('contacts', ())):
        planned = float(z[i][1]) if i < len(z) else math.nan
        if int(c.get('patch', 0)) >= LET:
            felt_up[int(c['patch']) // LET - 1] += float(c['f'][1])
            step_up[int(c['patch']) // LET - 1] += planned
        nm = _named(m, int(c.get('body', -1)))
        felt, step, give = by.get(nm, (0.0, 0.0, 0.0))
        by[nm] = (felt + float(c['f'][1]), step + planned, max(give, float(c.get('give', 0.0))))
    cap, gamma = np.asarray(g.get('let_cap', (math.inf, math.inf)), float), np.asarray(g.get('emancipated', (0.0, 0.0)), float)
    print('       let-go feet cap %5.0f %5.0f released %.2f %.2f felt %4.0f %4.0f step %4.0f %4.0f %s' % (
        cap[0], cap[1], gamma[0], gamma[1], felt_up[0], felt_up[1], step_up[0], step_up[1],
        'program' if g.get('played') is not None else 'law'), flush=True)
    return by


def bodily(g, m, d):
    """The robot's body this pass, a line each: its hips' roll, its trunk off plumb and as asked,
    the robot's joints against its posture; its let-go feet; its step's accelerations
    against its world's; what bears it as felt and as its step counted on it; the robot's
    step's torques against what its actuators applied."""
    from machine.body.figure import JOINTS
    from machine.law import se2
    driven, got = _driven(JOINTS), g.get('got', {})
    _posed(g, m, d, driven)
    by = _borne(g, m)
    # the robot's step's accelerations (`got['qacc']`) against its world's (MuJoCo's last), deg/s^2
    qacc, tau, act = got.get('qacc'), got.get('tau'), getattr(g.get('body'), 'act', None)
    if qacc is not None and act is not None:
        print('       acc step>world ' + ' '.join('%s %+6.0f>%+6.0f' % (
            j, math.degrees(float(qacc[act[driven.index(j)]])), math.degrees(float(d.qacc[act[driven.index(j)]])))
            for j in SHOWN), flush=True)
    # what bears the robot by body: what it feels against what its step counted on, N up, the most
    # felt first; the give its skin reads of it, m/s^2 a N (`borne.read`'s)
    print('       up felt>step ' + ' '.join('%s %.0f>%.0f (%.2g)' % (nm, *by[nm])
                                          for nm in sorted(by, key=lambda n: -abs(by[n][0]))[:5]), flush=True)
    # the robot's drives: the torque its step asked (`got['tau']`) against what its world's actuators
    # applied and its passive forces (the robot's boards' damping, `qfrc_passive`), N m, and how limp it rests
    # (`se2.limp`)
    if tau is not None and act is not None:
        print('       tau step>applied ' + ' '.join('%s %+5.1f>%+5.1f pas %+5.1f' % (
            j, float(tau[driven.index(j)]), float(d.qfrc_actuator[act[driven.index(j)]]),
            float(d.qfrc_passive[act[driven.index(j)]])) for j in SHOWN) + ' limp %.2f' % se2.limp(g), flush=True)


def _level1(g, got, contacts, driven):
    """A line of the rows level 1 held: the laws' rows a contact (2 held or 3 free - `holds`, the step's -, 8 of its
    pyramid where its tangents are unknown, a static sled's 2; `chain_qp.level1`), then the robot's torques' bounds (nd
    each way): which drives sit on a bound. `holds` of each contact."""
    holds, modes = got.get('holds') or [True] * len(contacts), got.get('modes') or [0] * len(contacts)
    laws = sum((2 if holds[i] else 3) + (0 if modes[i] == SLIDING else 8) + (2 if modes[i] == STATIC else 0) for i in range(len(contacts)))
    held1, nd = (got.get('held') or ((), ()))[0], len(g['body'].act)
    bound = sorted((i - laws) % nd for i in held1 if laws <= i < laws + 2 * nd)
    print("       kin    level 1 held %d rows (%d of the contacts' laws), torque bounds on %s" % (
        len(held1), sum(1 for i in held1 if i < laws), ' '.join(driven[i] for i in bound) or 'none'), flush=True)
    return holds


def _arms(g, d, body, got, driven):
    """A line a joint of the arms: where it is, its speed and its peak, what the step meant and what the world did, its
    torques - the step's ask, the world's actuator, its clamp and its mesh's friction (the band a change under it never
    leaves), N m."""
    from machine.body import drives
    from machine.stack.shrunk import box
    vadr = g['world'].vadr
    lo_hi = box(g['body'], g['ask'])[1:] if g.get('ask') else (None, None)
    for j, name in enumerate(body['angles']):
        if not any(part in name for part in ('shoulder', 'elbow', 'wrist')):
            continue
        plan = math.degrees(float(np.asarray(got['qacc'])[vadr[j]])) if 'qacc' in got else math.nan
        i = driven.index(name) if name in driven else -1
        asked = float(np.asarray(got['tau'])[i]) if i >= 0 and 'tau' in got else math.nan
        low, high = (float(side[i]) if i >= 0 and side is not None else math.nan for side in lo_hi)
        print('       kin    %-20s %+6.0f deg %+6.0f deg/s (peak %5.0f) | plan %+7.0f world %+7.0f deg/s^2 | tau %+5.1f>%+5.1f in [%+4.0f, %+4.0f] mesh %.1f' % (
            name, body['angles'][name], body['speeds'][name], body['peaks'][name], plan, math.degrees(float(d.qacc[vadr[j]])),
            asked, float(d.qfrc_actuator[vadr[j]]), low, high, drives.mesh(name)), flush=True)


def _framed(got, contacts, holds, way):
    """A line a contact in its frame (`chain.frame` of its normal) as the snapshot has it (`contacts`, `wrench`): what it
    feels and what the step planned, normal and shear, N; the normal acceleration the plan foresaw (+ out of its
    support; `al`, the python twin's) and its speed into it, m/s; each force's part along the robot's sled's `way`,
    world."""
    from machine.stack import chain
    z, al = np.asarray(got.get('borne', ()), float).reshape(-1, 3), got.get('al')
    for i, c in sorted(enumerate(contacts), key=lambda ic: -float(blas.norm(ic[1]['f'])))[:8]:
        if i >= len(z):
            continue
        Q = chain.frame(*c['n'])
        fl, zl, vn = blas.mm(Q, np.asarray(c['f'], float)), blas.mm(Q, z[i]), float(blas.mm(Q[0], np.asarray(c['v'], float)))
        print('       frame  %-16s %s felt n %5.0f t %4.0f  step n %5.0f t %4.0f  a_n %+6.1f v_n %+.2f  way felt %+4.0f step %+4.0f' % (
            c['body'], 'held' if holds[i] else 'free', fl[0], np.hypot(fl[1], fl[2]), zl[0], np.hypot(zl[1], zl[2]),
            float(al[3 * i]) if al is not None else math.nan, vn, float(blas.mm(np.asarray(c['f'], float), way)), float(blas.mm(z[i], way))), flush=True)


def kinematics(snap, g, m, d, regime):
    """The robot's kinematics this pass through its introspection's snapshot (`introspect.Tap`): the robot's
    pelvis's speed along its way and up against the twist told (m/s), the robot's arms' joints - angle, speed and its
    peak since the last snapshot (deg, deg/s; `body`) -, and for each what the robot's step meant to do against what
    the robot's world did (deg/s^2, `wrench.qacc` against the world's), its base's the same (m/s^2); the rows
    level 1 held by kind; each contact in its frame as the snapshot's `contacts` and `wrench` layers have it - felt and
    planned, normal and shear, N, the normal acceleration the plan foresaw and its speed into its support, each force's
    part along the robot's sled's way -; the hands' slip on what bears them (m/s)."""
    from machine.senses.borne import CARPAL, LET
    from machine.stack import chain
    body, got, contacts = snap['body'], snap['wrench'], snap['contacts']
    way = chain.ways(g['s']['turns'][0]['quat'])[2] if g.get('s') else np.array([0.0, 0.0, 1.0])
    vel, acc = np.asarray(d.qvel[:3], float), np.asarray(d.qacc[:3], float)
    plan = np.asarray(got['qacc'], float)[:3] if 'qacc' in got else np.full(3, math.nan)
    print('       kin    pelvis along %+.3f up %+.3f m/s (told %+.2f) | base along plan %+5.2f world %+5.2f, up plan %+5.2f world %+5.2f m/s^2 | let %d' % (
        float(blas.mm(vel, way)), float(vel[1]), float(g.get('ask', {}).get('twist', (0.0,))[0]), float(blas.mm(plan, way)), float(blas.mm(acc, way)),
        float(plan[1]), float(acc[1]), len(getattr(g['body'], 'chain_let', ()))), flush=True)
    driven = _driven(body['angles'])
    holds = _level1(g, got, contacts, driven)
    _arms(g, d, body, got, driven)
    _framed(got, contacts, holds, way)
    for c in contacts:
        if CARPAL <= int(c['patch']) < LET:
            slip, n = np.asarray(c['v'], float), np.asarray(c['n'], float)
            print('       kin    %-20s slip %.3f m/s along, %+.3f out' % (
                c['body'], float(blas.norm(slip - blas.mm(slip, n) * n)), float(blas.mm(slip, n))), flush=True)


def _kept(b, load, warm, let, step):
    """`step()`, then the body `b`'s load, its warm start and what it let go as they were."""
    try:
        return step()
    finally:
        b.load, b.chain_warm, b.chain_let = load, warm, set(let)


def replayed(g, regime, flags):
    """The robot's last closed-chain pass replayed on its own inputs (`g['solve_in']`, as the robot's step was
    called): each body as it feels it bear the robot and as its QP gives it, N up, its laws met or
    not; the replay's torques against the pass's; then the QP with each of its asks let go - the robot's posture,
    the robot's turns, both - whose rows ask what of its contacts (the most felt three)."""
    from machine.stack import chain
    b, (sc, ask) = g['body'], g['solve_in']
    m, load, warm = g['world'].model, np.array(b.load, copy=True), getattr(b, 'chain_warm', ((), ()))
    let = set(getattr(b, 'chain_let', ()))
    got = _kept(b, load, warm, let, lambda: chain.step(b, sc, ask, regime, *flags))
    contacts = sc.get('contacts', ())
    names = [_named(m, int(c.get('body', -1))) for c in contacts]
    felt = {n: sum(float(c['f'][1]) for c, n2 in zip(contacts, names) if n2 == n) for n in set(names)}
    # each point's speed along the force it feels, m/s (+ out of what bears it), the robot's bodies' most
    Q = chain.frames(np.concatenate([np.asarray(c['n'], float) for c in contacts])) if len(contacts) else np.zeros((0, 3, 3))
    vn = [float(blas.mm(Q[i, 0], blas.mm(np.asarray(c['J'], float), sc['v']))) for i, c in enumerate(contacts)]

    def up(solved, nm):
        return sum(float(solved['borne'][i][1]) for i, n in enumerate(names) if n == nm)
    for nm in sorted(felt, key=lambda n: -felt[n])[:6]:
        print('       replay %-16s felt %5.0f step %5.0f v_n %+.2f' % (
            nm, felt[nm], up(got, nm), max((vn[i] for i, n in enumerate(names) if n == nm), key=abs)), flush=True)
    print("       replay's laws %s, residual %.2g N, torques off the pass's %.2g N m" % (
        'met' if got.get('met') else 'NOT met', got['residual'],
        float(np.abs(np.asarray(got['tau']) - np.asarray(g['got']['tau'])).max())), flush=True)
    top = sorted(felt, key=lambda n: -felt[n])[:3]
    for what, kw in (('no posture', {'posture': 0.0}), ('no turns', {'turn': 0.0}), ('neither', {'posture': 0.0, 'turn': 0.0})):
        gone = _kept(b, load, warm, let, lambda kw=kw: chain.step(b, sc, ask, regime._replace(**kw), *flags))
        print('       replay %-10s ' % what + ' '.join('%s %.0f' % (nm, up(gone, nm)) for nm in top), flush=True)


def _way(g, ask):
    """How a line says what chose a way: the swing, the stance, what is let go, the recline, the prop."""
    return 'swing %s stance %s let_go %s reclined %.1f prop %.2f' % (
        sorted(ask.get('swing', {})), ask.get('stance'), ask.get('let_go'), float(ask.get('reclined', 0.0)),
        float(g.get('s', {}).get('prop', (math.nan,))[0]))


def _called(chained):
    return 'chain' if chained else 'upright'


class _Told:

    """A row's passes told: each whose way its latch would choose otherwise, and a line each `args.every` s between
    `args.since` and `args.until`."""

    def __init__(self, args, regime, flags):
        from machine.process import introspect
        self.args, self.regime, self.flags = args, regime, flags
        self.seen, self.last, self.tap, self.kept = {'calls': 0, 'unmet': 0}, -math.inf, introspect.Tap(), None

    def tell_way(self, g, ask):
        """What the pass's ask chose: said where its latch parts from it, counted where the chain's QP ran."""
        from machine.stack import chain
        # every pass the way chosen otherwise than were the robot lying as its support's latch has it
        # (reclined alone), and what bears it off its soles (`borne`'s prop, of its weight;
        # `somatic.asked`'s propped)
        latched, chained = chain.chained(dict(ask, propped=True)), chain.chained(ask)
        if latched != chained:
            print('%6.3f way %s, latched %s: %s palms %.2f' % (
                g['t'], _called(chained), _called(latched), _way(g, ask),
                float(np.sum(g.get('s', {}).get('palms', (math.nan,))))), flush=True)
        if chained and g.get('got'):
            # the passes since the last line, and those whose QP could not meet its laws (the python twin says)
            self.seen['calls'] += 1
            self.seen['unmet'] += int(not g['got'].get('met', True))

    def trace_pass(self, s):
        """A pass of the robot's session, its line where one is due."""
        from machine.stack import chain
        g = s['g']
        t, ask = g['t'], g.get('ask', {})
        if ask:
            self.tell_way(g, ask)
        snap = self.tap.passed(s)
        self.kept = snap if snap is not None else self.kept
        if t < self.args.since or t > self.args.until or t - self.last < self.args.every:
            return
        self.last = t
        m, d = g['world'].model, g['world'].data
        if self.kept is not None and self.args.kin:
            kinematics(self.kept, g, m, d, self.regime)
        bodily(g, m, d)
        if self.args.rounds and g.get('solve_in') is not None and ask and chain.chained(ask):
            replayed(g, self.regime, self.flags)
        self.tell_row(g, m, d, ask)
        self.seen.update(calls=0, unmet=0)

    def tell_row(self, g, m, d, ask):
        """The way chosen (chain.chained): the closed chains' step, or the upright's, and what chose it; the shares the
        robot's text tells its manifolds (the snapshot's told row: ischial, palmar); then where it is, its fastest
        joint, what bears it."""
        from machine.process import sprung
        from machine.stack import chain
        to = self.kept['latent']['state']['TO']['MANIFOLD'] if self.kept is not None else {}
        print('       way %s: %s told ischial %.2f palmar %.2f lean %.2f' % (
            _called(chain.chained(ask)), _way(g, ask), float(to.get('ischial', math.nan)), float(to.get('palmar', math.nan)),
            float(g.get('lean', 0.0))), flush=True)
        v = np.abs(d.qvel[6:]) * 180.0 / math.pi
        j, bodies = int(np.argmax(v)), {}
        for c in g.get('s', {}).get('contacts', ()):
            nm = _named(m, int(c.get('body', -1)))
            bodies[nm] = bodies.get(nm, 0.0) + float(blas.norm(c['f']))
        top = ' '.join('%s:%.0f' % kv for kv in sorted(bodies.items(), key=lambda kv: -kv[1])[:3])
        print('%6.2f %-24s pel %+.2f %+.2f %+.2f fast %-14s %4.0f | %-40s | scale %.2f | passes %d unmet %d' % (
            g['t'], str(sprung.doing(g))[:24], d.qpos[0], d.qpos[1], d.qpos[2], m.joint(m.dof_jntid[6 + j]).name,
            v[j], top, float(g.get('got', {}).get('scale', math.nan)), self.seen['calls'], self.seen['unmet']), flush=True)


def main(argv=None):
    from tools.cores import step as glue
    from tools.sim import chain_bounded
    p = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    p.add_argument('name', help='a bench row (tools/sim/scenarios.py)')
    p.add_argument('--variant', default='twin', choices=sorted(chain_bounded.VARIANTS))
    p.add_argument('--wobble', type=float, default=0.0, help='the start laid turned, mrad')
    p.add_argument('--since', type=float, default=0.0, help='s')
    p.add_argument('--until', type=float, default=math.inf, help='s')
    p.add_argument('--every', type=float, default=0.25, help='s between lines')
    p.add_argument('--rounds', action='store_true', help="each line's closed-chain pass replayed, its asks let go in turn")
    p.add_argument('--kin', action='store_true', help="the robot's kinematics through its introspection's snapshot (`kinematics`)")
    p.add_argument('--set', action='append', default=[], help="PATH:START:END=VALUE, a literal of the robot's texts (scenarios' --set)")
    args = p.parse_args(argv)
    told = _Told(args, glue.regime(), chain_bounded.VARIANTS[args.variant])
    from machine.texts import tune
    given = tune.given(dict(tune.setting(v) for v in args.set)) if args.set else None
    from tools.sim import scenarios
    real = scenarios.ran

    def ran(name, wobble=0.0, laid=None, texts=None):
        def traced(s):
            if laid is not None:
                laid(s)
            told.trace_pass(s)
        return real(name, wobble=wobble, laid=traced, texts=texts if texts is not None else given)
    scenarios.ran = ran
    r = chain_bounded.ran(args.name, args.variant, 1e-3 * args.wobble)
    print(chain_bounded.line(args.name, args.variant, args.wobble, r), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
