"""The robot's step in closed chains: its tasks and contact forces solved as one QP, within friction.

No sole standing and none asked to land - the robot's legs let go of the floor onto a bed, a seat's edge, the
floor under its knees and hands -, its inverted pendulum is gone: the physics is a parallel chain with
contacts that stick, slide or lift (closed_chain_qp.lisp). The upright step (`machine.stack.wrench`)
holds every bearing point still at W_STILL and plans its push; on a yielding support both are asks it
cannot meet (lying back on a bed the robot spasmed at the foam's 1.9 Hz and rolled 19 deg). This step asks no
balance of what bears the robot. The step's QP (`chain_qp`) takes the robot's driven joints' accelerations and the
contacts' forces as one unknown, every other quantity affine in them through its dynamics: level 1
answers its pelvis's and trunk's turns, a sole's swing and the twist told it with the anchors
held still and the forces least, under the laws no answer may break - a contact presses alone and never sinks
into its support faster than its give says, friction within its pyramid, the robot's torques within their
clamps -; level 2 lays its posture in level 1's damped null space, its arm columns projected off the
robot's held hands; its torques are those forces' - a plan that welded the contacts and a Gauss-Seidel
that re-solved them apart squeezed its fists 570 N into each other and starved them. wbc_chain.c is it
in C, bit for bit; `motion.control` picks it by the robot's release alone (`chained`), never by a text's name,
and hands it the robot's standing soles as contacts (`bearing`).
"""
import collections
import functools
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.stack import chain_qp
from machine.stack.rounds import LEGS
from machine.stack.shrunk import box, overloaded, paired, paired_limit, paired_shrunk
from machine.stack.wbc import G, HELD_K, LIMIT_S, POSTURE_KD, STOP_RAD, SWING_KD, turn_error

#: The regime as its text says it (`closed-chain-regime`): level 2's damping m and level 1's on x, a contact's
#: softness m/s^2 a N, a sticking contact's slip bled 1/s, the robot's sled's friction and an anchor's, a
#: patch held from N; a held contact's stick rows' weight, the shear and the normals regularised toward none
#: (rad/s^2 a N); the tasks' weights - a turn, a swing, its posture -; its own gains, a turn's and the
#: posture's (kp, kd): lying down is slow, the gait's asked tens of rad/s^2; a twist's weight and gain.
Regime = collections.namedtuple('Regime', 'lam task soft bleed mu anchor hold stick reg nreg turn swing posture tkp tkd pkp '
                                          'pkd twist vkd slide pin tilt')
TANGENT_POLE, FOAM_FLOOR_M = 0.9, 0.02


def chained(ask):
    """1 where the step is the robot's own: a leg let go, no sole standing, or borne reclined (`modal.given`), and no
    sole asked to land unless it lies on no sole (`motion.control`): lying on its side, its leg
    swung over the bed's edge, the upright step took it, shrank its torques to 0.01-0.09 of its ask and
    whipped the robot's elbow 731 deg/s; this step swings it. A sole standing keeps a swing the upright step's: taken
    here, the robot's rise off the chair never stood; and lying is something bearing it now (`propped`,
    `somatic.asked`), not its support's latch: tipping onto the floor's mattress it was reclined in the
    air with both soles asked to land, and taken here for 3 passes it landed beside it. Borne so, upright or reclined:
    sat on a seat with no sole standing and its soles asked to swing to the floor, the upright step took the robot's
    rise and its scoot never slid (its hands at 0.98 of their friction, its thighs at 1.00)."""
    reclined, standing = ask.get('reclined', 0.0) > 0.5, any(ask['stance'])
    lying = reclined and bool(ask.get('propped', True))
    borne = lying or bool(ask.get('propped', False))
    # risen onto the robot's soles its chains keep it till its capture point is in over them (`outside`, the
    # rise's gate)
    return int((not ask.get('swing') or (borne and not standing))
               and (any(ask.get('let_go', ())) or not standing or reclined or ask.get('outside', 0.0) > 0.0))


@functools.lru_cache(maxsize=None)
def rise():
    """(the robot's rise's centre of mass task's weight, its comparators' engage share of its weight): the
    kernel's `com-weight` (`closed-chain-regime`) and `schmitt-high-engage-fz`
    (`configure-contact-comparators`)."""
    from machine.law import supervisor
    from machine.texts import kernel
    return (float(kernel.read()['closed-chain-regime']['com-weight']),
            float(supervisor.insert()['contact-comparators']['schmitt-high-engage-fz']))


def outside(s, ask, loads, om, weight, told):
    """1.0 while the robot's rise's gate holds it in its closed chains (`chained`): a sole
    standing (`ask['stance']`), something else bearing it (`ask['propped']`) and its text
    telling its soles more of it than all else together (`told`: its rise onto them -
    sat on a bed's edge its soles are told a quarter and its upright step holds it on
    its seat: gated where they were told more than they bore, the robot's leg onto the bed fell), the robot's
    capture point xi = c + c'/omega not yet its barrier's margin in of its standing soles'
    hull (`barrier`), or those soles bearing less than its comparators' engage share of the robot's
    `weight`; else 0.0 - lying, no sole standing, sitting, or over its soles as they bear the
    robot."""
    from machine.law import barrier
    from machine.senses import observer
    from machine.texts import ortho
    stance, said = ask['stance'], observer.said(told)
    feel, soles = sum(float(loads[k]) for k in range(2) if stance[k]), float(said[ortho.MANIFOLDS.index('plantar')])
    if not (any(stance) and ask.get('propped', False)) or soles <= float(said.sum()) - soles:
        return 0.0
    ring = barrier.hull(np.concatenate([np.asarray(s['feet'][k]['pts'], float) for k in range(2) if stance[k]])[:, [0, 2]])
    if len(ring) < 3:
        return 1.0
    edge = np.roll(ring, -1, axis=0) - ring
    n = np.stack([edge[:, 1], -edge[:, 0]], axis=1) / np.linalg.norm(edge, axis=1)[:, None]
    n *= np.sign(blas.einsum('ij,ij->i', n, ring - ring.mean(axis=0)))[:, None]
    com, vcom = np.asarray(s['com'], float), np.asarray(s['vcom'], float)
    xi = com[[0, 2]] + vcom[[0, 2]] / om
    short = (blas.einsum('ij,ij->i', n, ring) - blas.mm(n, xi) - barrier.MARGIN_M < 0.0).any()
    return float(bool(short) or feel < rise()[1] * weight)


def leaned(maps, Q, S, ask, mass, nd):
    """`maps` with the robot's rise's centre of mass task at its weight (`ask['lean']`: `com-weight` where the
    robot's rise's gate holds it, `outside`): three rows on the contacts' forces alone - all that bears
    the robot outside, m c'' = sum f + m g -, (lean / m) sum Q^T S zeta = lean (a* - g), a* its text's
    lean as the upright step is asked it (`ask['com_acc']`, world, y up); wbc_chain_qp.c's in its order."""
    w = float(ask.get('lean', 0.0))
    if w <= 0.0 or not len(Q):
        return maps
    ts = np.zeros((3, S.shape[1]))
    for i in range(len(Q)):
        ts += blas.mm(np.ascontiguousarray(Q[i].T), S[3 * i:3 * i + 3])
    a = np.asarray(ask['com_acc'], float) - np.array([0.0, -G, 0.0])
    return maps._replace(Rx=np.vstack([maps.Rx, np.zeros((3, nd))]), Rz=np.vstack([maps.Rz, (w / mass) * ts]),
                         rr=np.concatenate([maps.rr, w * a]))


def bearing(s, loads, stance, chained, shed=(0.0, 0.0), legs=()):
    """The robot's contacts with each standing sole one more patch where the step is its own
    (`chained`): its load up (felt) as far as the robot's text keeps its leg (`shed`, the release
    `emancipation` asks of each), its Jacobian's translation, a body below 0 - an anchor within its friction's
    pyramid, never planned as a push. Felt whole, the leg the robot's text lifted took 82 -> 112 N as the
    other sole unloaded to 22, that one lost its stance, and the robot fell off the bed's end at 10.35 s. The
    robot's legs' touch on what it sits on (`legs`, their bodies, given while it sits and the
    robot's hands are told to bear - `motion`) is the chains' sled alone: the upright step bears it on
    the kernel's cone, its soles, its hands and its seat; with its thighs'
    points in it its seated balance never asked for the robot's hands and the scoot began on none."""
    contacts = s.get('contacts', ())
    if not chained and not contacts:
        return []
    soles = [{'p': f['sole'], 'f': np.array([0.0, float(loads[k]) * (1.0 - float(shed[k])), 0.0]),
              'n': np.array([0.0, 1.0, 0.0]), 'J': np.ascontiguousarray(f['J6'][3:6]),
              'dJv': np.asarray(f['dJv'][3:6], float), 'patch': 0, 'side': k, 'body': -1 - k}
             for k, f in enumerate(s['feet']) if chained and stance[k]]
    return [c for c in contacts if chained or int(c.get('body', -1)) not in legs] + soles


def regime(said):
    """The `Regime` of the kernel's `closed-chain-regime` as evaluated."""
    return Regime(float(said['dls-damping-m']), float(said['task-damping']), float(said['contact-softness-m-s2-per-n']),
                  float(said['stick-bleed-per-s']), float(said['friction-mu']), float(said['anchor-mu']), float(said['hold-n']),
                  float(said['stick-weight']), float(said['force-reg']), float(said['normal-reg']), float(said['turn-weight']),
                  float(said['swing-weight']),
                  float(said['posture-weight']), float(said['turn-kp']), float(said['turn-kd']), float(said['posture-kp']),
                  float(said['posture-kd']), float(said['twist-weight']), float(said['twist-kd']), float(said['slide-m-s']),
                  float(said['pin-weight']), float(said['slide-tilt']))


def frame(f0, f1, f2):
    """A contact's frame (3, 3), rows: its normal - the way (f0, f1, f2) of what bears it, up where none -, two tangents."""
    norm = math.sqrt(f0 * f0 + f1 * f1 + f2 * f2)
    n0, n1, n2 = (f0 / norm, f1 / norm, f2 / norm) if norm > 0.0 else (0.0, 1.0, 0.0)
    e0, e1, e2 = (0.0, 0.0, 1.0) if abs(n0) > TANGENT_POLE else (1.0, 0.0, 0.0)
    t0, t1, t2 = n1 * e2 - n2 * e1, n2 * e0 - n0 * e2, n0 * e1 - n1 * e0
    tn = math.sqrt(t0 * t0 + t1 * t1 + t2 * t2)
    t0, t1, t2 = t0 / tn, t1 / tn, t2 / tn
    return np.array(((n0, n1, n2), (t0, t1, t2), (n1 * t2 - n2 * t1, n2 * t0 - n0 * t2, n0 * t1 - n1 * t0)))


def frames(f):
    """Each contact's `frame` of the normals of what bears it `f` (3k, `borne._normal`'s; the robot's floor's up): (k,
    3, 3). Of the felt forces instead, the robot's fists' shear tilted it 36-44 deg off the robot's seat's and the
    robot's plan held them at 7-21 N."""
    return np.array([frame(float(f[3 * i]), float(f[3 * i + 1]), float(f[3 * i + 2])) for i in range(len(f) // 3)]).reshape(-1, 3, 3)


def ways(q):
    """The robot's pelvis's left, its up and its way, world (3, 3), of its quaternion `q` (w, x, y, z): its turn's
    rows about its up and its way, without its pitch about its left; its error the turn taking its left to the asked
    left."""
    w, x, y, z = (float(v) for v in q)
    return np.array([[1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + w * z), 2.0 * (x * z - w * y)],
                     [2.0 * (x * y - w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z + w * x)],
                     [2.0 * (x * z + w * y), 2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + y * y)]])


def tasks(b, s, ask, regime):
    """(R (m, n), r (m), want (nd)): the tasks above the robot's posture, weighed - its pelvis's turn about
    its own up and way, its error the turn taking its left to the asked left (`ways`: the log map's way and up parts
    carried 0.04-0.09 rad of a 35 deg pitch mismatch, and the way part left the robot's 17 deg off the bed's line),
    the robot's trunk's whole as asked (`regime.turn`; the text's pitch is its trunk's, its pelvis's
    is its posture's to make, rolling on its ischia as a scoot leaves it: asked of the pelvis it hauled the
    robot forward 37 deg at the bed's handover), a sole asked to swing (`regime.swing`), its pelvis along its
    level way at the twist told the robot (`regime.twist`) -, and its driven joints' posture acceleration, at
    the regime's own gains."""
    n, v, act = b.n, s['v'], np.asarray(b.act, int)
    kd = float(getattr(b, 'kd_scale', 1.0))
    tkd, pkd, skd1, hkd1 = regime.tkd * kd, regime.pkd * kd, SWING_KD[1] * kd, POSTURE_KD[1] * kd
    rows, rhs = [], []
    for j, (t, turn) in enumerate(zip(s['turns'], ask.get('turns', ()))):
        have = ways(t['quat'])
        err = np.cross(have[0], ways(np.asarray(turn, float))[0]) if j == 0 else turn_error(np.asarray(turn, float), t['quat'])
        Jr, w, dJr = (np.asarray(t[k], float) for k in ('Jr', 'w', 'dJr'))
        for ax in (np.eye(3) if j else have[1:]):
            rows.append(regime.turn * (ax[0] * Jr[0] + ax[1] * Jr[1] + ax[2] * Jr[2]))
            rhs.append(regime.turn * (ax[0] * (regime.tkp * float(err[0]) - tkd * float(w[0]) - float(dJr[0]))
                                      + ax[1] * (regime.tkp * float(err[1]) - tkd * float(w[1]) - float(dJr[1]))
                                      + ax[2] * (regime.tkp * float(err[2]) - tkd * float(w[2]) - float(dJr[2]))))
    for k, (at, speed, acc, quat) in sorted(ask.get('swing', {}).items()):
        f = s['feet'][k]
        twist = blas.mm(f['J6'], v)
        err = turn_error(np.asarray(quat, float), f['quat'])
        a6 = np.concatenate([regime.tkp * err - tkd * twist[:3],
                             np.asarray(acc, float) + SWING_KD[0] * (np.asarray(at, float) - f['sole'])
                             + skd1 * (np.asarray(speed, float) - twist[3:])])
        for a in range(6):
            rows.append(regime.swing * np.asarray(f['J6'][a], float))
            rhs.append(regime.swing * (float(a6[a]) - float(f['dJv'][a])))
    vx, way = float(ask.get('twist', (0.0,))[0]), ways(s['turns'][0]['quat'])[2]
    hx, hz = float(way[0]), float(way[2])
    nh = math.sqrt(hx * hx + hz * hz)
    if vx != 0.0 and nh > 0.0:
        row = np.zeros(n)
        row[0], row[2] = hx / nh, hz / nh
        rows.append(regime.twist * row)
        rhs.append(regime.twist * (regime.vkd * (vx - (float(row[0]) * float(v[0]) + float(row[2]) * float(v[2])))))
    ap = np.asarray(ask['posture'], float)
    want = regime.pkp * (ap - s['q']) - pkd * v[act]
    # hung off a seat: hip pitch at POSTURE_KD, knee/ankle/roll passive (hang_rate)
    rate = float(ask.get('hang_rate', 0.0))
    for k, leg in enumerate(LEGS):
        hk = float(ask.get('hang', (0.0, 0.0))[k])
        jh, ch = leg[2], act[leg[2]]
        hip = POSTURE_KD[0] * (ap[jh] - s['q'][jh]) - hkd1 * v[ch]
        want[jh] = want[jh] + hk * (hip - want[jh])
        j = np.asarray(leg[3:])
        c = act[j]
        passive = -s['h'][c] / np.diag(s['M'])[c] - rate * v[c]
        want[j] = want[j] + hk * (passive - want[j])
    return (np.vstack(rows) if rows else np.zeros((0, n))), np.array(rhs, float), want


def stop_rows(b, s, nd):
    """(rows (2j, nd), bounds (2j)): the robot's driven joints' stops on its plan's accelerations as its upright QP
    bounds them (`wbc`): each met no nearer than STOP_RAD, LIMIT_S ahead at the acceleration asked."""
    k = np.asarray(b.stops, int)
    rows = np.zeros((2 * len(k), nd))
    rows[np.arange(len(k)), k], rows[len(k) + np.arange(len(k)), k] = 1.0, -1.0
    ahead = s['q'][k] + s['v'][np.asarray(b.act, int)[k]] * LIMIT_S
    return rows, np.concatenate([2.0 * (b.stop_hi - STOP_RAD - ahead) / (LIMIT_S * LIMIT_S),
                                 -2.0 * (b.stop_lo + STOP_RAD - ahead) / (LIMIT_S * LIMIT_S)])


def gives_of(b, contacts, regime, compliant, tc=None):
    """Each contact's give for the QP's stick rows and its law of no sinking (`chain_qp.level1`): None, all rigid,
    unless `compliant` - True each at the foam's `regime.soft`, 'sensed' each as the robot's skin has it, its
    support's impedance over the robot's mass (`borne.read`'s give, edge.GIVE), 'material' each as the robot's
    world has what bears it, the python twin's measure alone (`tc` {the robot's body's name: the time constant of
    what it touches}, read off the robot's world: over the foam's, squared, of `regime.soft`; MuJoCo's default
    rigid)."""
    if not compliant:
        return None
    if compliant is True:
        return np.full(len(contacts), regime.soft)
    if compliant == 'sensed':
        # as much more as what bears the robot gives than its floor, as its skin feels it
        # (`borne.read`'s give); a floor none
        return np.array([float(c.get('give', 0.0)) for c in contacts])
    from machine.world.floor import FOAM
    foam, out = float(FOAM.split('solref="')[1].split()[0]), []
    for c in contacts:
        k = int(c.get('body', 0))
        t = (tc or {}).get(b.m.body(k).name if k >= 0 else ('left', 'right')[-1 - k] + '_foot', 0.0)
        out.append(regime.soft * libm.sq(t / foam) if t > FOAM_FLOOR_M + 1e-9 else 0.0)
    return np.array(out)


def _gathered(b, s):
    """What the contacts of `s` hold together: (J (3k, n), dJ v, the forces felt (3k), each one's patch, its body)."""
    contacts, n = s.get('contacts', ()), b.n
    whole = (np.array([int(c.get('patch', 0)) for c in contacts], int), np.array([int(c.get('body', 0)) for c in contacts], int))
    if not contacts:
        return (np.zeros((0, n)), np.zeros(0), np.zeros(0)) + whole
    return (np.vstack([c['J'] for c in contacts]), np.concatenate([np.asarray(c['dJv'], float) for c in contacts]),
            np.concatenate([np.asarray(c['f'], float) for c in contacts])) + whole


def _sliding(s, ask):
    """The unit way, world and level, the robot is told to slide: forward or back by its `twist`; (0, 0, 0) told none."""
    vx, way = float(ask.get('twist', (0.0,))[0]), ways(s['turns'][0]['quat'])[2]
    hx, hz = float(way[0]), float(way[2])
    nh, sign = math.sqrt(hx * hx + hz * hz), 1.0 if vx > 0.0 else -1.0
    return (sign * (hx / nh), 0.0, sign * (hz / nh)) if vx != 0.0 and nh > 0.0 else (0.0, 0.0, 0.0)


def _carried(b, tau1, tau0, qdd, qdd0, limit, pairs):
    """(the share carried, the torques, the accelerations) of an answer `tau1` past the drives' `limit`: shrunk toward
    `tau0`, nothing asked of the joints, then toward 0. `pairs` (the pairs' limits, what `tau1` asks of them)."""
    plim, ptau1 = pairs
    ptau0 = paired(tau0, b.pairs, b.kt)
    scale = paired_shrunk(tau1, tau0, ptau1, ptau0, limit, plim)
    tau, qdd = tau0 + scale * (tau1 - tau0), qdd0 + scale * (qdd - qdd0)
    ptau, zeros = ptau0 + scale * (ptau1 - ptau0), np.zeros(len(tau0))
    s0 = (paired_shrunk(tau, zeros, ptau, zeros, limit, plim)
          if ((np.abs(tau0) > limit).any() or (np.abs(ptau0) > plim).any()) else 1.0)
    if s0 < 1.0:
        tau, qdd = s0 * tau, s0 * qdd
    return s0 * scale, tau, qdd


def step(b, s, ask, regime, stopped=False, compliant: str | bool = 'sensed'):
    """{tau, qacc, bears, cop, over, slack, held, holds, modes, borne, scale, residual, foreseen, met, al}: `ask` as
    `wrench.step` takes it, no sole standing; `borne` each contact's force (k, 3), world; `modes` each contact's
    (`chain_qp.unknowns`: 1 a static sled, 2 a kinetic one); `scale` what the robot's drives carry of the ask,
    1 where the QP met its laws; `residual` the complementarity's; `foreseen` the base's and passive joints'
    accelerations the QP counted on, `al` the contacts' in their frames (3k); `held` the rows it held, warm for the
    next pass (`b.chain_warm`); `holds` which
    contacts' normals it held (every touching one but a foot told free and those it let go last pass, `b.chain_let`:
    a held contact it would have pulled on, a let one it still lifts - `chain_qp.letting`; an anchor's tangents stick
    where its patch bears `regime.hold`). The robot's driven joints' accelerations, the
    contacts' forces and so its torques solved as one (`chain_qp`); `stopped`: its joints' stops among the laws
    (`stop_rows`); `compliant`: what it holds giving (`gives_of`). Where no answer meets the laws, the least squares
    alone and the robot's torques shrunk as the upright step's: toward nothing asked of its joints, then toward 0."""
    n, M, h, v = b.n, s['M'], s['h'], s['v']
    contacts = s.get('contacts', ())
    A, H = np.asarray(b.act, int), np.asarray(b.held, int)
    P = np.flatnonzero((np.arange(n) < 6) | b.passive)
    given, k, nd = np.concatenate([A, H]), len(contacts), len(b.act)
    held = -HELD_K * v[H]
    J, dJv, f, patch, body = _gathered(b, s)
    Mpp, Mpg = np.ascontiguousarray(M[np.ix_(P, P)]), np.ascontiguousarray(M[np.ix_(P, given)])
    Minv = blas.inv(Mpp)
    rhs0 = -h[P]
    Jp, Jg = np.ascontiguousarray(J[:, P]), np.ascontiguousarray(J[:, given])
    Jv, Q = (blas.mm(J, v) if k else np.zeros(0)), frames(np.concatenate([np.asarray(c['n'], float) for c in contacts]) if k else f)
    R, r, want = tasks(b, s, ask, regime)
    felt = [math.sqrt(f[3 * i] * f[3 * i] + f[3 * i + 1] * f[3 * i + 1] + f[3 * i + 2] * f[3 * i + 2]) for i in range(k)]
    # each contact's way: the twist's, or round what the robot sits or lies on where its text turns it (`chain_qp.spun`)
    slide = chain_qp.spun(_sliding(s, ask), abs(float(ask.get('twist', (0.0,))[0])), float(ask.get('spin', 0.0)),
                          [c['p'] for c in contacts], felt, chain_qp.sledded(patch, body))
    free = ask.get('free', (False, False))
    width, S, mu, bears, sled, mode, st = chain_qp.unknowns(patch, body, felt, Q, slide, free, regime, Jv=Jv)
    keys, let, holds, stick = chain_qp.holding(patch, body, free, b.chain_let, bears, sled, bool((slide != 0.0).any()))
    maps = chain_qp.affine(Minv, Mpg, rhs0, held, Jp, Jg, dJv, Q=Q, S=S, RP=np.ascontiguousarray(R[:, P]),
                           RG=np.ascontiguousarray(R[:, given]), r=r, M_A=np.ascontiguousarray(M[np.ix_(A, np.concatenate([P, given]))]),
                           h_A=h[A], J_A=np.ascontiguousarray(J[:, A]), nd=nd)
    maps = leaned(maps, Q, S, ask, float(M[0, 0]), nd)
    gives = gives_of(b, contacts, regime, compliant, ask.get('_tc'))
    limit, lo, hi = box(b, ask)
    H1, g1, G1, Aq, bq = chain_qp.level1(maps, S, width, mu, holds, stick, mode, st=st, gives=np.zeros(k) if gives is None else gives, Jv=Jv,
                                         f=f, Q=Q, regime=regime, bounds=(lo, hi), stops=stop_rows(b, s, nd) if stopped else None, mass=float(M[0, 0]),
                                         spun=float(ask.get('spin', 0.0)) != 0.0)
    hands = chain_qp.handed(patch, holds, bears)
    u, b.chain_warm, met = chain_qp.solved(H1, g1, G1, Aq, bq, maps, S, Jg=Jg, hands=hands, want=want, regime=regime, warm=b.chain_warm)
    x, foreseen, z, tau1, residual, al = chain_qp.answer(u, maps, S, Q, nd)
    b.chain_let = chain_qp.letting(keys, holds, let, b.chain_warm[0], chain_qp.zrows(holds, width, mode), al)
    qdd = np.zeros(n)
    qdd[given], qdd[P] = np.concatenate([x, held]), foreseen
    plim, ptau1 = paired_limit(limit, b.pairs, b.kt), paired(tau1, b.pairs, b.kt)
    scale, tau = 1.0, tau1
    if not met and ((np.abs(tau1) > limit).any() or (np.abs(ptau1) > plim).any()):
        zeta, qdd0 = u[nd:], np.zeros(n)
        qdd0[given], qdd0[P] = np.concatenate([np.zeros(nd), held]), maps.p0 + blas.mm(maps.Pz, zeta)
        scale, tau, qdd = _carried(b, tau1, maps.t0 + blas.mm(maps.Tz, zeta), qdd, qdd0, limit, (plim, ptau1))
    over, b.load = overloaded(tau1, ptau1, b.clamp, b.pairs, b.kt)
    return {'tau': np.clip(tau, lo, hi), 'qacc': qdd, 'bears': [0.0, 0.0], 'cop': [], 'over': over, 'slack': [],
            'held': b.chain_warm, 'holds': holds, 'modes': mode, 'borne': z.reshape(-1, 3), 'scale': scale,
            'residual': residual, 'foreseen': foreseen, 'met': met, 'al': al}
