"""The robot's whole body's step: one weighted least squares within its soles' and contacts' bounds.

    out = wrench.step(body, s, ask)         # `wbc.step`'s ask in, its {tau, qacc, bears, ..} out

Twenty-one unknowns: six a sole - its wrench where it stands, its acceleration where not - and the robot's
upper body's nine accelerations; three a contact (`machine.senses.borne`): the force on a segment that bears
it, its point held still, kinetic friction where it is felt sliding as its text allows (`ask['slide']`), under
`ask['fz_cap']` and a slider's `ask['slid_cap']`; one surface's segments a patch, split as felt. Every joint
follows: a leg through its sole, the pelvis by the six base rows. One weighted least squares - the robot's
centre of mass, the turns, a swing, the posture, its standing knees, its height, its angular momentum, a fist
pulled to a point of the room where `ask['hands']` names the hand -
within each sole's push, pyramid and centre of pressure, each contact's push and friction and the robot's
height's band, by the stack's dual active set (`within`); striding, what the floor cannot give goes to the
robot's inertia (`rounds.taken`). A drive the ask takes past its clamp shrinks the ask (`shrunk`). wbc_step.c is
it in C bit for bit; the board's wbc_wrench.c still shrinks the ask as one (docs/findings/wrench.md).
"""
import functools
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.texts import kernel
from machine.stack.pressed import W_STILL, patches
from machine.stack.rounds import DRIVEN, KNEES, LEGS, MOMENT, NU, ROOM, UPPER
from machine.stack.shrunk import SHRINK_PICK, box, overloaded, paired, paired_limit
from machine.stack.within import W_KEEP, stage1_turn1, trunk_step, within, within_com
from machine.stack.wbc import (CONTACT_K, HAND_KD, HEIGHT_BAND, HELD_K, LOOP, MOMENTUM_K, MU, POSTURE_KD, SWING_KD,
                               TURN_KD, G, turn_error)


#: A leg's solve's damping (`[gait.loop]`): at 1e-3 a swung leg straight at the knee was asked 17 000 rad/s^2, at 0.05
#: the robot left the floor 8 mm where 20; a standing leg's floor the kernel's (`solve-dynamically-consistent-nullspace`).
DAMP = LOOP['damp']
STANCE_DAMP = float(kernel.node('solve-dynamically-consistent-nullspace', 'nullspace')['svd-damping-floor'])
#: The rows' weights (`[gait.loop]`). The robot's centre of mass along the floor, m/s^2, all but exact - sat
#: (`ask['sat']`) as the robot's turns', its balance its trunk's and hips' (`xform-balance-biped-to-seated`):
#: the turns and a swinging sole, rad/s^2 and m/s^2; the robot's standing knees' posture, rad/s^2; the posture,
#: its height, its angular momentum (N m), a swinging knee's fold, a buffer; a wrench's parts in shares of its
#: weight, a sole's acceleration left alone, a pinned part.
W_COM, W_TURN, W_SWING, W_KNEE, W_POSTURE, W_HEIGHT, W_MOMENT = (
    LOOP[k] for k in ('w_com', 'w_turn', 'w_swing', 'w_knee', 'w_posture', 'w_height', 'w_moment'))
W_FOLD, W_STOP, W_PART, W_AIR, W_PIN = (LOOP[k] for k in ('w_fold', 'w_stop', 'w_part', 'w_air', 'w_pin'))
#: A fist pulled to a point (`ask['hands']`), m/s^2: above the posture, under the turns and the balance.
W_HAND = LOOP['w_hand']
#: The robot's rows' groups in the order they are laid: what `got['rows_free']` tells each one's weighted
#: residual by. The hands' rows laid last, past the spare: every group before them keeps the rows' places, and
#: no hand's row is laid where no hand is asked.
GROUPS = ('com', 'height', 'turns', 'posture', 'swing', 'knee', 'fold', 'stop', 'momentum', 'spare', 'hands')


_EYE3, _EYE6, _EYE_NU, _UP = np.eye(3), np.eye(6), np.eye(NU), np.array([0.0, 1.0, 0.0])
#: A hung leg's chain below its knee (`ask['hang']`), a leg's joints in `rounds.LEGS`' order: the kernel's hang's
#: tibiofemoral, talocrural and calcaneus (`modulate-unloaded-limb-jet`).
PASSIVE = np.array([0.0, 0.0, 0.0, 1.0, 1.0, 1.0])
_UPPER_IDX = 12 + np.arange(len(UPPER))
_UPPER_ROWS = _EYE_NU[12:NU]
#: The robot's arms' rows `ask['hold']` times the posture's, else the step pitched its trunk by them:
#: shoulders 130 deg at 939 deg/s sitting, 255 at 1 633 lying back; hands' jerk 15-21 000 m/s^3 seated, 1
#: 400-1 800 walking. Not kept: all upper drives at W_TURN (4 800-6 700, 900; pelvis rolled 3 deg, a woman's
#: 5; walk 2.75 off, 2.55); the arms alone (a crouch's spine folded, fell).
ARMED = np.array([float(DRIVEN[i].endswith(('shoulder', 'elbow'))) for i in UPPER])
#: The upper drives held where the law asks them, their rows a contact's point's weight (W_STILL): the shoulders'
#: rolls. At the posture's the step flung both arms out at their drives' clamp, 50.6 N m, to lift the robot's centre of
#: mass as it threw itself down off a chair: 2 to 96 deg in 0.1 s, and its soles never left the seat.
STILLED = np.array([float(DRIVEN[i].endswith('shoulder_roll')) for i in UPPER])
#: Each upper drive's side, the robot's left 0 and its right 1, -1 neither: an arm whose hand bears is held
#: by its contact, as a pressing contact's point is, not by its rows - held by both, the first hand down drove the
#: robot's trunk round 8 cm at the other's and lifted it 5 cm off the seat.
SIDES = np.array([int(DRIVEN[i].startswith('right_')) - int(not DRIVEN[i].startswith(('left_', 'right_')))
                  for i in UPPER])


def _loose(contacts):
    """ARMED but where a hand bears (`contacts`' `carpal`, `side`): held by its contact."""
    return ARMED * (1.0 - np.isin(SIDES, [int(c['side']) for c in filter(lambda c: c.get('carpal'), contacts)]))


def _uppers(ask, contacts):
    """The upper drives' rows' weights: the posture's, the arms' `ask['hold']` times it, W_STILL those STILLED."""
    held = W_POSTURE * (1.0 + (ask.get('hold', 1.0) - 1.0) * (_loose(contacts) * (1.0 - _reaching(ask))))
    return held + (W_STILL - held) * STILLED


def _reaching(ask):
    """ARMED where `ask['hands']` pulls the side's fist: the posture's damping kept, not its spring - sprung, the
    posture's rows' residual on test_wbc's reach was 334 (rad/s^2)^2, the arm pulled back to rest; let go, 9."""
    return ARMED * np.isin(SIDES, [int(side) for side in ask.get('hands', {})])


def _inv(A, damp2):
    """A's damped inverse, `damp2` lambda^2."""
    return blas.solve(blas.mm(A.T, A) + damp2 * _EYE6, A.T)


def _leg_free(k, leg, cols, f, twist, told, laid):
    """The `k`-th leg swinging free, or hung where it is let go: its joints `cols` asked as the posture has them. `told`
    (the robot's M, h, v and sensing, the ask, its posture's, its swings, its legs let go, its soles' settling), `laid`
    `_maps`' parts, written."""
    (M, h, v, s, ask, want, _swing, let_go, _settle, _damp2), (_T, E, t0, a6, asked) = told, laid
    hung = float(bool(let_go[k]))
    kp, kd, freed = ask.get('open', (0.0, 0.0, np.zeros(2)))
    opened = freed[k] * (kp * (np.asarray(ask['posture'])[leg] - s['q'][leg]) - kd * v[cols]) / np.diag(M)[cols]
    opened = opened + (1.0 - freed[k]) * want[leg]
    passive = -h[cols] / np.diag(M)[cols] - float(ask.get('hang_rate', 0.0)) * v[cols]
    opened = opened + (float(ask.get('hang', (0.0, 0.0))[k]) * PASSIVE) * (passive - opened)
    t0[cols] = want[leg] * (1.0 - hung)
    E[cols, 6 * k:6 * k + 6] = hung * _EYE6
    a6[6 * k:6 * k + 6] = hung * opened
    asked[k] = hung


def _leg_stance(k, _leg, cols, f, twist, told, laid):
    """The `k`-th leg standing: its sole still, or going as it settles (`_leg_free`'s `told` and `laid`)."""
    settle, damp2 = told[-2], told[-1]
    T, _E, t0, _a6, _asked = laid
    inv = _inv(f['J6'][:, cols], damp2)
    T[cols] = blas.mm(-inv, f['J6'][:, :6])
    t0[cols] = blas.mm(inv, settle[k] - f['dJv'] - CONTACT_K * twist)


def _leg_swing(k, _leg, cols, f, twist, told, laid):
    """The `k`-th leg swinging to where its sole is asked (`_leg_free`'s `told` and `laid`)."""
    (swing, kd), (T, E, t0, a6, asked) = told[6], laid
    inv = _inv(f['J6'][:, cols], DAMP * DAMP)
    T[cols] = blas.mm(-inv, f['J6'][:, :6])
    at, speed, acc, quat = swing[k]
    a6[6 * k:6 * k + 3] = TURN_KD[0] * turn_error(quat, f['quat']) - (TURN_KD[1] * kd) * twist[:3]
    a6[6 * k + 3:6 * k + 6] = (np.asarray(acc) + SWING_KD[0] * (np.asarray(at) - f['sole'])
                               + (SWING_KD[1] * kd) * (np.asarray(speed) - twist[3:]))
    asked[k] = 1.0
    t0[cols] = blas.mm(-inv, f['dJv'])
    E[cols, 6 * k:6 * k + 6] = inv


_LEG_MODES = (_leg_free, _leg_swing, _leg_stance)


def _passive_from_free(b, n):
    return np.array([i >= 6 and i in b.free for i in range(n)])


def _passive_own(b, _n):
    return b.passive


_PASSIVE_PICK = (_passive_own, _passive_from_free)


def _col_weight(w):
    return w[:, None]


def _flat_weight(w):
    return w


_WEIGHT_SHAPE = (_flat_weight, _col_weight)


def _wrench_bleed_kdot(s, _kdot):
    return -MOMENTUM_K * s['k']


def _wrench_given_kdot(_s, kdot):
    return np.asarray(kdot)


_KDOT_PICK = (_wrench_given_kdot, _wrench_bleed_kdot)


def _no_kinetic(*_args):
    return None


def _build_kinetic(full, M, swung, spare, keep):
    return blas.mm(blas.mm(full.T, M), full) + np.diag(libm.sq(W_SWING * swung + spare) + keep * keep)


_KINETIC_PICK = (_no_kinetic, _build_kinetic)


def _no_net(*_args):
    return None


def _build_net(about, sumf):
    return np.vstack([about[:, :12], sumf[:, :12]])


_NET_PICK = (_no_net, _build_net)


def _wrench_cop_none(_ml, _fy):
    return None


def _cop_of(ml, fy):
    return np.array([ml[2], -ml[0]]) / fy


_COP_PICK = (_wrench_cop_none, _cop_of)


def _maps(b, s, ask, want, damp2=DAMP * DAMP):
    """(T, E, t0, a6, asked): qdd = T base + E u + t0; each swinging sole's asked acceleration and
    whether asked. A standing sole is still, or goes as `ask['settle']` has it (its turn and its
    middle's acceleration, world)."""
    n, M, h, v, act = b.n, s['M'], s['h'], s['v'], b.act
    T, E, t0 = np.zeros((n, 6)), np.zeros((n, NU)), np.zeros(n)
    T[:6] = _EYE6
    t0[b.held] = -HELD_K * v[b.held]
    E[act[UPPER], _UPPER_IDX] = 1.0
    kd = float(getattr(b, 'kd_scale', 1.0))
    a6, asked, swing, let_go = np.zeros(NU), np.zeros(2), ask.get('swing', {}), ask.get('let_go', (False, False))
    told = (M, h, v, s, ask, want, (swing, kd), let_go, ask.get('settle', np.zeros((2, 6))), damp2)
    for k, leg in enumerate(LEGS):
        f, cols = s['feet'][k], act[leg]
        twist = blas.mm(f['J6'], v)
        mode = 2 * int(bool(ask['stance'][k])) + int((not ask['stance'][k]) and (k in swing))
        _LEG_MODES[mode](k, leg, cols, f, twist, told, (T, E, t0, a6, asked))
    # the joints no drive holds by their own rows of the robot's dynamics
    passive = _PASSIVE_PICK[getattr(b, 'passive', None) is None](b, n)
    active = ~passive
    m_pp = M[np.ix_(passive, passive)]
    pull = -blas.solve(m_pp, M[np.ix_(passive, active)])
    T[passive], E[passive] = blas.mm(pull, T[active]), blas.mm(pull, E[active])
    t0[passive] = blas.mm(pull, t0[active]) - blas.solve(m_pp, h[passive])
    return T, E, t0, a6, asked


def _residual(R0, rhs, first, grouped):
    """Each of GROUPS' summed squared weighted residual at the first, floor-unbounded answer `first`: a row's its own
    dot, summed in row order (wbc_step.c's, `wbc_dot`)."""
    res = np.array([blas.mm(row, first) for row in R0]) - np.concatenate(rhs)
    return np.bincount(np.asarray(grouped, int), res * res, minlength=len(GROUPS))


class _Rows:
    """A step's least squares as laid: its rows weighed, what they ask, what they ask with nothing asked, their groups."""

    def __init__(self):
        self.rows, self.rhs, self.rhs0, self.grouped = [], [], [], []

    def lay(self, R, c, weight, c0=None, group=0):
        """A row = `c`, weighed; `c0` what it is with nothing asked, every acceleration 0."""
        c, w = np.atleast_1d(c), np.asarray(weight, float)
        self.rows.append(_WEIGHT_SHAPE[bool(w.ndim)](w) * np.atleast_2d(R))
        self.rhs.append(w * c)
        self.rhs0.append(w * np.broadcast_to(np.asarray((c0, 0.0)[c0 is None], float), c.shape))
        self.grouped.extend([group] * len(self.rhs[-1]))


def _based(b, s, maps, stance, nu):
    """(full, full0): every acceleration = full u + full0 of the unknowns `u` (`nu`), the base's eliminated from `maps`
    (T, E, t0) by its rows of the robot's dynamics, A base = Gm u - M_b E u - d."""
    (T, E, t0), M, h, feet = maps, s['M'], s['h'], s['feet']
    Gm = np.zeros((6, nu))
    Gm[:, :6] = feet[0]['J6'][:, :6].T * stance[0]
    Gm[:, 6:12] = feet[1]['J6'][:, :6].T * stance[1]
    for i, c in enumerate(s.get('contacts', ())):
        Gm[:, NU + 3 * i:NU + 3 * i + 3] = c['J'][:, :6].T
    Ai = blas.inv(blas.mm(M[:6], T) + 1e-9 * _EYE6)
    P, p0 = blas.mm(Ai, Gm - blas.mm(M[:6], E)), blas.mm(-Ai, blas.mm(M[:6], t0) + h[:6])
    return blas.mm(T, P) + E, blas.mm(T, p0) + t0


def _crossing(r):
    """The matrix of r x ."""
    return np.array([[0.0, -r[2], r[1]], [r[2], 0.0, -r[0]], [-r[1], r[0], 0.0]])


def _forces(s, stance, nu):
    """((3, nu), (3, nu)): the force and the moment about the robot's centre of mass the unknowns bring, its standing
    soles' and its contacts'."""
    sumf, about = np.zeros((3, nu)), np.zeros((3, nu))
    for k, f in enumerate(s['feet']):
        r, sk = f['sole'] - s['com'], stance[k]
        sumf[:, 6 * k + 3:6 * k + 6] = sk * _EYE3
        about[:, 6 * k:6 * k + 3] = sk * _EYE3
        about[:, 6 * k + 3:6 * k + 6] = sk * _crossing(r)
    for i, c in enumerate(s.get('contacts', ())):
        r, at = c['p'] - s['com'], slice(NU + 3 * i, NU + 3 * i + 3)
        sumf[:, at] = _EYE3
        about[:, at] = _crossing(r)
    return sumf, about


def _kneed(knees, ask, lay, maps, stance, want, weight, *, kd=1.0):
    """The row of the standing `knees`, asked `want` at `weight`, laid by `lay`."""
    full, full0 = maps
    left = -float(blas.mm(stance, full0[knees]))
    # the knees' rows damped against the posture's rate - its told rate, its told acceleration fed through the
    # damper (`posed`) -: against still, a push's knees were held at 0.2 of their clamp and the robot's height at
    # its band's floor
    knee_rate = np.asarray(ask.get('knee_rate', (0.0, 0.0)), float)
    lay(blas.mm(stance, full[knees]), float(blas.mm(stance, want + (POSTURE_KD[1] * kd) * knee_rate)) + left, weight, left, group=5)


def _parts(mass, nu):
    """Each unknown as a share of the robot's weight, a sole's moment of what its room's half length takes of it."""
    part, inv_mg, inv_mgr = np.zeros(nu), 1.0 / (mass * G), 1.0 / (mass * G * ROOM[0])
    part[:12], part[NU:] = (inv_mgr, inv_mgr, inv_mgr, inv_mg, inv_mg, inv_mg) * 2, inv_mg
    return part


def _folded(b, s, ask, lay, full, full0):
    """The rows of the knees told to fold, and of the joints near their stops, laid by `lay`."""
    v, act, skd1 = s['v'], b.act, SWING_KD[1] * float(getattr(b, 'kd_scale', 1.0))
    knees = act[KNEES]
    for k, (knee, rate, acc) in sorted(ask.get('fold', {}).items()):
        j = knees[k]
        lay(full[j], acc + SWING_KD[0] * (knee - s['q'][KNEES[k]]) + skd1 * (rate - v[j]) - full0[j], W_FOLD,
            -full0[j], group=6)
    stops, (width, stiff, damp, reach) = b.buffers
    for i, stop, side in stops:
        j, depth = act[i], side * (stop - s['q'][i]) + width
        lay(full[j], stiff * side * max(depth, 0.0) - damp * v[j] - full0[j],
            W_STOP * np.clip((depth + reach * max(-side * v[j], 0.0)) / width, 0.0, 1.0), -full0[j], group=7)


def _handed(s, ask, lay, full, full0, kd=1.0):
    """The rows of the hands pulled to a point, laid by `lay`."""
    hkd1 = HAND_KD[1] * kd
    for side, (point, speed, acc) in sorted(ask.get('hands', {}).items()):
        f = s['hands'][side]
        left = -f['dJv'] - blas.mm(f['J'], full0)
        pull = HAND_KD[0] * (np.asarray(point, float) - f['p']) + hkd1 * (np.asarray(speed, float) - f['v'])
        lay(blas.mm(f['J'], full), pull + np.asarray(acc, float) + left, W_HAND, left, group=10)


def _torques(b, s, stance, maps, u, alpha=1.0, qdd=None):
    """(the drives' torques, every acceleration) at the unknowns `u`, the accelerations `maps` (full, full0) `alpha` of
    what nothing asked leaves."""
    (full, full0), M, h, act = maps, s['M'], s['h'], b.act
    qdd = (qdd, blas.mm(full, u) + (alpha * full0, full0)[bool(alpha == 1.0)])[qdd is None]
    tau = (blas.mm(M, qdd) + (alpha * h, h)[bool(alpha == 1.0)])[act]
    for i, c in enumerate(s.get('contacts', ())):
        tau = tau - blas.mm(c['J'][:, act].T, u[NU + 3 * i:NU + 3 * i + 3])
    for k, f in enumerate(s['feet']):
        tau = tau - blas.mm(f['J6'][:, act].T, stance[k] * u[6 * k:6 * k + 6])
    return tau, qdd


def _borne(feet, stance, ask, u):
    """([what each sole bears, N], [each standing sole's centre of pressure])."""
    bears, cop = [0.0, 0.0], []
    for k in range(len(feet)):
        bears[k] = float((stance[k] * u[6 * k:6 * k + 6])[4])
    for k in filter(lambda k: ask['stance'][k], range(len(feet))):
        f, wk = feet[k], stance[k] * u[6 * k:6 * k + 6]
        cop.append(_COP_PICK[bool(wk[4] > 1e-6)](blas.mm(f['R'].T, wk[:3]), wk[4]))
    return bears, cop


def _null_full(b, s, ask, want, stance, nu, k3):
    """Linear map `full_2` (`n x nu`) with `STANCE_DAMP` on standing legs for Stage 2's CoM-null increment."""
    T2, e2, t0_2, _a6, _asked = _maps(b, s, ask, want, STANCE_DAMP * STANCE_DAMP)
    return _based(b, s, (T2, np.hstack([e2, np.zeros((b.n, k3))]), t0_2), stance, nu)[0]


def _step_finish(b, s, ask, solve, maps, state):
    """Solve primary CWC balance, shrink overloads, run CoM-null trunk turn, and package step outputs."""
    (full, full0), (H0, R0, laid, sumf, mass, stance, feet, felt, still, geo, stride, turns, turned, sat, grounded, kd, want) = maps, state
    held_sr = [(S, r) for S, r, _r0 in still]
    torques = functools.partial(_torques, b, s, stance, (full, full0))
    null_map = functools.partial(_null_full, b, s, ask, want, stance, geo[0], geo[1])
    g1 = blas.mm(R0.T, np.concatenate(laid.rhs))
    a1 = float(ask['com_acc'][1])
    u1, first = solve(H0, g1, held_sr, felt, a1 - HEIGHT_BAND, a1 + HEIGHT_BAND, geo, stride=stride)
    limit, lo, hi = box(b, ask)
    tau1, qdd1 = torques(u1)
    plim, ptau1 = paired_limit(limit, b.pairs, b.kt), paired(tau1, b.pairs, b.kt)
    needs_shrink = bool((np.abs(tau1) > limit).any() or (np.abs(ptau1) > plim).any())
    scale, s0, u1_s, carried, qdd = SHRINK_PICK[needs_shrink](
        u1, tau1, qdd1, (b, solve, H0, R0, laid.rhs0, still, felt, geo, stride, torques), (limit, plim, ptau1))
    (u, carried, qdd), tau, ptau = trunk_step(
        s, turns, (full, full0), stage1=(H0, g1, u1, u1_s, s0, sumf, mass, held_sr, felt, geo, stride),
        out1=(tau1, ptau1, carried, qdd, qdd1),
        run=(getattr(solve, 'com', within_com), torques, b, kd, (W_TURN * turned, (1.0 - sat) * grounded), null_map))
    bears, cop = _borne(feet, stance, ask, u)
    over, b.load = overloaded(tau, ptau, b.clamp, b.pairs, b.kt)
    return {'tau': np.clip(carried, lo, hi), 'qacc': qdd, 'bears': bears, 'cop': cop, 'over': over,
            'slack': [], 'held': (), 'borne': u[NU:].reshape(-1, 3), 'scale': scale,
            'soles_free': first[:12].reshape(2, 6), 'soles': u[:12].reshape(2, 6), 'rows_free': _residual(R0, laid.rhs, first, laid.grouped)}


def step(b, s, ask, solve=None):
    """{tau, qacc, bears, cop, over, slack, held, scale, soles_free, soles, rows_free}: `ask` as `wbc.step`
    takes it; `strides` how far the robot strides (0 none), its balance then its landings',
    not its rows'; `hands` {side: (the point the side's fist is pulled to, the point's velocity, the point's
    acceleration), world m, m/s, m/s^2}, the robot's left 0 and right 1, a hand's three rows laid only where named; `scale` what its drives carry of it; each sole's six
    unknowns in the first answer, the floor unbounded, and in the last; each GROUPS' residual. `solve` the
    answer's (`within`; the board's rounds `clipped.solve`)."""
    solve = solve or within
    contacts = s.get('contacts', ())
    stance = np.array([float(bool(k)) for k in ask['stance']])
    n, M, v, feet, act, mass = b.n, s['M'], s['v'], s['feet'], b.act, b.mass
    k3, nu = 3 * len(contacts), NU + 3 * len(contacts)
    each, grounded = np.repeat(stance, 6), max(float(stance.max()), float(k3 > 0))
    turns, a = ask.get('turns', ()), np.asarray(ask['com_acc'], float)
    turned, kdot, kd = float(len(turns) > 0), ask.get('kdot'), float(getattr(b, 'kd_scale', 1.0))
    spring, damped = POSTURE_KD[0] * (np.asarray(ask['posture']) - s['q']), (POSTURE_KD[1] * kd) * v[act]
    want = spring - damped
    T, e, t0, a6, asked = _maps(b, s, ask, want)
    e, a6 = np.hstack([e, np.zeros((n, k3))]), np.concatenate([a6, np.zeros(k3)])
    full, full0 = _based(b, s, (T, e, t0), stance, nu)
    laid = _Rows()
    lay = laid.lay
    sumf, about = _forces(s, stance, nu)
    sat = float(ask.get('sat', 0.0))
    split = (1.0 - sat) * grounded
    still, caps, slips = patches(contacts, nu, full, full0, v, ask, W_PIN * float(stance.max()) / (mass * G))
    lay(sumf[[0, 2]] / mass, a[[0, 2]], (W_COM + (W_TURN - W_COM) * sat) * grounded, group=0)
    lay(sumf[1] / mass, a[1] + G, W_HEIGHT * grounded, G, group=1)
    for idx, (t, turn) in enumerate(zip(s['turns'], turns)):
        left = -t['dJr'] - blas.mm(t['Jr'], full0)
        t_ref = (stage1_turn1(t['quat'], turn), turn)[idx == 0]
        sp = (split, 0.0)[idx == 0]
        err = (1.0 - sp) * turn_error(turn, t['quat']) + sp * turn_error(t_ref, t['quat'])
        w_d = np.array([float(t['w'][0]), (1.0 - sp) * float(t['w'][1]), float(t['w'][2])])
        lay(blas.mm(t['Jr'], full), TURN_KD[0] * err - (TURN_KD[1] * kd) * w_d + left, W_TURN * turned, left, group=2)
    lay((_UPPER_ROWS, np.eye(nu)[12:NU])[bool(k3)], spring[UPPER] * (1.0 - _reaching(ask)) - damped[UPPER],
        _uppers(ask, contacts), group=3)
    edges, mu, strides = ask.get('edge', (0.0, 0.0)), ask.get('mu', (MU, MU)), float(ask.get('strides', 0.0))
    swung = np.concatenate([np.repeat(asked, 6), np.zeros(nu - 12)])
    resting = np.asarray(ask.get('rests', (0.0, 0.0)), float) * (1.0 - np.asarray(ask.get('let_go', (False, False)), float))
    lay(np.diag(swung), a6, W_SWING + (W_STILL - W_SWING) * np.concatenate([np.repeat(resting, 6), np.zeros(nu - 12)]), group=4)
    _kneed(act[KNEES], ask, lay, (full, full0), stance, want[KNEES], W_KNEE * grounded, kd=kd)
    _folded(b, s, ask, lay, full, full0)
    lay(about, _KDOT_PICK[kdot is None](s, kdot), W_MOMENT * grounded, group=8)
    part = _parts(mass, nu)
    spare = W_PART * np.concatenate([each, np.zeros(NU - 12), np.ones(k3)]) * part + W_AIR * np.concatenate([1.0 - each, np.zeros(nu - 12)])
    lay(np.diag(spare), np.zeros(nu), 1.0, group=9)
    _handed(s, ask, lay, full, full0, kd)
    R0, up = np.vstack(laid.rows), sumf[1] / mass
    H0 = blas.mm(R0.T, R0) + 1e-12 * (_EYE_NU, np.eye(nu))[bool(k3)]
    frames, moment = [f['R'] for f in feet], (MOMENT, np.concatenate([MOMENT, np.zeros(k3)]))[bool(k3)]
    keep = W_KEEP * np.concatenate([each, np.zeros(nu - 12)]) * part
    kinetic = _KINETIC_PICK[strides > 0.0](full, M, swung, spare, keep)
    net = _NET_PICK[float(stance.min()) > 0.0](about, sumf)
    geo, stride = (nu, k3, moment, part, up, sumf[1], mass, grounded, stance, frames, edges, mu, caps, slips, 1.0, net), (strides, kinetic)
    felt = [c['f'][1] for c in contacts]
    return _step_finish(b, s, ask, solve, (full, full0),
                        (H0, R0, laid, sumf, mass, stance, feet, felt, still, geo, stride, turns, turned, sat, grounded, kd, want))

