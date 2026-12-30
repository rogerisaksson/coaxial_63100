"""The robot's body schema shield (proprioceptive_body_schema.lisp): self-collision and room boxes.

    posture, held = schema.shielded(body, near, s, ask, volts)    # self-collision capsule ECBF
    boxes = schema.room(props)                                    # room boxes laid once a refresh
    step = schema.room_laid(body)                                 # C room shield + ankle-null QP

The robot's posture ask (`wbc.POSTURE_KD`) holds h'' + k_d h' + k_p h >= 0 on each self-collision
capsule pair (`machine.body.capsules`) within the text's influence (`specialize-with-nullspace-limb-retraction`),
h its clearance less its floor and braking distance v^2 / (2 a) within the cocoon's horizon. Against the
room's boxes (`machine.law.room`, `wbc_schema.c`, `wbc_schema_qp.c`), the 18 body capsules and 4
spliced payload slots foliate across the 3 SDF slabs, gate affordance contact permeability over the 160 mm
approach window and tactile surprise yield at 9.5 N, and allocate upper-body limb retraction in the Khatib
dynamically-consistent contact and ankle-torque null space (0 N m to the ankles) with trunk and shoulder
saturation spilling to the centroidal balance bus.
"""
import functools
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas
from machine.body import bemf
from machine.texts import kernel
from machine.stack import qp
from machine.body.capsules import EVADES, FLOOR, RETRACTION
from machine.stack.wbc import POSTURE_KD

_SHIELD = kernel.node('xform-universal-spatial-awareness', 'ecbf-shield')
#: The ECBF's gains: k_p 1/s^2, k_d 1/s.
KP, KD = _SHIELD['position-gain-kp'], _SHIELD['velocity-gain-kd']
#: A pair's clearance past its floor under which the shield holds it, m.
INFLUENCE = RETRACTION['activation-distance-m']
THRESH = FLOOR + INFLUENCE
#: A shortfall's weight against the robot's posture's change in its mass's metric, kg: what its evading joints
#: cannot meet within their peaks is left as the shield's spill.
SPILL_KG = 1e6
#: The braking distance's horizon, s (`extrude-velocity-braking-cocoon`).
HORIZON = kernel.node('xform-universal-spatial-awareness', 'braking-cocoon')['lookahead-s']
#: The bands' refresh, s: the robot's things read so often.
REFRESH_S = 1.0 / kernel.node('configure-foliated-sdf-bands', 'sdf-bands')['refresh-rate-hz']
#: Box kind codes for room permeability gating matching `wbc_schema.h`.
KIND_PLAIN, KIND_DOOR = 0, 1


def _room_arrays(props):
    """Extract unpadded `(centre, half, R, slots, kinds, count)` arrays from `props`."""
    if getattr(props, 'arrays', None) is not None:
        centre, half, r = props.arrays[:3]
        boxes = props
    else:
        boxes = [p for p in props if len(p) >= 4 and len(p[1]) == 3 and np.size(p[2]) == 3 and np.size(p[3]) == 9]
        centre, half, r = (np.array([p[k] for p in boxes], float).reshape(shape)
                           for k, shape in ((1, (-1, 3)), (2, (-1, 3)), (3, (-1, 3, 3))))
    count = len(centre)
    slots = np.array([int(p[4]) if len(p) > 4 else -1 for p in boxes[:count]], dtype=np.int32)
    kinds = np.array([KIND_DOOR if p[0] == 'door' else KIND_PLAIN for p in boxes[:count]], dtype=np.uint8)
    return centre, half, r, slots, kinds, count


def room(props):
    """{centre (C, 3), half (C, 3), R (C, 3, 3), count, slots (C,), kinds (C,)} of the room's boxes `props`,
    laid once per list to a doubling capacity C so `wayfinder.gap` and `beside.sides` keep fixed shapes while
    `wbc_schema.c` reads the unpadded `count`, registry `slots`, and door `kinds`."""
    if _LAID.get('of') is props:
        return _LAID['out']
    centre, half, r, slots, kinds, count = _room_arrays(props)
    more = (1 << max(count - 1, 0).bit_length()) * bool(count) - count
    if more:
        centre, half, r, slots, kinds = (
            np.concatenate([a, np.repeat(a[-1:], more, axis=0)]) for a in (centre, half, r, slots, kinds))
    _LAID.update(of=props, out={'centre': centre, 'half': half, 'R': r,
                                'count': count, 'slots': slots, 'kinds': kinds})
    return _LAID['out']


#: The last props laid as boxes.
_LAID: dict = {}


def braking(J, M, act, dq, volts):
    """The most each row of `J` can be opened by, m/s^2: the robot's drives' bounds at their speeds `dq` on
    `volts` (`bemf.bounds`) through its mass matrix `M`, each drive at the bound that opens it."""
    lo, hi = bemf.bounds(dq, volts, bemf.PEAK)
    C = blas.solve(M, J.T)[act].T
    return np.maximum(C * lo, C * hi).sum(1)


#: Reusable QP block templates keyed by (k, f), preserving exact -np.eye signed zeros.
_EVADE_BUF: dict = {}


def _evade_laid(f, k, key):
    """The evasion's problem laid once a size: its weights, its bounds and room for the rest."""
    if len(_EVADE_BUF) >= 64:
        _EVADE_BUF.clear()
    h, g_vec, a, b_vec = (np.zeros((f + k, f + k)), np.zeros(f + k),
                          np.zeros((2 * (k + f), f + k)), np.zeros(2 * (k + f)))
    spill = -np.eye(k)
    h[f:, f:] = SPILL_KG * np.eye(k)
    a[:k, f:], a[k:2 * k, f:] = spill, spill
    a[2 * k:2 * k + f, :f], a[2 * k + f:, :f] = np.eye(f), -np.eye(f)
    buf = _EVADE_BUF[key] = (h, g_vec, a, b_vec)
    return buf


def _evaded(M, J, act, free, short):
    """(x, held): the change on the robot's evading joints `free` of `act` and each row's spill meeting
    `short` through `J`, least in its mass's metric `M`, each joint within its drive's peak over its
    own inertia; the rows `qp.solve` held, x zeros where none meets it."""
    k, f = len(short), len(free)
    key = (k, f)
    buf = _EVADE_BUF.get(key)
    if buf is None:
        buf = _evade_laid(f, k, key)
    h, g_vec, a, b_vec = buf
    af = act[free]
    Mf = np.take(np.take(M, af, axis=0), af, axis=1, out=h[:f, :f])
    top = _PEAK[free] / Mf.diagonal()
    np.negative(J[:, af], out=a[:k, :f])
    np.negative(short, out=b_vec[:k])
    b_vec[2 * k:2 * k + f] = top
    b_vec[2 * k + f:] = top
    x, held, _u = _solve()(h, g_vec, a, b_vec)
    return (np.zeros(f + k) if x is None else x), held


@functools.cache
def _solve():
    """The shield's QP: the stack's dual active set in C (`tools.cores.qp`, wbc_qp.c: `qp.solve` bit for bit on an
    exact host - numpy's 207 us a solve with the robot sat, its shield short on every pass), `qp.solve` itself where
    it is neither built nor can be: no compiler here."""
    from tools.cores import wbc
    from tools.cores.build import find_cc
    if find_cc() is None and not wbc.current():
        return qp.solve
    from tools.cores import qp as c_qp
    return c_qp.solve


def ensure():
    """The shield's QP (`_solve`) found and its core loaded now, as the robot is laid (`bank.ENSURED`), not on
    the first pass that evades: 4-6 ms of a law pass on the door's walk."""
    return _solve()


def shielded(body, near, s, ask, volts, shield_=None):
    """(the robot's posture's ask, {d, h, which, held, spill}): `ask['posture']` changed on the text's evading
    joints of the pairs within INFLUENCE of their floors (EVADES), least in its mass's metric, each
    joint within its drive's peak over its own inertia, so that each pair keeps h'' + KD h' + KP h >= 0
    - h its clearance less its floor and its braking distance -, what it cannot its spill (m/s^2);
    `near` every pair's clearance and its Jacobian at `s` (`capsules.felt`); each pair's clearance,
    the near ones' h, the pairs it held. Every pair's h and shortfall at once (`shield`, `shield_` its C,
    `machine.law.motion.laid`); a near one short, the QP's (`_shielded`), else the robot's posture as
    asked."""
    act, posture = body.act, ask['posture']
    if type(posture) is not np.ndarray or posture.dtype != np.float64:
        posture = np.asarray(posture, float)
    which = np.flatnonzero(near['d'] < THRESH)
    if not len(which):
        return posture.copy(), {'d': near['d'], 'h': np.empty(0), 'which': which, 'spill': np.zeros(0), 'held': []}
    h, short = (shield if shield_ is None else shield_)(near['d'], near['J'], s['M'], s['v'], s['q'], posture, volts,
                                                         act)
    hw, sw = h[which], short[which]
    if any(v > 0.0 for v in sw.tolist()):
        return _shielded(body, near, s, ask, volts, which=which, posture=posture, h=hw, short=sw)
    return posture.copy(), {'d': near['d'], 'h': hw, 'which': which, 'spill': np.zeros(len(which)), 'held': []}


def shield(d, J, M, v, q, posture, volts, act):
    """Each pair's h and its ECBF's shortfall (`_shielded`'s), of arrays alone: the robot's drives' braking
    bounds (`bemf.bounds`) through its mass matrix, the pair's closing speed, its posture's want
    on its joints `act`."""
    back, peak = bemf.E * v[act], _PEAK
    lo = np.maximum(-peak, np.minimum(0.0, bemf.K * (-(bemf.REACH * volts) - back)))
    hi = np.minimum(peak, np.maximum(0.0, bemf.K * (bemf.REACH * volts - back)))
    C = blas.solve(M, J.T)[act].T
    reach = np.maximum(C * lo, C * hi).sum(1)
    rate = blas.mm(J, v)
    closing = np.maximum(0.0, -rate)
    h = d - FLOOR - np.minimum((closing * closing) / (2.0 * np.maximum(reach, 1e-9)), closing * HORIZON)
    want = POSTURE_KD[0] * (posture - q) - POSTURE_KD[1] * v[act]
    return h, -KD * rate - KP * h - blas.mm(J[:, act], want)


#: The robot's drives' peaks, each (`bemf.PEAK`), as `bemf.bounds` takes them.
_PEAK = np.asarray(bemf.PEAK, float)


def _shielded(body, near, s, ask, volts, which=None, posture=None, *, h=None, short=None):
    """`shielded` where a near pair falls short: the QP on its evading joints (`_evaded`), every pair at once."""
    act = body.act
    if posture is None:
        posture = np.asarray(ask['posture'], float)
    if which is None:
        which = np.flatnonzero(near['d'] < THRESH)
    J = near['J'][which]
    if h is None or short is None:
        rate = blas.mm(J, s['v'])
        reach = braking(J, s['M'], act, s['v'][act], volts)
        closing = np.maximum(0.0, -rate)
        h = near['d'][which] - FLOOR[which] - np.minimum((closing * closing) / (2.0 * np.maximum(reach, 1e-9)), closing * HORIZON)
        want = POSTURE_KD[0] * (posture - s['q']) - POSTURE_KD[1] * s['v'][act]
        short = -KD * rate - KP * h - blas.mm(J[:, act], want)
    free = np.flatnonzero(EVADES[which].any(0))
    k, f = len(which), len(free)
    # nothing short, nothing changes: the QP's least is its origin
    x, held = _evaded(s['M'], J, act, free, short) if (short > 0.0).any() else (np.zeros(f + k), ())
    change = np.zeros(len(act))
    change[free] = x[:f]
    return posture + change / POSTURE_KD[0], {'d': near['d'], 'h': h, 'which': which, 'spill': x[f:],
                                              'held': [int(which[r]) for r in held if r < k]}
