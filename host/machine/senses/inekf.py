"""The robot's pelvis, right-invariant EKF on SE_2+3(3): its IMU carries it, what bears it corrects it.

    f = inekf.laid(where, turn)                 # still at `where` (m, world), turned `turn`
    inekf.felt(f, y, dt)                        # each drive pass: the robot's IMU into the pass's means
    inekf.stepped(f, body, y, shares, dt, inekf.points, inekf.step)   # a law pass: its bearing points off its posed body
    inekf.step(f, y, soles, anchors, shares, dt)   # the filter on given points
    f['R'], f['v'], f['p']                      # its pelvis's turn, velocity and place, world

The kernel's `propagate-invariant-ekf-se3` (Hartley, Ghaffari, Eustice, Grizzle 2020): the state
the robot's pelvis's turn R, velocity v and place p and its soles' and core's contact points d, X in
SE_2+3(3); its gyro and accelerometer over the pass carry it on, their noise the text's (gyro, accel
per root hertz). A contact's point is the one under its centre of pressure: that point last pass, in the
robot's pelvis now by its encoders' kinematics, is R'(d - p) - a rolling sole's or core's point that
bears does not move -, its innovation R h - (d - p), its noise the robot's encoders' grain through the robot's
leg over the contact's share of its weight (the text's `contact-weight-source`: what bears it);
then d is laid at the point under its centre of pressure now. A contact bearing under the comparator's release
(`observer.RELEASE`) or its innovation past the text's Mahalanobis gate (a slide) is let go and laid anew; the
robot's IMU the pass's mean (`felt`). The update X+ = exp(dx) X, the covariance in Joseph's form.
"""
import math
import os
import types

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.body import drives, figure, mechatronics, peripherals
from machine.law import se2
from machine.senses import edge
from machine.texts import kernel
from machine.senses import observer

_EKF = kernel.node('propagate-invariant-ekf-se3', 'invariant-ekf')
_INV = mechatronics.library()['inverters'][mechatronics.robot()['stacks']['knee'][2]]
#: The IMU's noise densities (rad/s, m/s^2 a root hertz).
GYRO, ACCEL = _EKF['inertial-noise']['gyro-radps-sqrt-hz'], _EKF['inertial-noise']['accel-mps2-sqrt-hz']
ENCODER_COUNTS = int(_INV['encoder_counts'])
GRAIN, REACH = math.tau / (ENCODER_COUNTS * drives.RATIO), round(figure.standing(), 2)
CONTACTS, N, SOLES = 3, 18, 2
#: How far a sole gives under the robot, m: its spec's width of give (`mjcf.SOLE_WIDTH_M`) - what the point under its
#: centre of pressure stands off its floor by (`stood`).
GIVE_M = float(peripherals.world()['sole_width_m'])
CORE = np.array([edge.SKIN.index('pelvis'), edge.SKIN.index('torso')])
#: How fast a bearing sole's point rolls along it at most, m/s: its length (`figure.SOLE_HALF` twice) once a stride of
#: the robot's walk (`se2.WALK_HZ`) - its drift's walk a pass (`stepped`).
ROLL_M_S = 2.0 * figure.SOLE_HALF * se2.WALK_HZ


def _skew(w):
    return np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])


def _exp(phi):
    """(Exp(phi), its left Jacobian) on SO(3)."""
    a = blas.norm(phi)
    k = _skew(phi)
    small, b = a < 1e-9, np.maximum(a, 1e-9)
    s = np.where(small, 1.0, libm.sin(b) / b)
    c = np.where(small, 0.5, (1.0 - libm.cos(b)) / (b * b))
    j = np.where(small, 1.0 / 6.0, (b - libm.sin(b)) / (b * b * b))
    return np.eye(3) + s * k + blas.mm(c * k, k), np.eye(3) + c * k + blas.mm(j * k, k)


#: A contact's innovation past this Mahalanobis square is a slide, let go (the text's gate).
GATE = _EKF['visual-innovation-law']['mahalanobis-gate-chi2']
#: The robot's IMU's spin and specific force in its edge's array, side by side (`edge.GYRO`,
#: `edge.ACCEL`): summed over a law pass as one array laid once, each at its own place in it.
IMU = slice(edge.GYRO.start, edge.ACCEL.stop)
IMU_GYRO, IMU_ACCEL = (slice(sl.start - IMU.start, sl.stop - IMU.start) for sl in (edge.GYRO, edge.ACCEL))


def laid(where, turn=(1.0, 0.0, 0.0, 0.0)):
    """The robot's pelvis still at `where`, turned `turn` (w, x, y, z); its soles' points unknown."""
    w, x, y, z = turn
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    imu = np.zeros(IMU.stop - IMU.start)
    return {'R': R, 'v': np.zeros(3), 'p': np.array(where, float), 'd': np.zeros((CONTACTS, 3)),
            'P': np.eye(N) * 1e-6, 'on': np.zeros(CONTACTS), 'imu': imu, 'gyro': imu[IMU_GYRO], 'accel': imu[IMU_ACCEL],
            'drift': np.zeros((4, 4)), 'floor': np.zeros(2),
            'span': np.zeros(())}


def _mat_to_quat(M):
    """Unit quaternion `(w, x, y, z)` of a 3x3 rotation matrix `M` via Shepperd's method."""
    m00, m01, m02 = float(M[0, 0]), float(M[0, 1]), float(M[0, 2])
    m10, m11, m12 = float(M[1, 0]), float(M[1, 1]), float(M[1, 2])
    m20, m21, m22 = float(M[2, 0]), float(M[2, 1]), float(M[2, 2])
    tr = m00 + m11 + m22
    if tr > 0.0:
        s = 2.0 * math.sqrt(tr + 1.0)
        q = (0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s)
    elif m00 >= m11 and m00 >= m22:
        s = 2.0 * math.sqrt(max(1.0 + m00 - m11 - m22, 1e-12))
        q = ((m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s)
    elif m11 >= m22:
        s = 2.0 * math.sqrt(max(1.0 + m11 - m00 - m22, 1e-12))
        q = ((m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s)
    else:
        s = 2.0 * math.sqrt(max(1.0 + m22 - m00 - m11, 1e-12))
        q = ((m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s)
    n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if q[0] < 0.0:
        n = -n
    return np.array([q[0] / n, q[1] / n, q[2] / n, q[3] / n])


def head(f, body):
    """The robot's head's pose {pos, quat} in the filter's frame: the filter's pelvis (R, p) and the robot's
    head on its law's `body` as its estimate poses it - the robot's eyes' pose
    (`sight.Keep.look`)."""
    d = body.d
    R, p = f['R'], f['p']
    Rp, pp = d.xmat[body.pelvis].reshape(3, 3), d.xpos[body.pelvis]
    Rh, ph = d.xmat[body.head].reshape(3, 3), d.xpos[body.head]
    T = blas.mm(R, Rp.T)
    M = blas.mm(T, Rh)
    return {'pos': p + blas.mm(T, ph - pp), 'quat': _mat_to_quat(M)}


def felt(f, y, dt):
    """The robot's IMU over a drive pass `dt` into the law pass's means: its spin and specific force at once
    (IMU)."""
    f['imu'] += dt * y[IMU]
    f['span'] += dt


def points(body, y, local, weights):
    """(3, 3) each contact's point in the robot's pelvis on its law's posed `body`: each sole's foot
    and toes insoles and its pelvis and torso skin (`local`, their frames) by their `weights` - a sole
    rolling onto its toes bears there (the foot's alone, the robot's pelvis sank 0.39 m in 13.5 of
    walking)."""
    d, ids = body.d, list(body.insoles) + [body.pelvis, body.torso]
    Rp, pp = d.xmat[body.pelvis].reshape(3, 3), d.xpos[body.pelvis]
    out = np.zeros((CONTACTS, 3))
    for k in range(CONTACTS):
        pts = [d.xpos[ids[2 * k + j]] + blas.mm(d.xmat[ids[2 * k + j]].reshape(3, 3), local[2 * k + j]) for j in range(2)]
        w = weights[2 * k:2 * k + 2]
        out[k] = blas.mm(Rp.T, (w[0] * pts[0] + w[1] * pts[1]) / np.maximum(w.sum(), 1e-9) - pp)
    return out


def stepped(f, body, y, shares, dt, points, step, *, glue=None):
    """A law pass of the robot's edge's `y` on its law's `body` posed at its estimate: last pass's bearing
    points now, this pass's laid; the filter `dt` on, each sole and its core bearing `shares` of its
    weight - by `points` and `step`, this module's or their C (`motion.laid`), the arithmetic around them
    `glue`'s where laid (`tools.cores.inekf`, bit for bit), else its own (`bearing`, `rolled`)."""
    glue = glue if glue is not None and len(shares) <= CONTACTS else _TWIN
    local, weights, sh = glue.bearing(y, shares)
    anchors = points(body, y, local, weights)
    soles = points(body, y, *f['last']) if 'last' in f else anchors
    f['last'] = (local, weights)
    glue.rolled(f, soles, anchors, sh, dt)
    return step(f, y, soles, anchors, sh, dt)


def bearing(y, shares):
    """(each insole's and core segment's point in its frame, its weight, each contact's share) off the robot's edge's
    `y` and its contacts' `shares`: the core's share held to its touch (`stepped`'s, `glue.bearing` its C)."""
    pushed = y[edge.TOUCH].reshape(-1, 3)[CORE]
    core = np.sqrt(np.add.reduce(pushed * pushed, axis=1))     # numpy's norm of each row, its own sum, its layers left
    local = np.vstack([y[edge.COP].reshape(-1, 3), y[edge.AT].reshape(-1, 3)[CORE]])
    weights = np.concatenate([np.maximum(y[edge.PRESS], 0.0), core]) + 1e-9
    sh = np.asarray(shares, float)
    sh = np.pad(sh, (0, CONTACTS - len(sh))) if len(sh) < CONTACTS else sh.copy()
    sh[2] *= float(core.sum() >= edge.TOUCHED_N)
    return local, weights, sh


def rolled(f, soles, anchors, sh, dt):
    """The filter `f`'s drift a law pass `dt` on, the roll its contacts add returned (`stepped`'s, `glue.rolled` its
    C)."""
    # the robot's drift since its floor last held it (`seen`): its gyro's on the
    # robot's turn, a sole's point's travel along it as it rolls, bearing this pass and the last, on the
    # robot's place - what its contacts, telling it how it moved, cannot tell the
    # robot's of where it is -, no further a pass than a sole rolls its length a stride (ROLL_M_S): a
    # sole come down or let go, its weight shifted heel to toe in a turn on the spot, jumps its point, no roll
    # (the robot's drift 0.2-1.2 m a look so); summed in floats over its contacts - as numpy arrays it
    # was 14 us of the robot's pass, 4.7 so
    cap = libm.sq(ROLL_M_S * dt)
    roll = sum(min(x * x + y * y + z * z, cap) * (s >= observer.RELEASE) * (o > 0.5) for (x, y, z), s, o in
               zip((soles - anchors).tolist(), sh.tolist(), f['on'].tolist()))
    drift = f['drift']
    drift[0, 0] += (GYRO * GYRO) * dt
    drift[1, 1] += roll
    drift[2, 2] += roll
    drift[3, 3] += roll
    return roll


#: `stepped`'s arithmetic in python, where no C is laid.
_TWIN = types.SimpleNamespace(bearing=bearing, rolled=rolled)


def step(f, y, soles, anchors, shares, dt):
    """`f` a law pass `dt` on: the robot's IMU's mean over it in `y` (`edge.GYRO`, `edge.ACCEL`); each
    contact's point that bore the robot's last pass, in its pelvis now (`soles` (3, 3)), the point
    under its centre of pressure now (`anchors`), its share of the robot's weight (`shares` (3,))."""
    R, v, p, d, cov = f['R'], f['v'], f['p'], f['d'], f['P']
    span = np.maximum(f['span'], dt)
    w, a, g = f['gyro'] / span, f['accel'] / span, edge.G
    f['gyro'][:], f['accel'][:], f['span'][...] = 0.0, 0.0, 0.0
    turn, _j = _exp(w * dt)
    acc = blas.mm(R, a) + g
    f['R'], f['v'], f['p'] = blas.mm(R, turn), v + acc * dt, p + v * dt + 0.5 * acc * dt * dt
    phi = np.eye(N)
    phi[3:6, 0:3], phi[6:9, 0:3], phi[6:9, 3:6] = _skew(g) * dt, 0.5 * _skew(g) * dt * dt, np.eye(3) * dt
    ad = np.zeros((N, N))
    for k, block in enumerate((None, f['v'], f['p'], d[0], d[1], d[2])):
        ad[3 * k:3 * k + 3, 0:3] = 0.0 if block is None else blas.mm(_skew(block), f['R'])
        ad[3 * k:3 * k + 3, 3 * k:3 * k + 3] = f['R']
    q_diag = np.array([GYRO * GYRO] * 3 + [ACCEL * ACCEL] * 3 + [0.0] * 3 + [libm.sq(GRAIN * REACH) / dt] * (3 * CONTACTS))
    cov = blas.mm(blas.mm(phi, cov), phi.T) + blas.mm(ad * q_diag, ad.T) * dt
    r = np.concatenate([blas.mm(f['R'], soles[k]) - (d[k] - f['p']) for k in range(CONTACTS)])
    H = np.zeros((3 * CONTACTS, N))
    for k in range(CONTACTS):
        H[3 * k:3 * k + 3, 6:9], H[3 * k:3 * k + 3, 9 + 3 * k:12 + 3 * k] = -np.eye(3), np.eye(3)
    fk = libm.sq(GRAIN * REACH) / np.maximum(np.asarray(shares, float), 1e-12)
    HPHt = blas.mm(blas.mm(H, cov), H.T)
    S0 = HPHt + np.diag(np.repeat(fk, 3))
    slid = np.array([blas.mm(r[3 * k:3 * k + 3], blas.solve(S0[3 * k:3 * k + 3, 3 * k:3 * k + 3], r[3 * k:3 * k + 3])) > GATE
                     for k in range(CONTACTS)])
    bear = (np.asarray(shares) >= observer.RELEASE) & (f['on'] > 0.5) & ~slid
    noise = np.repeat(fk / np.maximum(bear, 1e-12), 3)
    S = HPHt + np.diag(noise)
    K = blas.mm(blas.mm(cov, H.T), blas.inv(S))
    dx = blas.mm(K, r)
    E, J = _exp(dx[0:3])
    f['R'], f['v'], f['p'] = blas.mm(E, f['R']), blas.mm(E, f['v']) + blas.mm(J, dx[3:6]), blas.mm(E, f['p']) + blas.mm(J, dx[6:9])
    IKH = np.eye(N) - blas.mm(K, H)
    cov = blas.mm(blas.mm(IKH, cov), IKH.T) + blas.mm(K * noise, K.T)
    for k in range(CONTACTS):
        idx = slice(9 + 3 * k, 12 + 3 * k)
        anew = 1.0 - bear[k]
        d[k] = f['p'] + blas.mm(f['R'], anchors[k])
        cov[idx, :] *= 1.0 - anew
        cov[:, idx] *= 1.0 - anew
        cov[idx, idx] += anew * (cov[6:9, 6:9] + np.eye(3) * libm.sq(GRAIN * REACH))
    stood(f, anchors, shares, bear)
    f['P'], f['on'] = cov, (np.asarray(shares) >= observer.RELEASE).astype(float)
    return f


def stood(f, anchors, shares, bear):
    """Each sole that `bear`s, a look at the robot's floor: the point under its centre of pressure (`anchors`) stands on
    the floor the robot's last ones stood on (`f['floor']`, its height and 1 once one stood on it) within a sole's give
    (GIVE_M), weighed against its height's drift since (`f['drift']`, as `seen` weighs a look's) and gated as a contact
    is (GATE); its whole frame raised to it. A sole's point sinks in the strike and is let go before it rises: taken for
    still alone, the robot rose 45 mm in 14 s of walking. The sole that bears most, off that floor, stands on another,
    the floor's height from then on: one being let go tells its point 45-107 mm off."""
    floor, drift = f['floor'], f['drift']
    for k in range(SOLES):
        y = f['p'][1] + blas.dot(f['R'][1], anchors[k])
        spread, miss = drift[2, 2] + GIVE_M * GIVE_M, floor[0] - y
        same = bear[k] * (floor[1] > 0.5) * (miss * miss <= GATE * spread)
        gain = same * drift[2, 2] / spread
        f['p'][1] += gain * miss
        f['d'][:, 1] += gain * miss
        left = drift[2, :] * (1.0 - gain)
        drift[2, :], drift[:, 2] = left, left
        another = bear[k] * (shares[k] >= shares[SOLES - 1 - k]) * (1.0 - same)
        floor[0] += another * (y - floor[0])
        floor[1] += another * (1.0 - floor[1])


def weighed(drift, fix, info):
    """What a look's `fix` onto the robot's floor (`seen`'s, its information `info`) is worth to a robot that may have
    drifted by `drift` (4, 4) since its floor last held it: (what is left of that drift with it taken, whether the gate
    takes it (GATE), the step its frame takes for it - none where the gate does not). The one step its estimate takes and
    its map lays the look by (`sight.Keep.took`)."""
    told = blas.inv(blas.inv(drift + np.eye(4) * libm.sq(GRAIN * REACH)) + info)
    held = float(blas.mm(blas.mm(fix, info - blas.mm(blas.mm(info, told), info)), fix) <= GATE)
    return told, held, held * blas.mm(blas.mm(told, info), fix)


def seen(f, fix, info, eye):
    """Whether `f` took a look laid onto the robot's floor (`machine.eyes.ground.Mosaic.fixed`), the text's visual
    innovation: `fix` its turn about UP through `eye`, rad, and its shift along x, y, z, m, `info` its information (4,
    4) - each direction the robot's floor resolves -, weighed against its drift since its floor last
    held it (`f['drift']`, `stepped`), gated as its contacts are (GATE; `weighed`); taken, its whole frame
    turned about `eye` and shifted, its drift what is left of it. The robot's soles carry its place
    between looks, its floor holds it: the robot's contacts tell it how it moved, not where the
    robot is, and its filter's own spread said so to 0.3-2 mm while its head read 0.142 m high in 21 s
    of a bed errand."""
    drift = f['drift']
    told, held, step = weighed(drift, fix, info)
    c, s = libm.cos(step[0]), libm.sin(step[0])
    turn = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
    e = np.asarray(eye, float)
    f['R'][...], f['v'][...] = blas.mm(turn, f['R']), blas.mm(turn, f['v'])
    f['p'][...] = e + blas.mm(turn, f['p'] - e) + step[1:]
    f['d'][...] = e + blas.mm(f['d'] - e, turn.T) + step[1:]
    f['drift'][...] = held * 0.5 * (told + told.T) + (1.0 - held) * drift
    f['floor'][0] += step[2]
    return held
