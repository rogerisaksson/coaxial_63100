"""The robot's upper-body yield, shank recoil and ask in C: support.couple and impedance.ask."""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import numpy as np

from machine import blas
from machine.body import figure
from machine.law import latent, modal, support
from machine.senses import edge, touch
from machine.texts import ortho

_SHANK_L, _SHANK_R = edge.SKIN.index('left_shank'), edge.SKIN.index('right_shank')
_ARM_JOINTS = (figure.JOINTS.index('left_shoulder'), figure.JOINTS.index('left_elbow'),
               figure.JOINTS.index('right_shoulder'), figure.JOINTS.index('right_elbow'))
_PAL_COL = latent.MANIFOLD.start + ortho.PALMAR
#: Told palmar manifold threshold locking arm compliance out, and snag WEP-overload suppression floor.
_PALM_TOLD_ON, _SNAG_OVER_ON = 0.05, 0.05


def _seg_norm(t_arr, k):
    return np.sqrt((t_arr[k, 0] * t_arr[k, 0] + t_arr[k, 1] * t_arr[k, 1]) + t_arr[k, 2] * t_arr[k, 2])


def _arm_peak(t_arr, indices):
    v = _seg_norm(t_arr, indices[0])
    for k in indices[1:]:
        v = np.maximum(v, _seg_norm(t_arr, k))
    return v


#: Each arm's yielding joints among the driven (`support.ARM_DRIVEN`): the left's two, the right's two.
_L0, _L1, _R0, _R1 = (int(k) for k in support.ARM_DRIVEN)


def arm_touch(y_in, arm_f):
    """Fill `arm_f` (driven,) with peak tactile contact force norm (N) across left and right arm segments."""
    t_arr = y_in[edge.TOUCH].reshape(-1, 3)
    arm_f[_L0] = arm_f[_L1] = _arm_peak(t_arr, touch.ARMS[0])
    arm_f[_R0] = arm_f[_R1] = _arm_peak(t_arr, touch.ARMS[1])
    return arm_f


def arm_admit(g, s, y_in, dq, dt, *, bw, w_hop):
    """Update free-arm mask, tactile force norms, and compliant arm posture offset, returning `dq + dq_held`."""
    tab = g['tab']
    tab_pal = float(tab[:, _PAL_COL].max()) if len(tab) else 0.0
    pal_due = max(float(g['told'][ortho.PALMAR]), float(g['st'][latent.TO][_PAL_COL]), tab_pal) / _PALM_TOLD_ON
    bear_shared = max(pal_due, float(bw), float(w_hop))
    mine = (g.get('played') or {}).get('mine', ())
    bear_l = min(1.0, max(bear_shared, float(_ARM_JOINTS[0] in mine or _ARM_JOINTS[1] in mine)))
    bear_r = min(1.0, max(bear_shared, float(_ARM_JOINTS[2] in mine or _ARM_JOINTS[3] in mine)))
    free_arm = g['_free_arm']
    free_arm[_L0] = free_arm[_L1] = 1.0 - bear_l
    free_arm[_R0] = free_arm[_R1] = 1.0 - bear_r
    arm_f = g['arm_touch'](y_in, g['_arm_f'])
    return g['admit'](dq, g['_arm_dq'], g['_arm_snag'], _flat(s['q']), g['ref_q'], g['ref_v'], g['eso'][2], arm_f,
                      free_arm, dt)


def suppress_arm_over(over, arm_snag):
    """Clear WEP overload flags on snagged non-weight-bearing arm joints so snags never trigger overdrive."""
    idx = support.ARM_DRIVEN
    over[idx] &= ~(arm_snag[idx] > _SNAG_OVER_ON)


def _struck(a, touched, weight):
    """Which way the robot recoils off what strikes its calves in the air, a lateral share: the more of a quarter of its
    `weight` past a quarter of it each swinging calf is `touched` by, the further."""
    t_arr = touched.reshape(-1, 3)
    fl = (1.0 - float(a[modal.STANCE][0])) * float(blas.norm(t_arr[_SHANK_L]))
    fr_ = (1.0 - float(a[modal.STANCE][1])) * float(blas.norm(t_arr[_SHANK_R]))
    ul = min(1.0, max(0.0, (fl - 0.25 * weight) / (0.25 * weight)))
    ur = min(1.0, max(0.0, (fr_ - 0.25 * weight) / (0.25 * weight)))
    return -(ul - ur) * 0.25


def _recoiled(g, a, fr, y_in, out):
    """The lateral reference moved off a strike (`_struck`), eased on and off."""
    dt, st_f, target = float(fr[modal.DT]), float(g.get('_flank_lat', 0.0)), 0.0
    if 1.0 - float(a[modal.BORNE]) > 0.5 and float(a[modal.STRIDES]) > 0.25:
        target = _struck(a, y_in[edge.TOUCH], float(fr[modal.WEIGHT]))
    tau = touch.T['act_ramp_s'] if abs(target) > abs(st_f) else touch.T['stand_off_s']
    st_f += min(1.0, dt / tau) * (target - st_f)
    st_f = 0.0 if abs(st_f) < 1e-9 and target == 0.0 else st_f
    g['_flank_lat'] = st_f
    if st_f != 0.0:
        out[latent.REF][modal.LATERAL] += st_f


def _flat(x):
    """`x` as a contiguous float64 array, itself where it is one."""
    if type(x) is np.ndarray and x.dtype == np.float64 and x.flags.c_contiguous:
        return x
    return np.ascontiguousarray(x, dtype=np.float64)


def step_modal(g, s, y, y_in, out):
    """The robot's upper body's yield and the loop's ask: `support.couple` and `impedance.ask` in C bit
    for bit (`g['couple']`, `g['impedance']`, `laid`), recoiling laterally off an airborne shank strike."""
    a, fr = g.get('a'), g.get('fr')
    if a is not None and fr is not None and type(y_in) is np.ndarray and y_in.size >= edge.TOUCH.stop:
        _recoiled(g, a, fr, y_in, out)
    qd_buf = g.get('_qd_j')
    if qd_buf is not None and type(y_in) is np.ndarray and y_in.dtype == np.float64:
        qd = y_in[edge.QD].take(g['_joints_i'], out=qd_buf)
    else:
        qd = _flat(y_in[edge.QD][g['joints']])
    return g['couple'](_flat(s['q']), qd, g['ref_q'], g['ref_v'], g['eso'][2], out), g['impedance'](out, y, g['fr'], g['a'])
