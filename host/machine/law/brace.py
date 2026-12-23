"""The robot's brace on the solve: the tuck it contracts into on a topple, its cervical joints held.

    Ms = brace.scaled(M, acv, w_up)                      # the solve's M, four dofs' rows scaled off
    jeff, leg_kp = brace.braced(M, Ms, q, v, h, ...)     # the solve's answer blended with the tuck's
    q_post = brace.sured(imp, posture, dq, rows, ...)    # the robot's ask as far as it is sure, the tuck's as far as not

The python of `wbc_brace.c` (`tools.cores.brace`), held bit for bit (test_ported); the robot's loop runs
the C (`machine.law.motion.laid`).
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas
from machine.body import gait
from machine.law import modal, se2
from machine.stack import wbc

#: Compiled brace thresholds, gains and tuck posture rows (`[gait.brace]`, `compile_laws`).
B = gait.table('brace')
TUCK, AX, LAT = gait.table('brace_tuck'), gait.table('brace_ax'), gait.table('brace_lat')
FALL_ACC_M_S2 = B['fall_acc_m_s2']
TUCK_KP_X, TUCK_KD_X, TUCK_QDD = B['tuck_kp_x'], B['tuck_kd_x'], B['tuck_qdd_rad_s2']
CV_KP_X, CV_HOP_KP_X = B['cv_kp_x'], B['cv_hop_kp_x']
CV_KD_X, CV_HOP_KD_X, CV_QDD = B['cv_kd_x'], B['cv_hop_kd_x'], B['cv_qdd_rad_s2']
#: Numerical floor inside the smooth rational neck-drift limiter (rad^2/s^4).
NECK_EPS = 1e-18


def sured(imp, posture, dq, brace, sw, bw, d_ax, d_lat):
    """(the robot's posture asked): its loop's ask `imp` (modal's `a`, in place) and its `posture`
    with its coupling `dq` as far as the robot is sure of its stance (`sw`), the tuck's (`brace`'s rows by
    its direction `d_ax`, `d_lat`) and its fall as far as the robot is not (`bw`). Numpy's alone on the robot's
    law's arrays, so compiled (`g['sured']`, `machine.law.motion.laid`): its nine lines' fourteen calls were 36 us a
    law pass."""
    imp[modal.BEND] *= sw
    imp[modal.SWUNG] *= sw
    imp[modal.PREFOLD] *= sw
    imp[modal.SOLE_ACC] *= sw
    imp[modal.FOLD] *= sw
    imp[modal.FOLD_RATE] *= sw
    imp[modal.STRIDES] *= sw
    imp[modal.COM_ACC] = np.stack([sw * imp[modal.COM_ACC][0], sw * imp[modal.COM_ACC][1] - bw * FALL_ACC_M_S2,
                                   sw * imp[modal.COM_ACC][2]])
    return sw * (posture + dq) + bw * blas.mm(np.stack([1.0, d_ax, d_lat]), brace)


def scaled(M, acv, w_up):
    """The solve's M: `M` copied, the four dofs' (`acv`) rows and columns against the base scaled by
    1 - `w_up`."""
    Ms = M.copy()
    Ms[:6, acv] *= 1.0 - w_up[None, :]
    Ms[acv, :6] *= 1.0 - w_up[:, None]
    return Ms


def braced(M, Ms, q, v, h, posture, qacc, *, tau, over, sw, bw, d_ax, d_lat, w_hop, w_up, stance, brace, act, acv, cv,
           clamp, free_kp, legs):
    """(jeff, leg_kp): the solve's `qacc`, `tau` and `over` blended in place with the tuck's torques
    by the robot's surety's `sw` and `bw` - the tuck's posture `brace` (3, driven) by its direction `d_ax`,
    `d_lat`, through the robot's inertia `M` (`act` the driven dofs) -, the cervical and shoulder joints
    `cv` (dofs `acv`) held to their `posture` as far as `w_up` through the solve's `Ms`; its
    drives' inertia and its `legs`' stiffness off `free_kp` by their `stance`."""
    qacc_s = qacc.copy()
    tau_s0 = float(tau[cv[0]])
    q_brace = blas.mm(np.array([1.0, d_ax, d_lat]), brace)
    qdd_br = np.clip(TUCK_KP_X * wbc.POSTURE_KD[0] * (q_brace - q) - TUCK_KD_X * wbc.POSTURE_KD[1] * v[act],
                     -TUCK_QDD, TUCK_QDD)
    tau_br = np.clip(blas.mm(M[act, :][:, act], qdd_br) + blas.mm(M[act, :6], qacc[:6]) + h[act], -clamp, clamp)
    qacc[act] = sw * qacc[act] + bw * qdd_br
    tau[:] = sw * tau + bw * tau_br
    kp_cv = np.array([CV_KP_X, CV_KP_X, 1.0 + CV_HOP_KP_X * w_hop, 1.0 + CV_HOP_KP_X * w_hop]) * wbc.POSTURE_KD[0]
    kd_cv = np.array([CV_KD_X, CV_KD_X, 1.0 + CV_HOP_KD_X * w_hop, 1.0 + CV_HOP_KD_X * w_hop]) * wbc.POSTURE_KD[1]
    qdd_cv = np.clip(kp_cv * (posture[cv] - q[cv]) - kd_cv * v[acv], -CV_QDD, CV_QDD)
    tau_cv = blas.mm(Ms[acv, :][:, acv], qdd_cv) + blas.mm(Ms[acv, :6], qacc[:6]) + h[acv]
    # cap neck acceleration drift smoothly during striding (0 when braced) and cancel full-body whip
    # while preserving any solver contact torque on the head/trunk (e.g. lying on the floor)
    lim = wbc.NECK_DRIFT * (1.0 - w_up[0])
    e_neck = qacc[acv[0]] - qdd_cv[0]
    q_neck = qdd_cv[0] + e_neck * lim / np.sqrt(lim * lim + e_neck * e_neck + NECK_EPS)
    qacc[acv[0]] += sw * (q_neck - qacc[acv[0]])
    qacc[acv[1:]] += w_up[1:] * (qdd_cv[1:] - qacc[acv[1:]])
    tau_cv[0] = np.clip((tau_s0 + float(blas.mm(M[acv[0], :], qacc))) - float(blas.mm(Ms[acv[0], :], qacc_s)),
                        -clamp[cv[0]], clamp[cv[0]])
    tau[cv[0]] += sw * (tau_cv[0] - tau[cv[0]])
    tau[cv[1:]] += w_up[1:] * (tau_cv[1:] - tau[cv[1:]])
    over[cv[0]] = over[cv[0]] & (sw < 0.5)
    over[cv[1:]] = over[cv[1:]] & (w_up[1:] < 0.5)
    return np.diag(M)[act], np.concatenate([free_kp[leg] * (1.0 + (se2.STANDING_KP - 1.0) * float(stance[k]))
                                            for k, leg in enumerate(legs)])
