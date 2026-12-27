"""Sparse coupling between the robot's driven joints' kinematic innovation and its modal references.

    dq = support.couple(q, qd, ref_q, ref_v, eso_z, out)   # arrays in, array out, no branch
    support.admit(dq, dq_held, snag_out, q, ref_q, ref_v, eso_z, arm_f, free_arm, dt)
    support.clamped(release, free_arm, snag, dq_held)

When an upper-body joint (the robot's arms or its waist) meets an obstruction that holds it back from
its inner-loop reference (`ref_q`, `ref_v`), its kinematic innovation yields smoothly from `SNAG_SIGMA`
onward: the robot's non-weight-bearing posture yields (`GAMMA`, `admit`), its observer's disturbance
integral (`eso_z`) bleeds so the arm never winds up into a rigid hook, its torque clamp relaxes to
compliant gravity-holding limits (`clamped`), and the sparse coupling matrix `PI` shifts `LATERAL` and
`TURN` away from the deflected side so it steps clear without stopping.
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.body import gait
from machine.law import latent
from machine.law.modal import LATERAL, N, TURN
from machine.stack import rounds

#: Driven indices (`rounds.DRIVEN`) of the non-weight-bearing upper body: waist, left arm, right arm - each arm's
#: shoulder's pitch and its elbow; its shoulder's roll held where it is asked, no yield of its own.
ARMS = (('left_shoulder', 'left_elbow'), ('right_shoulder', 'right_elbow'))
UPPER = np.array([rounds.DRIVEN.index(j) for j in ('waist',) + ARMS[0] + ARMS[1]])
ARM_DRIVEN = UPPER[1:]
DRIVEN = len(rounds.DRIVEN)
ARM_MASK = np.zeros(DRIVEN)
ARM_MASK[ARM_DRIVEN] = 1.0

#: Velocity lead, s; ESO disturbance floor and scale, rad/s^2; shrinkage knees, rad; ESO bleed, 1/rad^2;
#: snagged arm clamp share; snag ESO onset, yield and recovery time constants; skin contact onset and scale, N
#: (`[gait.support]`, `machine.body.gait`).
_SUP = gait.table('support')
TAU_V, ESO_0, ESO_S, SIGMA, BLEED = (
    _SUP[k] for k in ('tau_s', 'eso_rad_s2', 'eso_scale_rad_s2', 'sigma_rad', 'bleed'))
ARM_SNAG_SHARE, SNAG_ESO_0 = _SUP['arm_snag_share'], _SUP['snag_eso_rad_s2']
SNAG_SIGMA, TAU_YIELD, RECOVER_S = _SUP['snag_sigma_rad'], _SUP['yield_s'], _SUP['recover_s']
TOUCH_ON_N, TOUCH_SCALE_N = _SUP['touch_on_n'], _SUP['touch_scale_n']

#: Upper-body posture admittance per driven joint (0 on weight-bearing legs and spine pitch/roll).
GAMMA = np.zeros(DRIVEN)
GAMMA[UPPER] = (0.35, 0.95, 0.85, 0.95, 0.85)

#: An arm thrown back past HELD_RAD, more than a door's post gives (0.47 to 0.80), comes home round the hips, its shoulder
#: rolled out ROUND a radian past that, ROUND_RAD at most. Straight home its forearm hooked behind them and pressed there
#: for good, 5 of 9 pulls at the hand - 18 to 32 N, 0.5 to 1.1 s -, and 1 on a straight back; so, none on either.
HELD_RAD, ROUND, ROUND_RAD = 0.8, 0.6, 0.4
_PITCHES, _ROLLS = (np.array([rounds.DRIVEN.index(arm[0] + kind) for arm in ARMS]) for kind in ('', '_roll'))

#: Sparse coupling matrix `PI` (modes, driven): left arm held back (`nu < 0`) shifts `LATERAL`
#: and `TURN` negative (to the robot's right); right arm held back (`nu < 0`) shifts them positive (left).
PI = np.zeros((N, DRIVEN))
PI[LATERAL, UPPER] = (0.18, 0.25, 0.12, -0.25, -0.12)
PI[TURN, UPPER] = (0.45, 0.40, 0.18, -0.40, -0.18)


def couple(q, qd, ref_q, ref_v, eso_z, out):
    """`dq` (driven,) rad of upper-body posture admittance, `out[latent.REF]` shifted by `PI @ phi`
    and `eso_z` bled on obstructed non-weight-bearing joints."""
    err, s2, z0 = q - ref_q, SIGMA * SIGMA, ESO_S * ESO_S
    e2, z2 = err * err, libm.sq(np.maximum(eso_z * np.copysign(1.0, err) - ESO_0, 0.0))
    e4, z4, s4, sz4 = e2 * e2, z2 * z2, s2 * s2, z0 * z0
    e8, s8 = e4 * e4, s4 * s4
    phi = (z4 / (z4 + sz4)) * (e8 / (e8 + s8)) * (err + TAU_V * (qd - ref_v) * e2 / (e2 + s2))
    out[latent.REF] += blas.mm(PI, phi)
    eso_z /= 1.0 + BLEED * GAMMA * (phi * phi)
    return GAMMA * phi


def admit(dq, dq_held, snag_out, q, ref_q, ref_v, eso_z, arm_f, free_arm, dt):
    """Update leaky compliant arm posture offset `dq_held` and snag envelope `snag_out` in place,
    yielding inner-loop `ref_q`/`ref_v`, bleeding `eso_z`, and returning `dq + dq_held`, an arm far back rolled
    out round the hips (HELD_RAD)."""
    nu = q - ref_q
    e2, s2, z0 = nu * nu, SNAG_SIGMA * SNAG_SIGMA, ESO_S * ESO_S
    z2 = libm.sq(np.maximum(eso_z * np.copysign(1.0, nu) - SNAG_ESO_0, 0.0))
    u_prop = (z2 / (z2 + z0)) * (e2 / (e2 + s2))
    f_exc = np.maximum(arm_f - TOUCH_ON_N, 0.0)
    f2, tf2 = f_exc * f_exc, TOUCH_SCALE_N * TOUCH_SCALE_N
    u_touch = f2 / (f2 + tf2)
    snag = ARM_MASK * free_arm * (1.0 - (1.0 - u_touch) * (1.0 - u_prop))
    a_y, a_r = np.minimum(1.0, dt / TAU_YIELD), np.minimum(1.0, dt / RECOVER_S)
    a_off = a_r * free_arm + a_y * (1.0 - free_arm)
    step = a_y * snag * nu
    dq_held[:] = (1.0 - a_off * (1.0 - snag)) * dq_held + step
    ref_q[:] = ref_q + step
    ref_v[:] = ref_v * (1.0 - a_y * snag)
    snag_env = ARM_MASK * free_arm * np.maximum(snag, (1.0 - a_r) * snag_out)
    eso_z /= 1.0 + BLEED * snag_env
    snag_out[:] = snag_env
    out = dq + dq_held
    out[_ROLLS] += np.minimum(ROUND_RAD, ROUND * np.maximum(-dq_held[_PITCHES] - HELD_RAD, 0.0))
    return out


def clamped(release, free_arm, snag, dq_held):
    """Scale `release` on free arms from 1.0 (unobstructed) down to `ARM_SNAG_SHARE` when snagged or yielded."""
    s2 = SNAG_SIGMA * SNAG_SIGMA
    dq2 = dq_held * dq_held
    yielded = ARM_MASK * free_arm * np.maximum(snag, dq2 / (dq2 + s2))
    release[:] = release * (1.0 - yielded * (1.0 - ARM_SNAG_SHARE))

