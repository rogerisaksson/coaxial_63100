"""The robot's surety field, how sure it is of its stance: wbc_surety.c's python on its law's arrays.

    cur, vec = surety.field(y_in, y, fr, a, st, out, prev, dt, ct, t)   # the robot's law's is its C (`motion.surety`)
"""
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.body import gait
from machine.law import impedance, latent, modal, poise
from machine.senses import edge

#: `[gait.surety]` fields in `wbc_surety_t` order (`tools.cores.surety`).
NAMES = ('jump_k_lo_n_m', 'jump_k_span_n_m', 'sole_load_share', 'ext_share', 'ext_gyro_rad_s', 'ext_vel_m_s',
         'ext_tilt_rad', 'probe_amp', 'probe_gyro_rad_s', 'probe_hz', 'ext_box_m', 'span_min_m', 'sup_base',
         'sup_sum', 'sup_max', 'sup_stride', 'sup_prop', 'cap_base', 'cap_span', 'wide_along_m', 'wide_across_m',
         'gait_reach_m', 'dir_base', 'dir_exp', 'xi_scale_m', 'vel_decay_s2_m2', 'tilt_rate_s', 'dir_up_m',
         'dir_vel_s', 'dir_reg_m', 'att_tilt_rad', 'drop_tau_s', 'rise_tau_s', 'borne_rise')
S = gait.table('surety')
_WIDE = np.array([S['wide_along_m'], S['wide_across_m']])


def _up(quat, tip):
    """The world's (x, y, z) of a pelvis's up turned `quat` (w, x, y, z), told off its stance's tip, `tip` rad ahead: told off
    plumb, a robot thrown back read as surer than one thrown ahead by twice that."""
    qw, qx, qj, qk = quat
    return (libm.cos(tip) * np.array([2.0 * (qx * qj - qw * qk), 1.0 - 2.0 * (qx * qx + qk * qk), 2.0 * (qj * qk + qw * qx)])
            - libm.sin(tip) * np.array([2.0 * (qx * qk + qw * qj), 2.0 * (qj * qk - qw * qx), 1.0 - 2.0 * (qx * qx + qj * qj)]))


def field(y_in, y, fr, a, st, out, prev, *, dt, ct, t):
    """(the robot's surety `dt` s on from `prev`, in [0, 1]; (surety along, across, its direction's two,
    its probe)) of the robot's edge's array `y_in`, modal's `y`, `fr` and `a`, its latent `st` and its
    `out` alone at the robot's time `t` - `ct` its tilt off its stance (`fr`'s PITCH0), deg, where given (nan: its IMU's):
    highest in a wide double stance, lower on a single walking sole, held in quasi-static equilibrium on a
    seat or bed, contracting into its 2D tuck-and-brace regime on an unrecoverable topple and
    absorbing at
    0. In C bit for bit (`g['surety_field']`, `motion.laid`)."""
    s = S
    rot = fr[modal.ROT].reshape(3, 3)
    c, v = blas.mm(rot, y[modal.COM]), blas.mm(rot, y[modal.VCOM])
    om = math.sqrt(modal.G / max(float(c[2] - fr[modal.FLOOR]), impedance.LOW_M))
    xi, flat = c[:2] + v[:2] / om, blas.mm(y[modal.SOLE].reshape(2, 3), rot.T)[:, :2]
    lo, hi = poise.boxes(flat, a[modal.EDGE], y[modal.TILT])
    qw, qx, qj, qk = y_in[edge.QUAT]
    acc, gyro = y_in[edge.ACCEL], y_in[edge.GYRO]
    tip = float(fr[modal.PITCH0][0])
    up_w = _up(y_in[edge.QUAT], tip)
    r_y = np.array([2.0 * (qx * qj + qw * qk), 1.0 - 2.0 * (qx * qx + qk * qk), 2.0 * (qj * qk - qw * qx)])
    ap_y, w_gyro = float(blas.mm(r_y, acc)), float(blas.norm(gyro))
    wt = max(float(fr[modal.WEIGHT]), 1.0)
    loads = np.maximum(y[modal.LOAD], y_in[edge.LOAD])
    k_ax = max(float(st[latent.TO][latent.K][modal.AXIAL]), float(st[latent.FROM][latent.K][modal.AXIAL]))
    w_jump = min(1.0, max(0.0, (k_ax - s['jump_k_lo_n_m']) / s['jump_k_span_n_m']))
    w, f_soles = np.maximum(np.clip(loads / (s['sole_load_share'] * wt), 0.0, 1.0), w_jump), float(loads.sum()) / wt
    theta = math.radians(float(np.nan_to_num(ct, nan=edge.tilt(y_in, tip))))
    # what bears the robot bears it up to lying flat on it: counted from upright, lain on the bed the
    # robot's surety fell to 0.03 and its brace stood in for the robot's law through its rise; past
    # flat, rolled back over it
    theta_e = max(0.0, theta - max(abs(float(a[modal.WANT][0]) - tip), float(a[modal.BORNE]) * (0.5 * math.pi)))
    v_norm = float(blas.norm(v))
    w_ext = (min(1.0, max(0.0, (ap_y / modal.G - f_soles) / s['ext_share']))
             * libm.exp(-libm.sq(w_gyro / s['ext_gyro_rad_s']) - libm.sq(v_norm / s['ext_vel_m_s'])
                        - libm.quart(theta_e / s['ext_tilt_rad'])))
    probe = (s['probe_amp'] * max(0.0, 4.0 * f_soles * (1.0 - f_soles))
             * libm.exp(-libm.sq(w_gyro / s['probe_gyro_rad_s'])) * libm.sin(math.tau * s['probe_hz'] * t))
    w_sum, w_both = float(w[0] + w[1]) + 1e-9, float(min(w[0], w[1]))
    lo_1, hi_1 = blas.mm(w, lo) / w_sum, blas.mm(w, hi) / w_sum
    b_lo = (1.0 - w_both) * lo_1 + w_both * lo.min(axis=0) - w_ext * s['ext_box_m']
    b_hi = (1.0 - w_both) * hi_1 + w_both * hi.max(axis=0) + w_ext * s['ext_box_m']
    mid, span = 0.5 * (b_lo + b_hi), np.maximum(0.5 * (b_hi - b_lo), s['span_min_m'])
    # sure of the air where the rows let the polygon go (out[HELD] and the row's target out[HELD_TO]:
    # a throw, a seat or bed's fade, a landing's absorption)
    w_air = max(0.0, 1.0 - float(out[latent.HELD_TO]), 1.0 - float(out[latent.HELD]), w_jump)
    w_prop = max(w_ext, float(a[modal.BORNE]), w_air)
    w_stride = min(1.0, float(st[latent.NOW][latent.GAIN])) * min(1.0, max(0.0, float(out[latent.HELD]) - 1.0))
    w_sup = min(1.0, s['sup_base'] + max(s['sup_sum'] * float(w[0] + w[1]) + s['sup_max'] * float(max(w[0], w[1])),
                                         s['sup_stride'] * w_stride) + s['sup_prop'] * w_prop)
    cap = w_sup * (s['cap_base'] + s['cap_span'] * (span / (span + _WIDE)))
    r_gait = s['gait_reach_m'] * min(1.0, float(st[latent.NOW][latent.GAIN]))
    r_lo, r_hi = np.minimum(b_lo, lo.min(axis=0) - r_gait), np.maximum(b_hi, hi.max(axis=0) + r_gait)
    out_xi = (xi - np.clip(xi, r_lo, r_hi)) * (1.0 - w_prop)
    w_tilt = float(libm.hypot(gyro[0], gyro[2])) * (1.0 - float(a[modal.BORNE]))
    s_dir = cap * (s['dir_base'] + s['dir_exp'] * libm.exp(
        -(libm.sq(out_xi / s['xi_scale_m'])) - s['vel_decay_s2_m2'] * (libm.sq(v[:2] * (1.0 - w_prop)))
        - libm.sq(s['tilt_rate_s'] * w_tilt)))
    u_xy = np.array([float(blas.mm(up_w, rot[0])), float(blas.mm(up_w, rot[1]))])
    e_vec = (xi - mid) * (1.0 - w_ext) + s['dir_up_m'] * u_xy + s['dir_vel_s'] * v[:2]
    d_xy = e_vec / math.hypot(float(e_vec[0]), float(e_vec[1]), s['dir_reg_m'])
    f_att = libm.sq(max(0.0, 1.0 - libm.quart(theta_e / s['att_tilt_rad'])))
    s_vec = np.clip(s_dir * f_att, 0.0, 1.0)
    raw = float(np.mean(s_vec))
    diff = raw - prev
    step = (min(1.0, dt / s['drop_tau_s']) * min(diff, 0.0)
            + min(1.0, dt / s['rise_tau_s']) * max(prev * prev * prev, s['borne_rise'] * float(a[modal.BORNE])) * max(diff, 0.0))
    cur = min(1.0, max(0.0, prev + step))
    return cur, np.array([s_vec[0], s_vec[1], d_xy[0], d_xy[1], probe])
