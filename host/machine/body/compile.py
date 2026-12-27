"""Static physical, kinematic and cybernetic meta-compiler for the robot's body, servos and gait.

    st = compile.subtrees()          # composite rigid-body masses, levers and inertias standing
    sv = compile.servos(overrides)   # {kind: (peak N m, kp N m/rad, kd N m s/rad, armature kg m^2)}
    gt = compile.gait(overrides)     # {leg_m, mass_kg, modes, rhythm, steer, poise, ...}
"""
from math import acos, asin, atan2, cos, degrees, dist, hypot, isnan, pi, radians, sqrt, tau
import os
from typing import Any

from machine.body import build, carried, compile_laws, compile_ratios as _r, drives, figure, looped, mechatronics
from machine.body import squatted
from machine.solver import loops

_ENV, _BUILD, _LIB = mechatronics.environment(), mechatronics.robot(), mechatronics.library()
_OBS_FACTOR = float(mechatronics.control()['observer_factor'])
G_M_S2, BUS_HZ, _LAW_DIV = float(_ENV['g_m_s2']), drives.BUS_HZ, float(drives.LAW_DIV)
_LAW_HZ, ROTOR_FF = BUS_HZ / _LAW_DIV, looped.ROTOR_FF
_ESO_WO = loops.observer(BUS_HZ / (_OBS_FACTOR * _OBS_FACTOR), _OBS_FACTOR, BUS_HZ / _OBS_FACTOR)
ENC_RAD = max(tau / float(_LIB['inverters'][s[2]]['encoder_counts']) for s in _BUILD['stacks'].values())
_MU_DRY, _KIN_SHARE = float(_ENV['mu_dry']), float(_ENV['kinetic_share'])
_STRIBECK = float(_ENV['stribeck_m_s'])
_TAKES_NPZ = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'texts', 'takes.npz')
_AX, _AY, _AZ = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)


def _joint_of(kind):
    return kind if kind in figure.JOINTS else 'left_' + kind


#: Segments as one body about a line (`carried.about`): (mass, its centre's distance, inertia).
crb = carried.about


def _dressed_statics(segs, pose, y_pelvis):
    placed = figure.frames(pose, (0.0, y_pelvis, 0.0), figure.IDENT)
    mt = sum(s[0] for s in segs.values())
    my = sum(segs[n][0] * figure.add(placed[n][0], figure.apply(placed[n][1], segs[n][1]))[1] for n in segs)
    garm = _BUILD.get('garments', {})
    hangs = [('hem', s + '_shank', (0.0, -figure.HEM_AT, 0.0)) for s in ('left', 'right')]
    for key, host, off in hangs + [('hair', 'head', figure.HAIR_AT)]:
        if key in garm:
            mh = float(garm[key]['kg']) * figure.SCALE ** 3
            lh = float(garm[key]['length_m']) * figure.SCALE
            mt += mh
            my += mh * (figure.add(placed[host][0], figure.apply(placed[host][1], off))[1] - lh)
    sole_y = figure.add(placed['left_foot'][0], figure.apply(
        placed['left_foot'][1], (0.0, -figure.ANKLE_H, 0.5 * (figure.BALL - figure.HEEL))))[1]
    return mt, my / mt - sole_y


def solve_subtrees():
    """Masses, levers, inertias, its back straight: hollow, the height's unit is 18 % low."""
    pose, (origin, tipped) = figure.stand(0.0), figure.rest(0.0)
    placed, segs = figure.frames(pose, origin, tipped), build.segments()
    kids: dict[Any, list[str]] = {}
    for seg in figure.SEGMENTS:
        kids.setdefault(seg[1], []).append(seg[0])
    stages = {seg[0]: [j for j, *_ in seg[2][:-1]] for seg in figure.SEGMENTS}

    def tree(root):
        out = [root] + [j for j in stages.get(root, ()) if j in segs]
        for child in kids.get(root, ()):
            out += tree(child)
        return out

    def sub(root, axis=_AX, pl=placed):
        return crb(segs, pl, tree(root), pl[root][0], axis)

    mass = figure.mass()
    m_dressed, h0 = _dressed_statics(segs, pose, origin[1])
    whole = list(segs)
    _, rx_ank, jx_ank = crb(segs, placed, whole, placed['left_foot'][0], _AX)
    _, rz_sole, jz_sole = crb(segs, placed, whole, (figure.HIP_HALF, 0.0, 0.0), _AZ)
    m_tr, r_tr, j_tr_x = sub('torso')
    m_lg, r_lg, j_lg_x = sub('left_thigh')
    qa, ql = degrees(0.25 * pi), degrees(0.5 * pi)
    flex = figure.frames({**pose, 'left_shoulder': qa, 'right_shoulder': qa, 'left_elbow': qa,
                          'right_elbow': qa, 'left_hip': -ql, 'right_hip': -ql, 'left_knee': ql,
                          'right_knee': ql}, origin, tipped)
    fold_deg = degrees(atan2(figure.SHANK, figure.THIGH + figure.SHANK))
    sw_pose = figure.frames({**pose, 'left_hip': -0.5 * fold_deg, 'left_knee': fold_deg}, origin, tipped)
    sq_pose = figure.frames(squatted.SQUAT, origin, figure.IDENT)
    j_wa_y = 0.5 * (sub('torso', _AY)[2] + sub('torso', _AY, flex)[2])
    j_hy_y = 0.5 * (sub('left_thigh', _AY)[2] + sub('left_thigh', _AY, sq_pose)[2])
    return {
        'mass': mass, 'weight': m_dressed * G_M_S2, 'h0': h0, 'omega': sqrt(G_M_S2 / h0),
        'leg_m': figure.THIGH + figure.SHANK,
        'pend_x': jx_ank, 'pend_ank': (rx_ank, jx_ank), 'pend_sole': (rz_sole, jz_sole),
        'trunk': (m_tr, r_tr, j_tr_x, j_wa_y), 'leg': (m_lg, r_lg, j_lg_x, j_hy_y),
        'swing_leg': sub('left_thigh', _AX, sw_pose), 'neck': sub('neck'), 'head': sub('head', _AY),
        'arm': sub('left_upper_arm'), 'fore': sub('left_forearm'),
        'elbow_x': crb(segs, placed, ['left_upper_arm'], placed['left_forearm'][0], _AX)[2],
        'hand': sub('left_hand'), 'fingers': sub('left_fingers'), 'foot': sub('left_foot'),
        'neck_span': dist(placed['torso'][0], placed['neck'][0]),
        'unsprung_kg': 0.5 * segs['left_shank'][0] + segs['left_foot'][0] + segs['left_toes'][0],
    }


def solve_servos(st):
    w_tot, h0 = st['weight'], st['h0']
    m_tr, r_tr, j_tr_x, _j_tr_y = st['trunk']
    m_nk, r_nk, j_nk_x = st['neck']
    m_hd, _, j_hd_y = st['head']
    zeta_opt, j_drv = sqrt(0.5), looped.rotor

    def sv(k, pk, kp_kd):
        jf = looped.felt(k)
        return (round(pk, 1), kp_kd[0], kp_kd[1], round(jf, 2) or round(jf, 4))

    # Every kind's stiffness and damping are its loop's, solved (`looped`): no formula a joint.
    gains = looped.gains(st)
    for k, p_k in drives.PASSIVE.items():
        if k in gains and p_k[0] is not None:
            gains[k] = (p_k[0], p_k[1])
    kp_nk = gains['neck'][0]

    def wep_sat(joint):
        s = drives.of(joint)[1]
        # a motor over-driven, no more than its gearbox takes where its maker states that (`drives.taken`)
        return min(drives.kt(joint) * s.amps * (s.rated / s.amps) ** _r.WEP_THERMAL_EXP, drives.taken(joint))

    leg_wep = wep_sat('left_knee')
    sp_wep = max(drives.peak('spine'), wep_sat('spine') - m_tr * G_M_S2 * r_tr)
    nk_whip = m_nk * G_M_S2 * r_nk + (j_nk_x + m_nk * r_nk * st['neck_span']) * (sp_wep / j_tr_x)
    hd_fall = m_hd * (sqrt(kp_nk / (j_nk_x + j_drv('neck'))) * sqrt(2.0 * G_M_S2 * h0)) * sqrt(j_hd_y / m_hd)
    palm = w_tot * _r.PALM_WEIGHT_SHARE
    mu_sole = float(_BUILD['elastomers']['sole']['friction'])
    return {
        'spine': sv('spine', sp_wep, gains['spine']),
        'spine_roll': sv('spine_roll', min(drives.peak('spine_roll'), drives.peak('waist') * zeta_opt),
                         gains['spine_roll']),
        'waist': sv('waist', drives.peak('waist') * zeta_opt, gains['waist']),
        'neck': sv('neck', min(drives.peak('neck'), nk_whip), gains['neck']),
        'head': sv('head', min(drives.peak('head'), hd_fall), gains['head']),
        'shoulder': sv('shoulder', min(drives.peak('left_shoulder'), palm * (figure.UPPER_ARM + figure.FOREARM)),
                       gains['shoulder']),
        'shoulder_roll': sv('shoulder_roll', min(drives.peak('left_shoulder_roll'),
                                                 palm * (figure.UPPER_ARM + figure.FOREARM)), gains['shoulder_roll']),
        'elbow': sv('elbow', min(drives.peak('left_elbow'), palm * figure.FOREARM), gains['elbow']),
        'wrist': sv('wrist', palm * abs(figure.FIST_AT[1]), gains['wrist']),
        'gripper': sv('gripper', palm * (abs(figure.FIST_AT[1]) - 0.5 * figure.FIST_R), gains['gripper']),
        'hip_yaw': sv('hip_yaw', min(drives.peak('left_hip_yaw'), mu_sole * w_tot * (figure.BALL + figure.HEEL)),
                      gains['hip_yaw']),
        'hip_roll': sv('hip_roll', drives.peak('left_hip_roll') * zeta_opt, gains['hip_roll']),
        'hip': sv('hip', leg_wep, gains['hip']),
        'knee': sv('knee', leg_wep, gains['knee']),
        'ankle': sv('ankle', drives.peak('left_ankle') * zeta_opt, gains['ankle']),
        'ankle_roll': sv('ankle_roll', min(drives.peak('left_ankle_roll'), 0.5 * drives.peak('left_ankle')),
                         gains['ankle_roll']),
        'foot': sv('foot', drives.TOE_K * atan2(figure.BALL, figure.ANKLE_H),
                   (_r.TOE_KP_X * drives.TOE_K, _r.TOE_KD_X * drives.TOE_K)),
    }


def _standing_jump():
    import numpy as np
    ax_m, pt_m = mechatronics.MODES.index('axial_compression'), mechatronics.MODES.index('pitch_attitude')
    s_take = sqrt(figure.SCALE)
    with np.load(_TAKES_NPZ) as kept:
        t, z = kept['standing_jump_t'], kept['standing_jump_z'].astype(float)
    crouch = int(np.argmax(z[:, ax_m]))
    off = crouch + int(np.argmax(np.diff(z[crouch:, ax_m]) > 0.0))
    leaves = float((z[off - 1, ax_m] - z[off, ax_m]) / (t[off] - t[off - 1]))
    return {
        'crouch_s': round(float(t[crouch]), 3) * s_take, 'takeoff_s': round(float(t[off]), 3) * s_take,
        'crouch': round(float(z[crouch, ax_m]), 2), 'lean': round(float(z[crouch, pt_m]), 2),
        'straight': round(float(z[off, ax_m]), 2), 'leaves_1_s': round(leaves, 1) / s_take,
    }


def _knee_chord(deg):
    t, s = figure.THIGH, figure.SHANK
    return sqrt(t * t + s * s + 2.0 * t * s * cos(radians(deg)))


def _modes_gait(st, k_task, limb_k, poise_margin, mu):
    leg_m, h0, w0 = st['leg_m'], st['h0'], st['omega']
    ank = abs(drives.TRAVEL['ankle'][0]) - drives.TRAVEL['ankle_roll'][1]
    crouch = {**figure.stand(0.0), 'left_hip': -ank, 'right_hip': -ank, 'left_knee': 2.0 * ank,
              'right_knee': 2.0 * ank, 'left_ankle': -ank, 'right_ankle': -ank}
    _, h_crouch = _dressed_statics(build.segments(), crouch, figure.pelvis_at(radians(2.0 * ank)))
    w_sole = figure.SOLE_HALF + figure.PAD_M
    k_ax_spec, k_g_spec = 0.5 * (k_task + limb_k), G_M_S2 / h0
    k_sag_share = (leg_m / (figure.BALL + figure.HEEL)) * (k_g_spec / k_ax_spec)
    return {
        'axial_m': round((h0 - h_crouch) / figure.SCALE, 3) * figure.SCALE,
        'pitch_rad': round(asin(min(1.0, (figure.BALL - poise_margin) / st['trunk'][1])), 2),
        'clear_m': figure.CONTACTS[1][2][1] + figure.PAD_M,
        'list_rad': round(atan2(figure.HIP_HALF + figure.SOLE_HALF - poise_margin, h0 - figure.ANKLE_H), 2),
        'turn_rad': round(atan2(figure.HIP_HALF, 0.5 * leg_m + figure.ANKLE_H), 2),
        'arm_rad': round(atan2(figure.UPPER_ARM, leg_m), 2),
        'rest_1_s': round(mu * w0, 2), 'limb_1_s2': limb_k, 'limb_1_s': 2.0 * sqrt(limb_k),
        'rest_axial_w': sqrt(k_ax_spec / k_g_spec),
        'rest_lateral_share': round(((figure.HIP_HALF + w_sole) / w_sole) * k_sag_share, 4),
        'rest_sagittal_share': round(k_sag_share, 4),
        'rest_axial_zeta': 1.0, 'rest_lateral_d_share': 0.5, 'rest_sagittal_zeta': sqrt(_r.REST_SAG_ZETA_SQ),
    }


def _rhythm_gait(st, v0, w_l, s_t):
    m, w0 = st['mass'], st['omega']
    rx_a, jx_a = st['pend_ank']
    rz_s, jz_s = st['pend_sole']
    f_brisk = sqrt(m * G_M_S2 * rx_a / (jx_a + 2.0 * drives.armature('left_ankle'))) / pi
    f_quick = sqrt(m * G_M_S2 * rz_s / (
        jz_s + drives.armature('left_ankle_roll') + drives.armature('left_hip_roll'))) / pi
    return {
        'moving': 0.02, 'moving_edge': 0.02, 'gain_on': 0.02, 'gain_edge': 0.03,
        'rest_lo': 0.05, 'rest_hi': 0.30, 'rest_drive': 0.60,
        'edge_m_s': _r.EDGE_V_SHARE * v0, 'edge_rad_s': _r.EDGE_W_SHARE * w_l,
        'still_rad_s': _r.STILL_W_SHARE * w_l, 'side_m_s': _r.SIDE_V_SHARE * v0,
        'turn_rad_s': _r.TURN_W_SHARE * w_l, 'turn_edge_rad_s': _r.TURN_EDGE_W_SHARE * w_l,
        'spin_rad_s': _r.SPIN_W_SHARE * w_l, 'spin_still_m_s': _r.BACKING_V_SHARE * v0, 'backing_m_s': _r.BACKING_V_SHARE * v0,
        'turn_dc': 0.40, 'turn_dc_side': 0.12, 'turn_blend': 0.18,
        'turning': 0.008, 'turning_edge': 0.004, 'turn_sway': 0.14,
        'spin_fast_m_s': sqrt(_r.BALLISTIC_FROUDE_SQ) * v0, 'spin_fast_edge_m_s': _r.BACKING_V_SHARE * v0,
        'spin_drive': 0.035, 'spin_drive_s_m': 1.0 / v0, 'spin_drive_from_m_s': _r.SLIDE_V_SHARE * v0,
        'spin_lift': 0.85, 'slip_grip': 0.25, 'slip_grip_edge': 0.02, 'slip_m_s': _r.SIDE_V_SHARE * v0,
        'slip_hz': round(w0 * s_t / pi, 2) / s_t,
        'brisk_hz': round(f_brisk * s_t, 2) / s_t, 'quick_hz': round(f_quick * s_t, 2) / s_t,
        'run_drive': 0.85, 'run_boost': 1.08, 'run_arms': 1.00,
        'back_drive': 0.28, 'back_boost': 1.25, 'side_shift': 0.105,
    }


def _steer_gait(leg_m, v0, w_l, w0, w_task, w_law):
    lag = 0.10
    tr_w = 0.0 if drives.passive('waist') or 'waist' not in drives.TRAVEL else drives.TRAVEL['waist'][1]
    tr_h = drives.TRAVEL['head'][1]
    w_sh = round(tr_w / (tr_w + tr_h), 2)
    return {
        'slew_rad_s': _r.STEER_SLEW_W_SHARE * w_l, 'side_told_m_s': _r.SIDE_TOLD_V_SHARE * v0,
        'turn_told_rad_s': _r.TURN_TOLD_W_SHARE * w_l,
        'along_s': round(2.0 / w_law, 4), 'across_s': 1.0 / w_task, 'told_s': round(1.0 / w_law, 4),
        'stance_turn': 0.75, 'stance_turn_load': 0.30, 'stance_turn_k': 3.0,
        'lag_rad': lag, 'lead_1_s': w_task,
        'align_m_s': _r.BACKING_V_SHARE * v0, 'align_side_m_s': _r.BACKING_V_SHARE * v0,
        'align_speed_m_s': _r.ALIGN_SPEED_V_SHARE * v0, 'align_own_m_s': _r.SLIDE_V_SHARE * v0,
        'align_rad': round(atan2(2.0 * figure.HIP_HALF, 0.5 * leg_m + figure.ANKLE_H + figure.BALL), 2),
        'align_1_s': _r.ALIGN_W0_X * w0, 'slack_rad': lag, 'flip_gain': 0.05, 'flip_drive': 0.02,
        'look_drive': 0.04, 'look_on': 0.1, 'look_back_rad_s': _r.STILL_W_SHARE * w_l,
        'look_turn_rad_s': _r.LOOK_TURN_W_SHARE * w_l, 'look_rad': round(atan2(figure.UPPER_ARM, leg_m), 2),
        'look_1_s': _r.LOOK_1_S_SHARE * w_task, 'look_back_1_s': _r.LOOK_BACK_1_S_SHARE * w_task,
        'waist_share': w_sh, 'head_share': round(1.0 + lag - w_sh, 2),
        'clear_m': round(2.0 * (figure.SOLE_HALF + figure.PAD_M) + figure.SOLE_HALF / _r.SOLE_MARGIN_DIV, 3),
    }


def _loop_gait(v0, w_task, w_eso):
    k_task = round(w_task * w_task, 1)
    k_swing, d_task = _r.SWING_K_RATIO * k_task, 2.0 * sqrt(k_task)
    mu = round(_KIN_SHARE * _MU_DRY, 2)
    max_bl = max(float(_LIB['gearboxes'][s[1]]['backlash_deg']) for s in _BUILD['stacks'].values())
    return {
        'mu': mu, 'f_min_n': 0.0, 'slide_m_s': _r.SLIDE_V_SHARE * v0,
        'margin_m': figure.SOLE_HALF / _r.SOLE_MARGIN_DIV, 'slack': 1e3,
        'height_band_m_s2': float(round(0.5 * mu * G_M_S2)), 'limit_s': 0.5 / w_task,
        'stop_rad': round(radians(max_bl) + ENC_RAD, 2),
        'contact_1_s': d_task, 'held_1_s': 0.5 * w_eso, 'clamp_share': 0.95, 'near': 0.6,
        'turn_1_s2': k_task, 'turn_1_s': d_task, 'posture_1_s2': k_task, 'posture_1_s': d_task,
        'hand_1_s2': k_task, 'hand_1_s': d_task,
        'swing_1_s2': k_swing, 'swing_1_s': 2.0 * sqrt(k_swing), 'momentum_1_s': _r.MOMENTUM_1_S_SHARE * w_task,
        'height_1_s2': k_task, 'height_1_s': d_task, 'neck_drift_rad_s2': _r.NECK_DRIFT_SHARE * k_task,
        'turn_w': 3.0, 'momentum_w': 0.3,
        'posture_w': 1.0, 'torque_w': 3.0, 'force_w': 1.0, 'height_w': 1.0, 'fold_w': 0.3,
        'arm_brake': _r.ARM_BRAKE_X,
    }


def _stride_gait(leg_m, v0, w_l, limb_k, walk_v, walk_hz, f_sw, *, fold_rad, mu, w_eso, modes_g, rhythm_g, s_t):
    s_l, t_sw = s_t * s_t, 0.5 / f_sw
    swf = round(t_sw * 0.5 * (walk_hz + f_sw), 2)
    stride_m = round((walk_v / (4.0 * rhythm_g['run_drive'] * walk_hz)) / s_l, 2) * s_l
    pace_walk = 4.0 * stride_m * rhythm_g['run_drive'] * walk_hz
    reach_s = round(0.5 / ((rhythm_g['brisk_hz'] + rhythm_g['slip_hz']) * s_t), 2) * s_t
    return {
        'stride_m': stride_m, 'rock_rad': round(2.0 * radians(drives.TRAVEL['ankle'][1]) / pi, 2),
        'stirs': 0.02, 'swing': round(t_sw * rhythm_g['brisk_hz'], 1), 'swing_fast': swf,
        'pace_m_s': round((pace_walk + rhythm_g['edge_m_s']) / s_t, 2) * s_t,
        'pace_fast_m_s': round((rhythm_g['run_boost'] * pace_walk) / s_t, 2) * s_t,
        'back': 0.5, 'ahead_m_s': round(0.5 * mu * v0 / s_t, 1) * s_t,
        'reach_m': round((_r.REACH_LEG_SHARE * leg_m) / s_l, 2) * s_l,
        'apart_m': round(2.0 * (figure.SOLE_HALF + figure.PAD_M), 3), 'evens': 0.3,
        'soon_s': 2.0 / w_eso, 'rise_u': 0.2, 'fall_u': 0.25, 'arrive_u': 0.9,
        'place_u': 0.55, 'placed_u': 0.45, 'drop_m': 0.15,
        'leads': 0.5, 'land_share': 1.0,
        'reach_m_s': round(((modes_g['axial_m'] - figure.PAD_M) / reach_s) / s_t, 2) * s_t,
        'reach_s': reach_s,
        'flat_1_s2': limb_k,
        'heel_deg': round(degrees(atan2(figure.ANKLE_H, figure.BALL - figure.TOE_RY)), 1),
        'heel_rad_s': round(sqrt(3.0) * w_l * s_t, 0) / s_t,
        'dip_m': figure.PAD_M + figure.CONTACTS[1][3][1], 'edge_rad': 0.03,
        'fold_rad': fold_rad, 'heel_up': 0.5,
    }


def _twist_gait(v0, w_l, w0, walk_v, run_v, walk_hz, s_t):
    s_l = figure.SCALE
    return {
        'walk_m_s': walk_v, 'run_m_s': run_v, 'back_m_s': round(_r.BACK_V_SHARE * v0, 2),
        'strafe_m_s': round(_r.STRAFE_V_SHARE * v0, 2),
        'yaw_rad_s': round(sqrt(2.0) * radians(drives.TRAVEL['hip_yaw'][1]) * walk_hz, 2),
        'stairs_m_s': round(_r.STRAFE_V_SHARE * v0, 2), 'ice_m_s': round(_r.BACK_V_SHARE * v0, 2),
        'slope_m_s': round(_r.SLOPE_V_SHARE * v0, 2), 'ballistic_m_s': round(sqrt(_r.BALLISTIC_FROUDE_SQ) * v0, 2),
        'circle_m_s': round(_r.SLOPE_V_SHARE * v0, 2), 'circle_rad_s': round(_r.CIRCLE_W_SHARE * w_l, 2),
        'stop_m': round((walk_v / walk_hz) / s_l, 2) * s_l,
        'back_stop_m': round((figure.HEEL - figure.PAD_M) / s_l, 2) * s_l,
        'side_stop_m': round((figure.HIP_HALF + figure.SOLE_HALF) / s_l, 2) * s_l,
        'stop_spread_m': round(walk_v / (_r.STOP_SPREAD_DIV * walk_hz * s_l), 2) * s_l,
        'walk_hz': walk_hz, 'stand_s': round(round(0.5 * pi / (w0 * s_t), 1) * s_t, 3),
    }


def _leap_gait(st, fold_rad):
    """A leap's touch, its rest and its landing: how far the leg shortens over a knee folded by `fold_rad`."""
    leg_m = st['leg_m']
    return {
        'touch_n': round(st['unsprung_kg'] * G_M_S2, 1), 'touch_m': _r.TOUCH_PAD_SHARE * figure.PAD_M,
        'rest_m_s': round(sqrt(_r.REST_DROP_PAD_SHARE * G_M_S2 * figure.PAD_M), 2),
        'land_drop_m': round(leg_m - _knee_chord(degrees(fold_rad)), 3),
        'land_short_m': round(leg_m - _knee_chord(2.0 * figure.STAND_KNEE), 3),
        **_standing_jump(), **compile_laws.leap_extra(),
    }


def solve_gait(st):
    leg_m, mass_kg, w0 = st['leg_m'], st['mass'], st['omega']
    s_l, s_t = figure.SCALE, sqrt(figure.SCALE)
    t0, v0 = sqrt(leg_m / G_M_S2), sqrt(G_M_S2 * leg_m)
    w_l, w_eso = 1.0 / t0, _ESO_WO / s_t
    w_task, w_law = w_eso / _OBS_FACTOR, (_LAW_HZ / _OBS_FACTOR) / s_t
    m_sw, r_sw, j_sw_x = st['swing_leg']
    f_sw = sqrt(m_sw * G_M_S2 * r_sw / (j_sw_x + drives.armature('left_hip'))) / pi
    walk_hz = round(0.5 * (w0 / pi + f_sw) * s_t, 2) / s_t
    walk_v = round(_r.WALK_FROUDE * sqrt(G_M_S2 * (st['h0'] - figure.HIP_DROP) / s_l), 2) * s_t
    run_v = round(sqrt(_r.RUN_FROUDE_SQ) * v0 / s_t, 2) * s_t
    loop_g = {**_loop_gait(v0, w_task, w_eso), **compile_laws.wrench_loop(st, s_l)}
    k_task = loop_g['turn_1_s2']
    limb_k, poise_margin = _r.LIMB_K_RATIO * k_task, _r.POISE_MARGIN_SHARE * figure.SOLE_HALF
    modes_g = _modes_gait(st, k_task, limb_k, poise_margin, loop_g['mu'])
    bent = radians(figure.STAND_KNEE)
    fold_rad = round(2.0 * acos(cos(0.5 * bent) - 2.0 * figure.TOE_RY / leg_m) - bent, 2)
    r90 = figure.THIGH * figure.SHANK / hypot(figure.THIGH, figure.SHANK)
    m_eff = mass_kg + 2.0 * drives.armature('left_knee') / (r90 * r90)
    throw_acc = round((2.0 * drives.peak('left_knee') / r90 - st['weight']) / m_eff, 1)
    rhythm_g = _rhythm_gait(st, v0, w_l, s_t)
    brace_tuck, brace_ax, brace_lat = compile_laws.brace_poses()
    return {
        'leg_m': leg_m, 'mass_kg': mass_kg, 'leg_kg': st['leg'][0],
        'modes': modes_g, 'rhythm': rhythm_g,
        'steer': _steer_gait(leg_m, v0, w_l, w0, w_task, w_law),
        'poise': {'margin_m': poise_margin, 'capture_s': round(2.0 / (_r.CAPTURE_DEN * w0 * s_t), 2) * s_t,
                  'lift_eps': 0.02, 'gate_m': figure.PAD_M, 'early': 0.3},
        # The robot's upper body posture admittance leads on velocity by tau_s (support.couple: err + tau (qd -
        # ref_v)), half the observer's period, pi/w_eso. Stated 0.08 by hand once and derived to 0.08 twice
        # since (0.25/(w0 s_t), 0.25 pi/(w_task s_t)), tau_s was measured against this: at 0.08 the hems swing
        # 0.38 rad at 3244 rad/s^2, the world's own model misfits the walk's leg rows 1.2-2.4 N m for 0.3-0.4
        # at 0.03, and motion.control's C and Python part 330 of 3033 passes on this desk (test_tick), none at 0.03.
        'support': compile_laws.support_gait(st, s_t, w_l, w_eso, atan2(figure.UPPER_ARM + figure.FIST_R, leg_m)),
        'impedance': {'on_shift': 0.1, 'on_shift_1_s': round((w0 / pi) * s_t, 1) / s_t,
                      'going_s': round(t0 / s_t, 2) * s_t,
                      'ahead': 0.15, 'yaw_1_s': 0.5 * w_eso, 'throw_m_s2': throw_acc,
                      'low_m': round((figure.SHANK - figure.ANKLE_H - figure.PAD_M) / s_l, 2) * s_l,
                      'low_leg': 0.5, 'prop_on': 0.15, **compile_laws.impedance_extra()},
        'loop': loop_g, 'leap': _leap_gait(st, fold_rad),
        'stride': {**_stride_gait(leg_m, v0, w_l, limb_k, walk_v, walk_hz, f_sw, fold_rad=fold_rad,
                                  mu=loop_g['mu'], w_eso=w_eso, modes_g=modes_g, rhythm_g=rhythm_g, s_t=s_t),
                   **compile_laws.stride_extra(s_l, s_t)},
        'twist': _twist_gait(v0, w_l, w0, walk_v, run_v, walk_hz, s_t),
        'surety': compile_laws.surety_gait(s_l, s_t),
        'touch': compile_laws.touch_gait(s_l, s_t),
        'brace': compile_laws.brace_gait(s_l),
        'brace_tuck': brace_tuck, 'brace_ax': brace_ax, 'brace_lat': brace_lat,
        'waits': compile_laws.waits_gait(s_t),
        'drives': compile_laws.drives_gait(drives, s_l, s_t),
        'se2': {**compile_laws.se2_gait(s_t), **compile_laws.gaits_extra()},
    }


def _core() -> dict[str, Any]:
    srcs = mechatronics.body_sources() + (__file__, compile_laws.__file__, _r.__file__, _TAKES_NPZ)

    def build_core():
        st = solve_subtrees()
        return {'subtrees': st, 'servos': solve_servos(st), 'gait': solve_gait(st)}

    return mechatronics.compiled('humanoid_' + mechatronics.cache_id(), srcs, build_core)


def subtrees() -> dict[str, Any]:
    """Composite rigid-body masses, gravity levers and inertias of the robot's kinematic subtrees standing."""
    return dict(_core()['subtrees'])


def designed() -> dict[str, tuple]:
    """{kind: (rotor, limb, the most inertia its drive sees - kg m^2 -, its Loop, its needs, its ceilings)}:
    every joint's loop as the solver lays the servo table of it (`looped.table`)."""
    return looped.table(subtrees())


def servos(overrides=None) -> dict[str, tuple[float, float, float, float]]:
    """{kind: (peak N m, kp N m/rad, kd N m s/rad, armature kg m^2)} from mechanics and stacks."""
    out = dict(_core()['servos'])
    for k, sv in (overrides or {}).items():
        pk = drives.peak(_joint_of(k)) if isnan(sv[0]) else float(sv[0])
        out[k] = (pk, float(sv[1]), float(sv[2]), float(sv[3]))
    return out


def gait(overrides=None) -> dict[str, Any]:
    """Whole-body gait and control tables derived at this robot's leg length and built mass."""
    out = {k: dict(v) if isinstance(v, dict) else v for k, v in _core()['gait'].items()}
    for k, v in (overrides or {}).items():
        out[k] = {**out[k], **v} if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def stiction() -> dict[str, float]:
    """Floor static-to-kinetic friction ratio and Stribeck speed fade `1 / v^2` (`world.toml`)."""
    return {'kinetic_share': _KIN_SHARE, 'stribeck_fade': 1.0 / (_STRIBECK * _STRIBECK)}
