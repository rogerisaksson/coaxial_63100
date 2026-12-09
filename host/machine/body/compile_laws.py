"""Static meta-compiler tables for the robot's whole-body law, surety, touch, brace, waits and drives.

Split from `machine.body.compile` so every law module and its C11 twin read compiled, Froude-scaled
parameters from one place (`machine.body.gait`) instead of repeating inline constants. Each table
preserves exact stock values at `figure.SCALE == 1.0` and scales with leg length `s_l`, Froude time
`s_t = sqrt(s_l)`, and mass `s_m = s_l^3` under Alexander & Jayes geometric similarity.
"""
from math import radians


def wrench_loop(st, s_l):
    """Whole-body wrench solver weights, damping and contact room merged into `[gait.loop]`."""
    return {
        'edge_m': 0.003 * s_l,
        'yaw_m': 0.04 * s_l,
        'damp': 0.02,
        'grow_n': float(round(0.1 * st['weight'], -1)),
        'w_com': 1000.0,
        'w_turn': 30.0,
        'w_swing': 30.0,
        'w_knee': 3.0,
        'w_posture': 1.0,
        'w_height': 1.0,
        'w_moment': 0.3,
        'w_fold': 3.0,
        'w_stop': 30.0,
        'w_part': 0.1,
        'w_air': 1e-3,
        'w_pin': 1e5,
        'w_keep': 3.0,
        'w_still': 1e4,
    }


def surety_gait(s_l, s_t):
    """Directional stance surety field parameters (`machine.law.surety`, `wbc_surety.c`)."""
    s_l2 = s_l * s_l
    return {
        'jump_k_lo_n_m': 15000.0 * s_l2,
        'jump_k_span_n_m': 5000.0 * s_l2,
        'sole_load_share': 0.25,
        'ext_share': 0.45,
        'ext_gyro_rad_s': 1.2 / s_t,
        'ext_vel_m_s': 0.18 * s_t,
        'ext_tilt_rad': 0.65,
        'probe_amp': 0.008,
        'probe_gyro_rad_s': 0.6 / s_t,
        'probe_hz': 6.0 / s_t,
        'ext_box_m': 0.16 * s_l,
        'span_min_m': 0.02 * s_l,
        'sup_base': 0.42,
        'sup_sum': 0.30,
        'sup_max': 0.22,
        'sup_stride': 0.53,
        'sup_prop': 0.55,
        'cap_base': 0.85,
        'cap_span': 0.15,
        'wide_along_m': 0.04 * s_l,
        'wide_across_m': 0.05 * s_l,
        'gait_reach_m': 0.28 * s_l,
        'dir_base': 0.45,
        'dir_exp': 0.55,
        'xi_scale_m': 0.24 * s_l,
        'vel_decay_s2_m2': 0.04 / s_l,
        'tilt_rate_s': 0.22 * s_t,
        'dir_up_m': 0.35 * s_l,
        'dir_vel_s': 0.15 * s_t,
        'dir_reg_m': 0.08 * s_l,
        'att_tilt_rad': 1.20,
        'drop_tau_s': 0.012 * s_t,
        'rise_tau_s': 0.12 * s_t,
        'borne_rise': 0.08,
    }


def touch_gait(s_l, s_t):
    """Skin and sole contact gating filter parameters (`machine.senses.touch`, `wbc_touch.c`)."""
    s_l2 = s_l * s_l
    s_d = s_l2 * s_t
    return {
        'resume_s': 1.5 * s_t,
        'along_deg': 50.0,
        'felt_s': 3.0 * s_t,
        'edge_m': 0.01 * s_l,
        'edge_ramp_m': 0.004 * s_l,
        'felt_ramp_s': 0.10 * s_t,
        'opp_cos_band': 0.15,
        'drv_on': 0.02,
        'drv_band': 0.04,
        'blocked_m_s': 0.05 * s_t,
        'gain_on': 0.02,
        'gain_band': 0.02,
        'blocked_hold_s': 0.5 * s_t,
        'act_ramp_s': 0.01 * s_t,
        'brake_on_s': 0.50 * s_t,
        'brake_off_s': 0.65 * s_t,
        'set_brake': 0.95,
        'set_band': 0.05,
        'set_need': 0.05,
        'stand_on_s': 0.40 * s_t,
        'stand_off_s': 0.20 * s_t,
        'brake_axial': 0.04,
        'brake_lateral': 0.12,
        'drv_floor': 0.04,
        'brake_k_axial_n_m': 3000.0 * s_l2,
        'brake_k_lat_n_m': 3000.0 * s_l2,
        'brake_k_rock_n_m': 2400.0 * s_l2,
        'brake_d_axial_n_s_m': 800.0 * s_d,
        'brake_d_lat_n_s_m': 600.0 * s_d,
        'brake_d_sag_n_s_m': 260.0 * s_d,
        'brake_d_rock_n_s_m': 240.0 * s_d,
    }


def brace_gait(s_l):
    """Topple tuck-and-brace gains and thresholds (`machine.law.brace`, `wbc_brace.c`, `motion.py`)."""
    return {
        'surety_thresh': 0.58,
        'wep_surety_min': 0.25,
        'hop_drive_max': 0.1,
        'fall_acc_m_s2': 2.5,
        'tuck_kp_x': 3.5,
        'tuck_kd_x': 1.8,
        'tuck_qdd_rad_s2': 180.0 / s_l,
        'cv_kp_x': 3.2,
        'cv_hop_kp_x': 2.2,
        'cv_kd_x': 1.8,
        'cv_hop_kd_x': 0.8,
        'cv_qdd_rad_s2': 130.0 / s_l,
    }


def brace_poses():
    """Nominal tuck-and-brace joint targets and directional lean rows (rad, dimensionless)."""
    tuck = {
        'spine': 0.45, 'neck': 0.35, 'left_hip_roll': 0.12, 'right_hip_roll': -0.12,
        'left_hip': -1.05, 'right_hip': -1.05, 'left_knee': 1.45, 'right_knee': 1.45,
        'left_ankle': -0.45, 'right_ankle': -0.45, 'left_shoulder': 0.80, 'right_shoulder': 0.80,
        'left_elbow': 0.65, 'right_elbow': 0.65,
    }
    ax = {
        'spine': -0.25, 'neck': -0.20, 'left_shoulder': 0.65, 'right_shoulder': 0.65,
        'left_elbow': -0.40, 'right_elbow': -0.40,
    }
    lat = {
        'left_shoulder_roll': 0.45, 'right_shoulder_roll': 0.45, 'left_hip_roll': 0.15, 'right_hip_roll': 0.15,
    }
    return tuck, ax, lat


def waits_gait(s_t):
    """Latent table wait and rhythm-wake thresholds (`machine.law.waits`, `wbc_wait.c`)."""
    return {
        'halt_gain': 0.05,
        'held_turns': 4.0,
        'prop_linger_s': 0.06 * s_t,
        'rise_axial_cap': 2.0,
        'wake_amp_gain': 0.05,
        'wake_gain_hi': 0.04,
        'wake_gain_band': 0.02,
    }


def drives_gait(drives, s_l, s_t):
    """Drive-side observer, knee stop spring, WEP reserve and hop cervical limits (`wbc_pass.c`, `se2.py`)."""
    s_l4 = (s_l * s_l) * (s_l * s_l)
    s_l5 = s_l4 * s_l
    neck_lo, neck_hi = (radians(v) for v in drives.TRAVEL['neck'])
    head_lim = radians(min(abs(drives.TRAVEL['head'][0]), abs(drives.TRAVEL['head'][1])))
    return {
        'leak_s': 0.2 * s_t,
        'standing_kp': 0.1,
        'wep_hold_s': 1.0 * s_t,
        'wep_s': 8.0 * s_t,
        'wep_fill': 0.8,
        'knee_soft': 0.1,
        'knee_nm': 40.0 * s_l4,
        'floor_hz': 15.0 / s_t,
        'halt_m_s': 0.25 * s_t,
        'knee_under_rad': 0.02,
        'knee_pull_nms': 35.0 * s_l4 * s_t,
        'knee_ramp_rad': 0.20,
        'knee_ramp_span_rad': 0.15,
        'knee_stop_nm_rad': 2400.0 * s_l4,
        'knee_soft_max': 3.0,
        'knee_ramp_max': 1.5,
        'passive_damp_1_s': 25.0 / s_t,
        'passive_j_cap_kg_m2': 0.6 * s_l5,
        'qacc_max_rad_s2': 250.0 / s_l,
        'eso_z_share': 0.35,
        'eso_j_floor_kg_m2': 0.05 * s_l5,
        'eso_q_band_rad': 0.08,
        'ref_v_max_rad_s': 18.0 / s_t,
        'hop_neck_lo_rad': max(-0.35, neck_lo),
        'hop_neck_hi_rad': min(0.45, neck_hi),
        'hop_head_lim_rad': min(0.85, head_lim),
    }


def se2_gait(s_t):
    """Twist gating, pre-sway lead and braking horizons (`machine.law.se2`)."""
    return {
        'init_turn_rad_s': 0.04 / s_t,
        'init_turn_band_rad_s': 0.01 / s_t,
        'init_lead_s': 0.65 * s_t,
        'init_twist_cut_s': 0.37 * s_t,
        'init_turn_lead_s': 0.12 * s_t,
        'brake_fast_m_s': 0.55 * s_t,
        'brake_back_s': 0.38 * s_t,
        'brake_back_fast_s': 0.14 * s_t,
        'brake_fwd_s': 0.45 * s_t,
        'brake_fwd_fast_s': 0.25 * s_t,
        'twist_hold_s': 2.5 * s_t,
        'twist_eps': 0.01,
        'striding_lat': 0.08,
        'striding_gain': 0.02,
        'decay_margin_m_s': 0.01 * s_t,
    }


def stride_extra(s_l, s_t):
    """Additional stride beat, first-step and lateral foot-placement parameters (`stride.py`, `wbc_stride.c`)."""
    return {
        'side_hold_drive_x': 10.0,
        'side_hold_lat_x': 0.1,
        'first_drive_x': 0.5,
        'first_asked_x': 4.0,
        'first_lat_x': 0.1,
        'first_turn_x': 1.05,
        'led_min_m': 0.04 * s_l,
        'lat_lead_k': 1.35,
        'lat_led_lo_m': 0.052 * s_l,
        'lat_led_hi_m': 0.042 * s_l,
        'side_thresh_m_s': 0.07 * s_t,
        'side_sea_m_s': 0.06 * s_t,
        'side_cruise_m_s': 0.05 * s_t,
        'side_ramp_m_s': 0.03 * s_t,
    }


def impedance_extra():
    """Additional impedance, posed and upright weighing parameters (`impedance.py`, `posed.py`, `upright.py`)."""
    return {
        'across_gain': 2.5,
        'dv2_reg': 0.02,
        'lift_cap': 0.25,
        'dvh_reg': 0.02,
        'rest_lat_reach_share': 0.25,
        'hspin_reg': 0.04,
        'trunk_turn_gain': 1.10,
        'upright_gain_max': 0.05,
    }
