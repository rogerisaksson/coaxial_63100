"""Static meta-compiler tables for the robot's whole-body law, surety, touch, brace, waits and drives.

Split from `machine.body.compile` so every law module and its C11 twin read compiled, Froude-scaled
parameters from one place (`machine.body.gait`) instead of repeating inline constants. Each table
preserves exact stock values at `figure.SCALE == 1.0` and scales with leg length `s_l`, Froude time
`s_t = sqrt(s_l)`, and mass `s_m = s_l^3` under Alexander & Jayes geometric similarity.
"""
from math import radians, sqrt
import os

from machine.body import figure, mechatronics

#: The takes the robot's moves are laid from, a standing jump's among them (`standing_jump`).
TAKES_NPZ = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'texts', 'takes.npz')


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
        # a hand's point between the posture's 1 and the turns' 30: the arm leaves the posture for the point, the
        # trunk's turn and the balance (w_com) held over the reach
        'w_hand': 10.0,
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
        'left_ankle': -0.45, 'right_ankle': -0.45, 'left_shoulder': 0.50, 'right_shoulder': 0.50,
        'left_elbow': 0.35, 'right_elbow': 0.35,
    }
    ax = {
        'spine': -0.25, 'neck': -0.30, 'left_shoulder': 0.95, 'right_shoulder': 0.95,
        'left_elbow': -0.10, 'right_elbow': -0.10,
    }
    lat = {
        'spine_roll': 0.20, 'left_hip_roll': 0.15, 'right_hip_roll': -0.15,
        'left_shoulder': -0.08, 'right_shoulder': 0.08, 'left_elbow': -0.10, 'right_elbow': 0.10,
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
        'dry_slip_rad_s': 0.05 / s_t,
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


def placing_gait():
    """A step placed from rest (`machine.law.placing`): its reaches, m, and its targets' speeds, m/s, and quickness, m/s^2, as the loft stair was
    climbed 8 of 8 by sight with. The probe before the law, at about these speeds and its centre not bound as the pendulum is, fell 3 of 3 at its
    first closing step."""
    return {'step_m': 0.42, 'short_m': 0.30, 'from_m': 0.60, 'even_m': 0.05, 'clears_m': 0.03, 'near_m': 0.03, 'press_m': 0.001,
            'home_m': 0.01, 'holds': 0.5, 'leads_m': 0.03, 'keeps': 0.35, 'centre_m_s': 0.4,
            'rise_m_s': 0.375, 'rise_m_s2': 2.0, 'rests_m_s2': 1.5, 'sole_m_s': 0.6, 'sole_m_s2': 3.0, 'stays_m_s2': 2.0,
            'aside_m_s': 0.2, 'aside_m_s2': 1.0, 'lift_m_s': 0.7, 'lift_m_s2': 5.0, 'settles_m_s2': 1.35, 'touch_m_s': 0.05,
            'closes_1_s': 20.0, 'grazes_n': 2.0, 'level_rad_s': 3.0, 'level_rad_s2': 20.0, 'straight': 0.985, 'folded': 0.94, 'left_rad': 0.44,
            'ankle_rad': 0.70}


def standing_jump():
    """A standing jump as its take has it (TAKES_NPZ): when it is deepest and when it leaves, s, how deep and how leant it
    crouches, how straight it leaves and how fast, 1/s - its times at the robot's own scale."""
    import numpy as np
    ax_m, pt_m = mechatronics.MODES.index('axial_compression'), mechatronics.MODES.index('pitch_attitude')
    s_take = sqrt(figure.SCALE)
    with np.load(TAKES_NPZ) as kept:
        t, z = kept['standing_jump_t'], kept['standing_jump_z'].astype(float)
    crouch = int(np.argmax(z[:, ax_m]))
    off = crouch + int(np.argmax(np.diff(z[crouch:, ax_m]) > 0.0))
    leaves = float((z[off - 1, ax_m] - z[off, ax_m]) / (t[off] - t[off - 1]))
    return {
        'crouch_s': round(float(t[crouch]), 3) * s_take, 'takeoff_s': round(float(t[off]), 3) * s_take,
        'crouch': round(float(z[crouch, ax_m]), 2), 'lean': round(float(z[crouch, pt_m]), 2),
        'straight': round(float(z[off, ax_m]), 2), 'leaves_1_s': round(leaves, 1) / s_take,
    }


def leap_extra():
    """Jump charge, trajectory discretization, stride-hop timing and leap stiffness table (`leap.py`)."""
    return {
        'hop_min_s': 0.005, 'hop_max_s': 0.250,
        'push_share': 2.0 / 3.0, 'push_ms': 20,
        'land_com_min_m': 0.3, 'bottom_samples': 200, 'crouch_min': 0.58,
        'load_cutoff_s': 0.015, 'phase_lead': 0.10, 'tail_eps_s': 0.002, 'kept_labels': 16,
        'jog_resume_ms': 160, 'init_walk_s': 0.28, 'twist_eps': 0.01, 'flat_m': 0.05,
        'tw_eps': 0.05, 'moving_m_s': 0.15, 'fast_lo_m_s': 0.55, 'fast_span_m_s': 0.20,
        'stand_base_s': 0.45, 'stand_fast_s': 0.15, 'brake_base_s': 0.85, 'brake_fast_s': 0.20,
        'stand_pad_s': 0.01, 'resume_pad_s': 0.70,
        'spec_load_axial': 0.58, 'spec_load_axial_ch': 0.48,
        'spec_load_sag': -0.10, 'spec_load_arms_ch': -0.40,
        'spec_load_k_ax': 6000.0, 'spec_load_d_ax': 900.0,
        'spec_load_k_sag': 1200.0, 'spec_load_d_sag': 400.0,
        'spec_throw_axial': 0.20, 'spec_throw_axial_ch': -0.22,
        'spec_throw_k_ax': 2000.0, 'spec_throw_d_ax': 600.0,
        'spec_throw_k_sag': 1200.0, 'spec_throw_d_sag': 400.0,
        'spec_throw_d_pitch': 200.0, 'spec_throw_arms_ch': 0.70,
        'spec_land_axial': 0.36, 'spec_land_axial_ch': 0.49,
        'spec_land_k_ax': 3000.0, 'spec_land_d_ax': 600.0,
        'spec_land_k_sag': 600.0, 'spec_land_d_sag': 300.0,
        'spec_land_k_pitch': 1458.0, 'spec_land_d_pitch': 292.0,
        'spec_land_k_lift': 2400.0, 'spec_land_k_lift_ch': 3000.0, 'spec_land_d_lift': 320.0,
    }


def gaits_extra():
    """Gait transition, braking splice and post-jump handoff timings (`machine.process.gaits`)."""
    return {
        'sway_lead_s': 0.80, 'post_jump_pad_s': 0.02, 'post_jump_cut_s': 0.01,
        'post_jump_brake_off_s': 0.01, 'post_jump_stand_s': 0.54,
        'strafe_wide_ms': 450, 'strafe_narrow_ms': 160, 'brake_gain_floor': 0.04,
        'retarget_pad_s': 0.15, 'init_splice_s': 0.18,
        'off_shift': 0.15, 'off_axial': 0.25, 'off_load_n': 90.0,
        'surety_min': 0.65, 'init_twist_min': 0.05, 'hold_horizon_s': 1.5, 'hold_pad_s': 0.05,
        'strafe_opp_m_s': 0.28, 'sway_step_s': 0.90, 'touch_stand_s': 0.80, 'touch_start_s': 2.00,
        'off_down_s': 0.55, 'off_other_s': 1.35, 'hop_stand_pad_s': 0.01, 'hop_phase_lead': 0.10,
    }


def support_gait(st, s_t, w_l, w_eso, sigma_arm):
    """Upper-body posture admittance and non-weight-bearing arm snag compliance (`support.py`)."""
    from math import pi
    from machine.body import compile_ratios as r
    touch_on = float(round(r.TOUCH_WEIGHT_SHARE * st['weight']))
    return {
        'tau_s': round(pi / (w_eso * s_t), 2) * s_t,
        'eso_rad_s2': round(w_l * w_l, 1),
        'eso_scale_rad_s2': round(2.0 * w_l * w_l, 1),
        'sigma_rad': round(sigma_arm, 2),
        'bleed': round(r.BLEED_WL_X * w_l, 1),
        'arm_snag_share': r.ARM_SNAG_SHARE,
        'snag_sigma_rad': round(r.SNAG_SIGMA_SHARE * sigma_arm, 3),
        'snag_eso_rad_s2': round(r.SNAG_ESO_WL_X * w_l * w_l, 1),
        'yield_s': round(2.0 * pi / (w_eso * s_t), 2) * s_t,
        'recover_s': round(1.0 / (r.SNAG_RECOVER_WL_X * w_l * s_t), 2) * s_t,
        'touch_on_n': touch_on,
        'touch_scale_n': float(round(r.TOUCH_SCALE_X * touch_on, 1)),
    }
