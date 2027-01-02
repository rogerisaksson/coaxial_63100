"""Structural, aerodynamic and flight-law design ratios for `machine.aircraft` meta-compilation.

Shared by `machine.aircraft.compile`, `machine.aircraft.polars`, and `machine.aircraft.airframes`
so stock tube ODs, composite inertia geometry ratios, arena envelope factors and flight-law tuning
numbers live in one place.
"""

#: Main-rotor governed tip Mach number for a 550-class 3D helicopter - 1 990 rpm, 2 230 boosted, where full
#: collective takes its drive's flight clamp -, descent force share, PWM K cap.
HELI_TIP_MACH = 0.38
#: The helicopter's card's pirouettes, deg/s, a 3D machine's: under the tail's authority on the heavy build too.
HELI_PIRO_DEG_S = 600.0
#: How often the heliquad's tic-toc swings over and back, Hz: its pitch goes from full to full in 24 ms, its frame over in 0.2 s.
HELIQUAD_TICTOC_HZ = 1.6
FORCE_SHARE = 0.25
MAX_SYS_K_PWM_SHARE = 0.16

#: Stock roll-wrapped carbon tube outer diameters (mm, looked up in `materials.toml` `[tubes].stock`).
WING_SPAR_OD_MM = 8.0
SKID_TUBE_OD_MM = 10.0
TAIL_BOOM_OD_MM = 12.0
ORNI_BOOM_OD_MM = 25.0
#: Non-stock monocoque aerobat fuselage boom radius (m).
FUSELAGE_TUBE_R_M = 0.017

#: Composite airframe areal densities (kg/m^2) and structural inertia geometry ratios (`airframes._craft_inertia`).
WING_SKIN_KG_M2 = 0.55
MEMBRANE_KG_M2 = 0.25
HELI_TAIL_HUB_KG = 0.012
HELI_BODY_SCALE = (1.6, 1.5, 0.7)
ORNI_BODY_SCALE = (2.0, 1.0, 1.2)
ORNI_WING_SPAN_SHARE = 0.8
ORNI_WING_THICK_M = 0.01
ORNI_WING_X_SHARE = 0.30
AERO_PROP_GYR_SQ = 0.05
AERO_MOTOR_Y_SHARE = 0.55
AERO_WING_Z_M = 0.02
AERO_WING_SPAN_SHARE = 0.80
AERO_WING_THICK_M = 0.03
AERO_TAIL_CHORD_M = 0.20
AERO_TAIL_Z_SHARE = 0.25
AERO_GEAR_KG = 0.055
AERO_GEAR_BOX_M = (0.03, 0.06)
AERO_GEAR_Z_SHARE = 0.75
AERO_BODY_BOX_M = (0.14, 0.20, 0.20)

#: Flight arena sizing ratios (`airframes.arena`).
ARENA_TOP_HOVER_X = 5.0
ARENA_HIGH_HOVER_X = 2.5
ARENA_LEAST_PULL_G = 0.15
ARENA_NOSE_VH_SHARE = 0.25
ARENA_ORBIT_R_D_X = 5.0
ARENA_ORBIT_V_SHARE = 0.75
ARENA_TICTOC_BASE_DEG = 45.0
ARENA_AERO_TOP_SPAN_X = 4.0
ARENA_AERO_TOP_CHORD_X = 2.0
ARENA_ALPHA_RUN_SHARE = 2.0 / 3.0
ARENA_CLIMB_STALL_SHARE = 0.8
ARENA_HARRIER_BLEND_SHARE = 0.125

#: Craft drive-load and flapping drag-share ratios (`polars._drive_loads`, `polars.aero_blocks`).
HELI_LOAD_BASE_X = 1.2
HELI_LOAD_CYC_X = 1.1
ORNI_LOAD_CYC_SHARE = 2.0 / 3.0
ORNI_LOAD_CEIL_SHARE = 5.0 / 6.0
ORNI_LOAD_TAIL_CL_SHARE = 0.3
ORNI_PROF_PULSE_SHARE = 0.1
ORNI_IND_PULSE_SHARE = 1.5
ORNI_IND_CL_SHARE = 0.625
ORNI_CYC_PULSE_SHARE = 1.6
AERO_LOAD_BASE_CD0_SHARE = 0.3
AERO_LOAD_COLL_PW_SHARE = 0.75
AERO_LOAD_COLL_CDI_SHARE = 0.3
AERO_LOAD_CYC_CDI_SHARE = 1.5
AERO_LOAD_WEP_DIV = 0.6
AERO_LOAD_TAIL_PW_X = 1.5

#: Pull-table voltage grid and bisection solver parameters (`aircraft.compile_drive.pull_config`).
PULL_V_MIN_SHARE = 0.6
PULL_V_MAX_SHARE = 1.1
PULL_V_MAX_MARGIN_V = 0.5
PULL_V_STEP_V = 0.5
PULL_CHARGES = 41
PULL_HALVINGS = 40
PULL_OVERSPEED_X = 3.0

#: Ornithopter MuJoCo collision-hull ratios (`aircraft.compile_parts._orni_mjcf`).
ORNI_WING_DISC_SHARE = 0.75
ORNI_CARAPACE_Y_SHARE = 0.2
ORNI_CARAPACE_L_SHARE = 0.8
ORNI_FORE_SPAN_SHARE = 0.85
ORNI_AFT_Y_SHARE = 1.2
ORNI_AFT_SPAN_SHARE = 0.75
ORNI_AFT_CHORD_SHARE = 0.45
ORNI_BOOM_Y_SHARE = 0.4
ORNI_VTAIL_Y_SHARE = 0.85
ORNI_VTAIL_Z_SHARE = 0.95
ORNI_VTAIL_SPAN_SHARE = 0.20
ORNI_VTAIL_CHORD_SHARE = 0.35

#: Helicopter MuJoCo collision-hull shares of main-rotor radius (`helicopter.airframe.mjcf`).
HELI_MJCF = {
    'canopy_z': 0.16,
    'canopy_size': (0.12, 0.1, 0.36),
    'boom_y': 0.024,
    'boom_z0': -0.1,
    'boom_r': 0.028,
    'fin_y': 0.04,
    'fin_size': (0.02, 0.16, 0.06),
}

#: Governor, oscillator, aerokin, wingborne, aerobat, MPC, contact and gimbal ratios (`aircraft.compile`).
IDLE_HOVER_DIV_SQ = 6.0
GOV_3G_QUANTUM = 5.0
OSC_ORNI_PITCH_SHARE = 0.125
#: What of its whole cyclic the 700 class helicopter turns itself over on (`solver.tumbles`), the rest its law's; and the fastest its tic-toc is flown, Hz.
HELI_OVER_SHARE, OSC_HELI_MOST_HZ, HELI_TOCS = 0.8, 2.5, 4
#: What of its blades' power the 550's polar is taken with (`solver.aero.rotor_bemt`), a share.
HELI_POWER_SHARE = 0.5
OSC_AERO_STALL_SHARE = 0.6
AEROKIN_FORCE_A_SHARE = 2.0 / 3.0
AEROKIN_FORCE_W_X = 0.8
AEROKIN_PACE_S = 1.0
AEROKIN_KEEP = 0.2
ATT_LQR_VEL_W = 0.32
#: How a craft holds its place: how far under the tilt's loop, of the cascade's factor, and what its speed weighs beside its
#: place - at 2 the two poles are together, at 3 one creeps home at 0.6 of them. The rotorcraft's, their axis turned in a
#: tenth of a second, and the aerobat's on its prop, its nose slower. As firm against speed as at 1.85 and 3, a quad 1 m off
#: is home in 2.1 s where in over 3; at 0.8 and 3, 2.3 times as firm, a helicopter's lean swung 43 times in its holds for 25.
HORIZ_LQR, AEROBAT_LQR = (1.5, 1.5), (1.85, 3.0)
HORIZ_LQR_HOME_X = 1.25
MPC_POINTS = 2
MPC_TOUCH_G = 2.5
MPC_BRYSON_HALF = 0.5
CONTACT_SOLREF_STEPS = 5.0
SKID_PEN_SHARE = 0.05
TAIL_PEN_SHARE = 0.08
#: A 3D head's blade on the runway: its tip gives as far as its dampers let it flap, degrees, before it breaks - a strike -,
#: and a row that skims (`skim`) asks the tips so deep, m, the middle of what a figure's height wanders by.
HELI_GRAZE_DEG, HELI_SKIM_M = 3.5, 0.010
#: What a carbon blade's tip gives of how hard it bears on asphalt or on grass against its way, dry; one slower than so many m/s gives by how slow: assumed.
HELI_TIP_MU, HELI_TIP_SLIPS_M_S = 0.35, 1.0
GRIP_PEN_SHARE = 0.02
WING_TAIL_UP = 0.4
WING_RUN_G = 1.2
WING_CLIMB_V = 1.3
WING_RUN_EASE = 0.15
WING_WHOLE_BAND = (0.4, 0.6)
WING_TOUCH_DIV = 13.5
AEROBAT_FAST_STALL_SHARE = 0.8
#: How far too high the aerobat may be told it is as its wheels touch, its satellites lost a while, m.
AEROBAT_ADRIFT_M = 0.015
AEROBAT_GUST_FLOOR_X = 1.5
AEROBAT_PUSH_RATE_S = 0.01
AEROBAT_PUSH_CYCLES = 5.0
GIMBAL_LOOK_X = 1.1
GIMBAL_LEAN_X = 0.35
ARCSEC_PER_DEG = 3600.0

#: Shared aerobat propeller inflow/surface-drag coefficients, roll reference Hz, and tailwheel track share.
AERO_INFLOW_GAIN = 0.04
AERO_CLE_GAIN = 0.12
#: How far the aerobat sinks on its legs as it stands, m - one filmed sways 4.6 times a second as it lands - and how
#: a carbon leaf on a foam tyre damps that, a share, assumed: the air over its wing takes as much again at 10 m/s.
AERO_LEG_SAG_M, AERO_LEG_DAMP = 0.0117, 0.08
AERO_TAILWHEEL_X_SHARE = 0.45
ROLL_DEFAULT_HZ = 0.7

#: Least advection speed for Dryden frozen-turbulence eddy turnover, m/s (`aircraft.compile_parts._weather`).
WEATHER_EDDY_V_MIN = 1.0

#: Runtime tables merged into `aircraft.compile.part(...)` for MPC, wing-borne, aerobat, SO(3), and senses.
#: `turn_adapt`: how readily a rotor's share of its thrust is learnt (`aero_learn.c`), the inverse
#: square of the least change of a rotor's turn, of its hover's, followed: 100 follows a tenth. 1000
#: learnt the card's weak rotors sooner and cost the race its gates' margin (`tools/sim/adapted.py`).
QUAD_CORE = {
    'weigh_lift': 3.0, 'weigh_heading': 1.0,
    'wo_turn_spin_share': 0.25, 'wo_turn_step_x': 2.5, 'turn_adapt': 100.0,
    'home_brake_share': 0.50, 'hold_pace_max': 50.0,
    'free_aw_k': 15.0, 'free_kd_boost': 0.5, 'free_aff_scale': 0.5,
    'free_align_kp': 40.0, 'free_align_v_min': 2.0,
    # a line's row (`planned.asked`): the miss answered by the axis's way at 4.5 rad/s, a quarter of the tilt's own loop
    # under it, and how fast the axis turns where half of an answer is left
    'line_kp': 20.0, 'line_kd': 8.0, 'line_hold': 18.0,
}
MPC_LAW = {
    'inflow_gain': AERO_INFLOW_GAIN, 'cle_gain': AERO_CLE_GAIN,
    'tailwheel_x_share': AERO_TAILWHEEL_X_SHARE,
    'slip_reg_sq': 0.01, 'reserve_lim': 0.5,
    'horizon': 32, 'sigma': (0.05, 0.15, 0.15, 0.15), 'share': 0.1, 'ar': 0.85,
    'gpu_rollouts': 4096, 'cpu_rollouts': 512, 'cuda_block': 128,
    'ref_w_belly': 12.0, 'ref_w_nose_base': 2.2, 'ref_w_nose_skim': 2.0, 'ref_w_height_skim': 0.95,
}
WING_LAW = {
    'fd_step': 0.1, 'run_min_g': 0.20, 'run_kp': 2.5,
    'flare_sink_kp': 11.0, 'flare_air_v': 1.5, 'flare_air_v_span': 1.0, 'flare_down_s': 0.8,
    'flare_bank_max': 0.28, 'flare_bank_kp': 0.25,
    'flare_bank_h': 0.045, 'flare_bank_h_span': 0.08,
    'flare_bank_v': 2.0, 'flare_bank_v_span': 1.5,
    'flare_neg_rad': 0.08, 'flare_neg_h': 0.12, 'flare_neg_h_span': 0.15,
    'flare_tail_up': 0.25, 'flare_tail_lets': 0.45, 'flare_tail_lets_span': 0.28, 'flare_tail_last_v': 0.6, 'flare_tail_last_v_span': 2.4,
    'flare_tail_rests': 0.75, 'flare_tail_rests_span': 0.25,
    'flare_idle_v': 2.0, 'flare_idle_r11': 0.4, 'flare_idle_h': 0.04,
    'flare_idle_kp': 3.0, 'flare_idle_sink': 0.4,
    'plane_back_boost': 3.0, 'plane_roll_kh_x': 4.0, 'plane_roll_hz': ROLL_DEFAULT_HZ,
    'plane_bisect_iters': 10,
    'plane_post_start': 0.90, 'plane_post_span': 0.20,
    'plane_brake_up_lo': 0.95, 'plane_brake_up_span': 0.15,
    'plane_roll_alpha_max': 0.96, 'plane_roll_lat_share': 0.75,
    'plane_roll_klat_w': 0.35, 'plane_roll_klat_side': 0.65,
    'lined_pos_kp': 2.0, 'lined_h': 0.1, 'lined_h_slope': 10.0,
    'lined_v': 1.0, 'lined_v_span': 2.0,
}
AERO_LAW = {
    'inflow_gain': AERO_INFLOW_GAIN, 'cle_gain': AERO_CLE_GAIN,
    'tailwheel_x_share': AERO_TAILWHEEL_X_SHARE,
    'fast_speed_m_s': 5.0, 'roll_default_hz': ROLL_DEFAULT_HZ, 'takeoff_pace_max': 20.0,
    'runway_behind_x': 0.5, 'runway_ahead_x': 2.5,
    'lined_h_m': 0.05, 'lined_h_span_m': 0.1,
    'verr_vh_m_s': 3.0, 'verr_wb_min': 0.2, 'verr_start_rad': 0.45, 'verr_span_rad': 0.25,
    'landed_prop_g': 0.06,
    'ground_h_m': 0.025, 'ground_v_m_s': 0.03, 'ground_row_m': -0.012,
    'reset_h_m': 0.03, 'reset_v_m_s': 0.05, 'stop_row_m': -0.1,
    # a row is the wing's by the square of its speed over a share of the rotate speed: a knife's of the air it meets, a roll's
    # of the speed it is asked - at the knife's share a harrier slower than 6.3 m/s did not roll
    'knife_rotate_share': 0.8, 'roll_rotate_share': 0.65, 'harrier_rotate_share': 0.9,
    'fin_wind_gain': 25.0, 'fin_wind_along': 2.0, 'fin_wind_reg_share': 0.25,
    'align_kp': 40.0, 'align_dt_cap': 0.9, 'align_vh_min': 3.0,
    'wing_roll_pole': 11.0, 'wing_roll_wmax': 9.0, 'wing_roll_amax': 65.0,
    'track_wn': 1.2, 'track_zeta': 1.2, 'track_lead_s': 0.08, 'track_min_v': 4.0,
    'roll_track_wn': 1.05, 'roll_kd_share': 0.56,
    'tail_guard_lo_m': 0.002, 'tail_guard_span_m': 0.020, 'tail_push_bleed': 10.0,
    'tail_damp_m': 0.022, 'tail_pen_kp': 400.0, 'tail_damp_kd': 14.0,
    'tail_cush_max_g': 0.6, 'tail_cush_r11': 0.3, 'tail_cush_den': 0.5,
    'wing_guard_m': 0.12, 'wing_guard_kp': 60.0, 'wing_guard_kd': 6.0, 'wing_guard_knife': 0.5,
    'smooth_pace_cap': 2.0,
    'final_pace': 3.5, 'final_speed': 10.5, 'final_slow_share': 0.05,
    'final_track_wn': 1.8, 'flare_lead_s': 0.40, 'flare_near_h': 1.2,
    'dive_vh_share': 0.35, 'knife_kd_share': 1.00, 'wing_kd_scale': 1.25, 'wing_neg_g': 0.5,
    'spin_rate_ref': 0.5, 'spin_speed_max': 0.5, 'spin_wing_max': 0.1,
    'spin_kp_share': 0.80, 'spin_kd_share': 0.50,
    # its surfaces' shares learnt in flight none (`learnt_step`, the rotary crafts' `SO3_LAW['turn_adapt']`): its
    # wing's own moments, what its surfaces take out, are its model's only where the wing flies whole - stalled in a
    # harrier, hung on its propeller, diving on a windmilling propeller they are not, and as built its shares read
    # 0.5 to 2.0 there; flown on them the card missed 2.52 deg where it misses 2.35
    'turn_adapt': 0.0,
}
SO3_LAW = {
    'wind_reg_share': 0.1, 'turn_leak': 2.5, 'turn_cap': 12.0,
    # each axis's share of its torque learnt in flight (`so3_step.learnt_np`): the inverse square of the least
    # fed-forward turn followed, s^4/rad^2 (0 none), and the most a share may stand off 1, as a factor
    'turn_adapt': 0.1, 'turn_margin': 2.0,
    'obs_h_m': 0.03, 'inflow_edge_max_x': 4.0,
    'smooth_pace_lo': 2.0, 'smooth_pace_scale': 0.25,
    'smooth_pole_base': 7.0, 'smooth_pole_boost': 3.0, 'smooth_kd_x': 4.0,
    'smooth_amax_base': 80.0, 'smooth_amax_boost': 52.5,
    'smooth_wmax_base': 6.0, 'smooth_wmax_boost': 2.0,
    # the attitude stiffness the smooth target's bounds were laid on, 1/s^2: a stiffer loop's target as much quicker
    'smooth_kp': 262.7,
    'course_h_max': 2.0, 'course_h_span': 0.5, 'course_slide_m_s': 1.0,
    'course_h_default': 9.0, 'head_rate_max': 2.4, 'head_kp': 3.0,
    'stunt_r11_sq_min': 0.34, 'stunt_lat_share': 0.35,
    'dive_start_g': 0.3, 'dive_span_g': 0.5, 'dive_tilt_share': -1.0,
    # ... and only as fast along the floor as a dive flies, m/s: braking at 0.6-6.6 m/s the helicopter and the
    # ornithopter tipped to 110-128 degrees and whipped back at 963-1357 deg/s; the gate-7 dive is flown at 15-29
    'dive_start_m_s': 7.0, 'dive_span_m_s': 5.0,
    'gov_load_start': 0.45, 'gov_load_span': 0.20,
    'nose_tictoc': -1.5, 'nose_roll_axis': -2.5, 'nose_inv': -0.5,
    'sat_bound': 0.999, 'stop_row_m': -0.1,
    'orni_tail_stroke_w': 0.85, 'orni_fold_stroke': 0.10,
    'orni_fold_idle_share': 0.625, 'orni_fold_pitch_share': 0.12,
}
INSTRUMENTS_LAW = {
    'kalman_iters': 200, 'outage_jitter': (0.5, 1.5),
}
