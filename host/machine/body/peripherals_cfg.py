"""Compiled design ratios for `machine.body.peripherals` (bus, thermal, eyes, world, service).

Separated from `peripherals.py` so every peripheral formula reads named, unit-bearing ratios while
keeping `peripherals.py` concise and well within token budget.
"""
from typing import Any


#: Fieldbus timing, SEA observer share and wear-window ratios (`compile_peripherals`).
THERMAL_BUS_TICKS = 10.0
MAX_SYS_K_SHARE = 0.08
SPIN_BUS_TICKS = 2.0
STALL_THERMAL_TICKS = 6000.0
THREADS_A_LIMB = 2
PLAY_MESH_SHARE = 0.25
WEAR_WALK_CYCLES = 4.0

#: Thermal envelope clock scaling, trip recovery multiplier and 4-node convection model constants.
HASTE_REF_S = 0.1
TRIP_REC_TAU_X = 10.0
THERMAL_CONVECTION = {
    'substep_s': 0.025,
    'cooling_substep_s': 0.05,
    'limb_air_k': 0.35,
    'limb_air_max_rad_s': 4.0,
    'rotor_air_k': 0.55,
    'lam_air_share': 0.35,
    'stator_air_share': 0.65,
    'stator_rotor_share': 0.25,
    'winding_stator_share': 0.35,
    'winding_stator_min_k_w': 0.15,
}

#: Pelvic safety harness squared natural-frequency ratio over standing inverted-pendulum omega^2.
HARNESS_W_SQ_RATIO = 12.0

#: Stereo SGM census descriptor bit-budget and penalty ratios (`eyes_cfg`).
CENSUS_BITS = 64.0
CENSUS_WINDOW_NUM = 65
SGM_QUANTUM = 1
SGM_P1_DIV = 3.0
SGM_P2_RATIO = 12
SGM_TEXTURE_MIN = 1.5
SGM_UNIQUE_NUM = 3.0

#: Simulation world contact period, substep decimation, warm-start and virtual slew ratios (`world_cfg`).
SOLREF_BUS_TICKS = 5.0
#: A contact's impedance borne whole, solimp's dmax: the sole's (`mjcf`).
SOLIMP_FULL = 0.95
SUBSTEP_PWM_DIV = 10.0
STAND_HEIGHT_X = 1.5
WARM_SPAN_SHARE = 0.75
VIRTUAL_SPAN_SHARE = 0.9

#: Service wear alarm multiples, minimum thresholds and hour conversion (`_service`).
LOSS_BAND_X = 5.0
TORQUE_LOSS_X = 1.5
MESH_ARM_MIN_NM = 0.2
LOAD_MIN_KG = 0.5
SECONDS_PER_HOUR = 3600.0
ARM_TEST_DEG = 90.0
#: The stand's arms, deg: held ahead, their shoulders rolled in - a forearm bent up from there leans out, clear of the head.
ARM_POSE = (('shoulder', 'flexion', ARM_TEST_DEG), ('shoulder', 'adduction', 12.0))

#: On-line wear filter, stand campaign and Newton-Euler sysid design ratios (`_identify`).
IDENT_SIGMAS = 2.0
SMOOTH_HZ_MIN = 2.0
SAMPLE_SMOOTH_X = 10.0
ROWS_AT_MIN = 10
WOUND_ROWS_MIN = 5
WOUND_SAMPLE_SHARE = 0.25
IDENT_TONE_PRIMES = ((23, 61, 137), (31, 79, 113))
FREE_RAD_MIN = 0.2
STICK_MESH_X = 12.5
SWING_MARGIN_X = 3.0
HEM_FIST_MARGIN_M = 0.01
HEM_LEN_MIN_M = 0.04
RAMP_SMOOTH_CYCLES = 5.0
LEVER_MIN_M = 0.05
STOP_BACKLASH_X = 4.0
SYSID_NONE_EPS = 1e-9
DEADBAND_REL_MIN = 0.2
DEADBAND_HI_PCT = 98
DEADBAND_KEEP_SHARE = 0.8
#: A rotor is read where its motor's torque turns by less than this share of itself from one step to the next.
STEADY_SHARE = 0.1
SELF_HIT_CHUNK = 400
SYSID_SUB_ACC_W = (0.6, 0.4)
SYSID_RIGID_ACC_DT_S = 0.0095
WEAR_MIN_ROWS = 6
RING_PLAY_SHARE = 0.05
SMOOTH_GUARD_TAU = 3.0

#: Minimum parameter identification unit scales (`_identify`).
UNIT_M_MIN = 0.02
UNIT_H_MIN = 0.004
UNIT_F_MIN = 0.01
UNIT_B_MIN = 0.01
UNIT_KT_MIN = 0.005
UNIT_J_MIN = 0.002
UNIT_F_MESH_SHARE = 0.1
UNIT_KT_LOSS_SHARE = 0.1

#: Native STM32H753 SIL electrical and FOC assumptions (`tools.cores.native_body`).
BUS_BITS_PER_CHAR = 10.0
NATIVE_SIL = {
    'pole_pairs': 7.0, 'inductance_h': 30e-6, 'foc_bw_hz': 1500.0, 'pilot_hz': 5000.0,
}

#: Stereo sight rendering, subsampling and segmentation thresholds (`machine.eyes.sight`).
SIGHT = {
    'every': 4, 'look_s': 0.5, 'speckle_m': 4.0, 'view': (32, 24),
    'speckle_random': 0.35, 'tex_px': 128, 'extent_m': 8, 'light_y_m': 2.2,
    'lump_join_m': 0.5, 'squint_iters': 2, 'disp_eps': 1e-3, 'depth_eps': 1e-6, 'rgb_max': 255.0,
}

#: Runtime session timings, shove presets and fall-detection bounds (`machine.process.sprung`).
SPRUNG: dict[str, Any] = {
    'slice_s': 0.05, 'say_hz': 60.0, 'average_s': 0.05,
    'shoves_n': {'nudge': 38.0, 'push': 80.0, 'shove': 120.0}, 'shove_s': 0.12,
    'servo_share': (0.5, 1.0), 'down_deg': 50.0, 'down_m': 0.45,
    'brake_d_axial_x': 1.3, 'brake_d_sag_x': 0.4,
    'reset_xy_m': 0.08, 'reset_y_m': 0.02, 'reset_tilt_deg': 2.0,
    'boot_polls': 1500, 'boot_poll_s': 0.01,
    'boot_stages': (0.15, 0.30, 0.45, 0.90),
}

#: Autonomous tour preset speeds, disturbance and feed caps (`machine.way.tour`).
TOUR = {
    'walk_m_s': 0.69, 'yaw_rad_s': 0.7, 'sprint_m_s': 1.40,
    'back_m_s': 0.35, 'strafe_m_s': 0.50, 'sprint_thought_m_s': 0.9,
    'push_n': SPRUNG['shoves_n']['push'], 'push_s': SPRUNG['shove_s'],
    'history_cap': 8, 'chat_rows_cap': 24,
    'seat_dwell_s': 1.5, 'seat_wait_cap_s': 75.0, 'rise_wait_cap_s': 25.0,
}
