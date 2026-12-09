"""Compiled design ratios for `machine.body.peripherals` (bus, thermal, eyes, world, service).

Separated from `peripherals.py` so every peripheral formula reads named, unit-bearing ratios while
keeping `peripherals.py` concise and well within token budget.
"""

#: Fieldbus timing, SEA observer share and wear-window ratios (`_build_peripherals`).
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

#: Minimum parameter identification unit scales (`_identify`).
UNIT_M_MIN = 0.02
UNIT_H_MIN = 0.004
UNIT_F_MIN = 0.01
UNIT_B_MIN = 0.01
UNIT_KT_MIN = 0.005
UNIT_J_MIN = 0.002
UNIT_F_MESH_SHARE = 0.1
UNIT_KT_LOSS_SHARE = 0.1
