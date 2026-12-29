"""Dimensionless humanoid scaling ratios and Froude numbers for `machine.body.compile`.

Collected in one module so `compile.py` carries zero unnamed magic multipliers while deriving
Froude-similar servo and gait tables from hardware specs (`mechatronics`, `figure`, `drives`).
"""

#: Continuous-to-peak thermal over-drive exponent (I_rated / I_peak)^(2/3) and single-palm brace share.
WEP_THERMAL_EXP = 2.0 / 3.0
PALM_WEIGHT_SHARE = 1.0 / 3.0
#: Passive toe-joint servo stiffness and damping multiples of `drives.TOE_K`.
TOE_KP_X = 4.0
TOE_KD_X = 0.1

#: Dimensionless gait Froude numbers (Alexander & Jayes similarity: v / sqrt(g L)).
WALK_FROUDE = 0.40
RUN_FROUDE_SQ = 0.24
BALLISTIC_FROUDE_SQ = 0.075

#: Loop stiffness bandwidth ratios: swing (4x omega_task)^2, limb (2x omega_task)^2.
SWING_K_RATIO = 16.0
LIMB_K_RATIO = 4.0
#: ZMP interior margin share of `figure.SOLE_HALF`, and contact-margin / sole-clearance divisors.
POISE_MARGIN_SHARE = 0.40
SOLE_MARGIN_DIV = 3.0
CAPTURE_DEN = 3.0
STOP_SPREAD_DIV = 8.0
#: Rest sagittal damping ratio squared (zeta = sqrt(2/3)).
REST_SAG_ZETA_SQ = 2.0 / 3.0

#: Foot touch clearance and drop-speed height shares of `figure.PAD_M`.
TOUCH_PAD_SHARE = 0.4
REST_DROP_PAD_SHARE = 0.2

#: Normalized speed/rate thresholds in multiples of leg Froude speed `v0` and frequency `w_l`.
EDGE_V_SHARE = 0.004
EDGE_W_SHARE = 0.003
STILL_W_SHARE = 0.014
SIDE_V_SHARE = 0.015
TURN_W_SHARE = 0.007
TURN_EDGE_W_SHARE = 0.0014
SPIN_W_SHARE = 0.011
BACKING_V_SHARE = 0.018
SLIDE_V_SHARE = 0.055
STEER_SLEW_W_SHARE = 0.45
SIDE_TOLD_V_SHARE = 0.002
TURN_TOLD_W_SHARE = 0.0014
ALIGN_SPEED_V_SHARE = 0.12
ALIGN_W0_X = 3.6
LOOK_TURN_W_SHARE = 0.008
LOOK_1_S_SHARE = 0.5
LOOK_BACK_1_S_SHARE = 0.05
MOMENTUM_1_S_SHARE = 0.3
NECK_DRIFT_SHARE = 0.035
ARM_BRAKE_X = 6.0
REACH_LEG_SHARE = 0.45
#: The walk's own beat, Hz at the robot's scale, and its drive (`se2_gaits.WALK_ON`, and the walk's row in gait_base.lisp): the
#: drive that asks the speed it is to go at. A calmer beat falls out of a leap and over a hole (findings/stride.md).
STRIDE_HZ, STRIDE_DRIVE = 1.15, 0.90
#: What of a step's offset short of the capture point a sole lands that rolls from its heel to its ball, and the rock's
#: amplitude from which it rolls so (`stride.lands`).
LAND_SHARE, ROLLED = 0.75, 0.6
BLEED_WL_X = 10.0

#: Non-weight-bearing arm snag clamp share, quadratic lag knee, ESO threshold above gearbox drag, and recovery.
ARM_SNAG_SHARE = 0.14
SNAG_SIGMA_SHARE = 0.15
SNAG_ESO_WL_X = 3.0
SNAG_RECOVER_WL_X = 0.5
TOUCH_SCALE_X = 0.5
TOUCH_WEIGHT_SHARE = 0.011

#: Nominal twist command Froude speed and turn shares (`_twist_gait`).
BACK_V_SHARE = 0.125
STRAFE_V_SHARE = 0.18
SLOPE_V_SHARE = 0.20
CIRCLE_W_SHARE = 0.125
