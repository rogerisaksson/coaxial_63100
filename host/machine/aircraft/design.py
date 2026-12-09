"""Structural, aerodynamic and flight-law design ratios for `machine.aircraft` meta-compilation.

Shared by `machine.aircraft.compile`, `machine.aircraft.polars`, and `machine.aircraft.airframes`
so stock tube ODs, composite inertia geometry ratios, arena envelope factors and flight-law tuning
numbers live in one place.
"""

#: Main-rotor hover tip Mach number for a 550-class 3D helicopter, descent force share, PWM K cap.
HELI_TIP_MACH = 0.65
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

#: Pull-table voltage grid and bisection solver parameters (`aircraft.compile._pull_cfg`).
PULL_V_MIN_SHARE = 0.6
PULL_V_MAX_SHARE = 1.1
PULL_V_MAX_MARGIN_V = 0.5
PULL_V_STEP_V = 0.5
PULL_CHARGES = 41
PULL_HALVINGS = 40
PULL_OVERSPEED_X = 3.0

#: Ornithopter MuJoCo collision-hull ratios (`aircraft.compile._orni_mjcf`).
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

#: Governor, oscillator, aerokin, wingborne, aerobat, MPC, contact and gimbal ratios (`aircraft.compile`).
IDLE_HOVER_DIV_SQ = 6.0
GOV_3G_QUANTUM = 5.0
OSC_ORNI_PITCH_SHARE = 0.125
OSC_AERO_STALL_SHARE = 0.6
AEROKIN_FORCE_A_SHARE = 2.0 / 3.0
AEROKIN_FORCE_W_X = 0.8
AEROKIN_PACE_S = 1.0
AEROKIN_KEEP = 0.2
MPC_POINTS = 2
MPC_TOUCH_G = 2.5
MPC_BRYSON_HALF = 0.5
CONTACT_SOLREF_STEPS = 5.0
SKID_PEN_SHARE = 0.05
TAIL_PEN_SHARE = 0.08
GRIP_PEN_SHARE = 0.02
WING_TAIL_UP = 0.4
WING_RUN_G = 1.2
WING_CLIMB_V = 1.3
WING_RUN_EASE = 0.15
WING_WHOLE_BAND = (0.4, 0.6)
WING_TOUCH_DIV = 8.0
AEROBAT_FAST_STALL_SHARE = 0.8
AEROBAT_GUST_FLOOR_X = 1.5
AEROBAT_PUSH_RATE_S = 0.01
AEROBAT_PUSH_CYCLES = 5.0
GIMBAL_LOOK_X = 1.1
GIMBAL_LEAN_X = 0.35
ARCSEC_PER_DEG = 3600.0
