/** drive_defaults.h - drive defaults: written by host/tools/cores/defaults.py, not by hand. */
#ifndef DRIVE_DEFAULTS_H
#define DRIVE_DEFAULTS_H

/* Default drive controller placeholders (SI) - mirrored by host SimulatedDrive.DEFAULTS. */
#define DRIVE_DEF_R_OHM            0.05f
#define DRIVE_DEF_LD_H             20e-6f
#define DRIVE_DEF_LQ_H             25e-6f
#define DRIVE_DEF_LAMBDA_VS        0.005f
#define DRIVE_DEF_POLE_PAIRS       7.0f
#define DRIVE_DEF_KP_V_PER_A       0.1f
#define DRIVE_DEF_KI_V_PER_AS      250.0f
#define DRIVE_DEF_L1               0.1f
#define DRIVE_DEF_L2_1_PER_S       100.0f
#define DRIVE_DEF_INJ_VOLTS        0.0f
#define DRIVE_DEF_INJ_PERIODS      1U
#define DRIVE_DEF_INJ_PHASE_RAD    0.0f
#define DRIVE_DEF_EPS_GAIN         0.0f
#define DRIVE_DEF_I_MAX_A          5.0f
#define DRIVE_DEF_I_TRIP_A         20.0f
#define DRIVE_DEF_V_FRAC           0.95f
#define DRIVE_DEF_SIGN             1.0f
#define DRIVE_DEF_W_LO_RAD_S       60.0f
#define DRIVE_DEF_W_HI_RAD_S       120.0f
#define DRIVE_DEF_DT_STEP_A        1.0f

/* Control timing, ambient init, and numerical safety floors. */
#define DRIVE_DEF_AMBIENT_C        25.0f
#define DRIVE_DEF_TS_S             20e-6f
#define DRIVE_DEF_TRIG_LEAD_TICKS  15U
#define DRIVE_BEMF_EPS_V           1e-6f
#define DRIVE_VMAX_CAP_V           1e9f
#define DRIVE_LAM_FLOOR_VS         1e-6f
#define DRIVE_HEX_SPAN_EPS_V       1e-9f

/* Default virtual PMSM + inverter plant parameters (drive_model.c, mirrored in drive.py). */
#define DRIVE_MODEL_DEF_SAT        0.0f
#define DRIVE_MODEL_DEF_I_SAT_A    5.0f
#define DRIVE_MODEL_DEF_J_KGM2     2e-5f
#define DRIVE_MODEL_DEF_B_NMS      1e-5f
#define DRIVE_MODEL_DEF_LOAD_NM    0.0f
#define DRIVE_MODEL_DEF_V_DT_V     0.0f
#define DRIVE_MODEL_DEF_I_KNEE_A   0.3f
#define DRIVE_MODEL_DEF_VDC_V      24.0f
#define DRIVE_MODEL_DEF_NOISE_A    0.0f
#define DRIVE_MODEL_DEF_THETA0_RAD 0.0f
#define DRIVE_MODEL_DEF_SUB        4U

/* Default 3-node Cauer junction thermal observer and dynamic PWM parameters (drive_thermal.c). */
#define DRIVE_TH_DEF_FSW_HZ        50000.0f
#define DRIVE_TH_DEF_R_DS0_OHM     0.0032f
#define DRIVE_TH_DEF_ALPHA_R       0.0042f
#define DRIVE_TH_DEF_T_REF_C       25.0f
#define DRIVE_TH_DEF_E_SW          2.5e-8f
#define DRIVE_TH_DEF_R_JC_KW       0.50f
#define DRIVE_TH_DEF_R_CS_KW       1.20f
#define DRIVE_TH_DEF_R_SB_KW       4.50f
#define DRIVE_TH_DEF_C_J_JK        0.008f
#define DRIVE_TH_DEF_C_C_JK        0.060f
#define DRIVE_TH_DEF_C_S_JK        0.800f
#define DRIVE_TH_DEF_TJ_NOM_C      125.0f
#define DRIVE_TH_DEF_TJ_MAX_C      175.0f
#define DRIVE_TH_DEF_HORIZON_S     0.025f
#define DRIVE_TH_DEF_FSW_MIN_RATIO 0.25f
#define DRIVE_TH_DEF_OMEGA_KNEE    150.0f
#define DRIVE_TH_RDSON_MIN_FACTOR  0.2f
#define DRIVE_TH_I_MAX_INIT_A      1e6f
#define DRIVE_TH_PCB_MIN_C         (-55.0f)
#define DRIVE_TH_PCB_MAX_C         300.0f
#define DRIVE_TH_DT_MIN_S          1e-7f
#define DRIVE_TH_FSW_NOM_FLOOR_HZ  1000.0f
#define DRIVE_TH_FSW_MIN_FLOOR_HZ  500.0f
#define DRIVE_TH_R_DS0_FLOOR_OHM   1e-6f
#define DRIVE_TH_R_TH_FLOOR_KW     1e-5f
#define DRIVE_TH_LEG_STILL_KW      12.0f
#define DRIVE_TH_C_TH_FLOOR_JK     1e-6f

#endif /* DRIVE_DEFAULTS_H */
