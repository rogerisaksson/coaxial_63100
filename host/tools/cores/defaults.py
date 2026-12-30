#!/usr/bin/env python3
"""Single-source defaults and C header generator for drive_defaults.h and mppi.h."""
import os
import sys
import textwrap

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if HOST not in sys.path:
    sys.path.insert(0, HOST)

from tools import REPO  # noqa: E402

DRIVE_HEADER = os.path.join(REPO, 'drive', 'inc', 'drive_defaults.h')
MPPI_HEADER = os.path.join(REPO, 'mppi', 'inc', 'mppi.h')

#: Default drive controller placeholders: `(c_macro, c_literal, py_value, sim_key, model_key)`.
DRIVE_LAW_SPEC = (
    ('DRIVE_DEF_R_OHM', '0.05f', 0.05, 'motor_r', 'r'),
    ('DRIVE_DEF_LD_H', '20e-6f', 20e-6, 'motor_ld', 'ld'),
    ('DRIVE_DEF_LQ_H', '25e-6f', 25e-6, 'motor_lq', 'lq'),
    ('DRIVE_DEF_LAMBDA_VS', '0.005f', 0.005, 'motor_lambda', 'lambda'),
    ('DRIVE_DEF_POLE_PAIRS', '7.0f', 7.0, 'motor_pole_pairs', 'pole_pairs'),
    ('DRIVE_DEF_KP_V_PER_A', '0.1f', 0.1, 'drv_kp', None),
    ('DRIVE_DEF_KI_V_PER_AS', '250.0f', 250.0, 'drv_ki', None),
    ('DRIVE_DEF_L1', '0.1f', 0.1, 'drv_l1', None),
    ('DRIVE_DEF_L2_1_PER_S', '100.0f', 100.0, 'drv_l2', None),
    ('DRIVE_DEF_INJ_VOLTS', '0.0f', 0.0, 'drv_inj_volts', None),
    ('DRIVE_DEF_INJ_PERIODS', '1U', 1.0, 'drv_inj_periods', None),
    ('DRIVE_DEF_INJ_PHASE_RAD', '0.0f', 0.0, 'drv_inj_phase', None),
    ('DRIVE_DEF_EPS_GAIN', '0.0f', 0.0, 'drv_eps_gain', None),
    ('DRIVE_DEF_I_MAX_A', '5.0f', 5.0, 'drv_i_max', None),
    ('DRIVE_DEF_I_TRIP_A', '20.0f', 20.0, None, None),
    ('DRIVE_DEF_V_FRAC', '0.95f', 0.95, 'drv_v_frac', None),
    ('DRIVE_DEF_SIGN', '1.0f', 1.0, 'drv_sign', None),
    ('DRIVE_DEF_W_LO_RAD_S', '60.0f', 60.0, 'drv_w_lo', None),
    ('DRIVE_DEF_W_HI_RAD_S', '120.0f', 120.0, 'drv_w_hi', None),
    ('DRIVE_DEF_DT_STEP_A', '1.0f', 1.0, 'drv_dt_step', None),
)

#: Uncommissioned flash-record keys (`board_cal.c`) absent from standalone `drv_new()`.
SIM_RECORD_EXTRA = {
    'drv_i_trip': 100.0,
    'drv_sigma_i': 0.0,
    'drv_trigger_ticks': 0.0,
}

#: Control timing, ambient init, and numerical safety floors for `drive/`.
DRIVE_FLOOR_SPEC = (
    ('DRIVE_DEF_AMBIENT_C', '25.0f'),
    ('DRIVE_DEF_TS_S', '20e-6f'),
    ('DRIVE_DEF_TRIG_LEAD_TICKS', '15U'),
    ('DRIVE_BEMF_EPS_V', '1e-6f'),
    ('DRIVE_VMAX_CAP_V', '1e9f'),
    ('DRIVE_LAM_FLOOR_VS', '1e-6f'),
    ('DRIVE_HEX_SPAN_EPS_V', '1e-9f'),
)

#: Virtual PMSM + inverter plant parameters (`drive_model.c`, `tools.cores.drive.MODEL_DEFAULTS`).
DRIVE_MODEL_SPEC = (
    ('DRIVE_MODEL_DEF_SAT', '0.0f', 0.0, 'sat'),
    ('DRIVE_MODEL_DEF_I_SAT_A', '5.0f', 5.0, 'i_sat'),
    ('DRIVE_MODEL_DEF_J_KGM2', '2e-5f', 2e-5, 'j'),
    ('DRIVE_MODEL_DEF_B_NMS', '1e-5f', 1e-5, 'b'),
    ('DRIVE_MODEL_DEF_LOAD_NM', '0.0f', 0.0, 'load'),
    ('DRIVE_MODEL_DEF_V_DT_V', '0.0f', 0.0, 'v_dt'),
    ('DRIVE_MODEL_DEF_I_KNEE_A', '0.3f', 0.3, 'i_knee'),
    ('DRIVE_MODEL_DEF_VDC_V', '24.0f', 24.0, 'vdc'),
    ('DRIVE_MODEL_DEF_NOISE_A', '0.0f', 0.0, 'noise'),
    ('DRIVE_MODEL_DEF_THETA0_RAD', '0.0f', 0.0, 'theta0'),
    ('DRIVE_MODEL_DEF_SUB', '4U', 4.0, 'sub'),
)

#: 3-node Cauer junction thermal observer and dynamic PWM defaults (`drive_thermal.c`).
DRIVE_THERMAL_SPEC = (
    ('DRIVE_TH_DEF_FSW_HZ', '50000.0f'),
    ('DRIVE_TH_DEF_R_DS0_OHM', '0.0032f'),
    ('DRIVE_TH_DEF_ALPHA_R', '0.0042f'),
    ('DRIVE_TH_DEF_T_REF_C', '25.0f'),
    ('DRIVE_TH_DEF_E_SW', '2.5e-8f'),
    ('DRIVE_TH_DEF_R_JC_KW', '0.50f'),
    ('DRIVE_TH_DEF_R_CS_KW', '1.20f'),
    ('DRIVE_TH_DEF_R_SB_KW', '4.50f'),
    ('DRIVE_TH_DEF_C_J_JK', '0.008f'),
    ('DRIVE_TH_DEF_C_C_JK', '0.060f'),
    ('DRIVE_TH_DEF_C_S_JK', '0.800f'),
    ('DRIVE_TH_DEF_TJ_NOM_C', '125.0f'),
    ('DRIVE_TH_DEF_TJ_MAX_C', '175.0f'),
    ('DRIVE_TH_DEF_HORIZON_S', '0.025f'),
    ('DRIVE_TH_DEF_FSW_MIN_RATIO', '0.25f'),
    ('DRIVE_TH_DEF_OMEGA_KNEE', '150.0f'),
    ('DRIVE_TH_RDSON_MIN_FACTOR', '0.2f'),
    ('DRIVE_TH_I_MAX_INIT_A', '1e6f'),
    ('DRIVE_TH_PCB_MIN_C', '(-55.0f)'),
    ('DRIVE_TH_PCB_MAX_C', '300.0f'),
    ('DRIVE_TH_DT_MIN_S', '1e-7f'),
    ('DRIVE_TH_FSW_NOM_FLOOR_HZ', '1000.0f'),
    ('DRIVE_TH_FSW_MIN_FLOOR_HZ', '500.0f'),
    ('DRIVE_TH_R_DS0_FLOOR_OHM', '1e-6f'),
    ('DRIVE_TH_R_TH_FLOOR_KW', '1e-5f'),
    ('DRIVE_TH_LEG_STILL_KW', '12.0f'),
    ('DRIVE_TH_C_TH_FLOOR_JK', '1e-6f'),
)

SIM_DRIVE_DEFAULTS = {
    **{sim_k: val for _m, _lit, val, sim_k, _mk in DRIVE_LAW_SPEC if sim_k is not None},
    **SIM_RECORD_EXTRA,
}

MODEL_DEFAULTS = {
    **{mk: val for _m, _lit, val, _sk, mk in DRIVE_LAW_SPEC if mk is not None},
    **{mk: val for _m, _lit, val, mk in DRIVE_MODEL_SPEC},
}

#: Aircraft MPPI model constant slots: `(python_key, c_enum)`.
MPPI_CONST_SPEC = (
    ('m', 'MP_MASS'), ('g', 'MP_GRAVITY'), ('kt', 'MP_K_THRUST'), ('kp', 'MP_K_PITCH'),
    ('kr', 'MP_K_ROLL'), ('ky', 'MP_K_YAW'), ('kd', 'MP_K_DRAG'), ('rho', 'MP_RHO'),
    ('area', 'MP_AREA'), ('cla', 'MP_CL_ALPHA'), ('span', 'MP_SPAN'), ('stab', 'MP_STAB'),
    ('fin', 'MP_FIN'), ('arm', 'MP_ARM'), ('wq', 'MP_WQ'), ('stall', 'MP_STALL'),
    ('blend', 'MP_BLEND'), ('cdl', 'MP_CD_LIFT'), ('j0', 'MP_J0'), ('pitch', 'MP_PITCH'),
    ('r', 'MP_PROP_R'), ('cla_a', 'MP_CL_ALPHA_A'), ('cda', 'MP_CDA'), ('area_a', 'MP_AREA_A'),
    ('cd0', 'MP_CD0'), ('cdi', 'MP_CDI'), ('share', 'MP_SHARE'), ('ix', 'MP_IX'),
    ('iy', 'MP_IY'), ('iz', 'MP_IZ'), ('kf', 'MP_K_FLOOR'), ('cf', 'MP_C_FLOOR'),
    ('side', 'MP_SIDE'), ('adisc', 'MP_A_DISC'), ('pb', 'MP_PROP_BASE'), ('pl', 'MP_PROP_LOAD'),
    ('ps', 'MP_PROP_SURF'), ('ifloor', 'MP_INFLOW_FLOOR'), ('wfloor', 'MP_WAKE_FLOOR'),
    ('touch', 'MP_TOUCH'), ('skim', 'MP_SKIM'), ('inflow_gain', 'MP_INFLOW_GAIN'),
    ('cle_gain', 'MP_CLE_GAIN'), ('slip_reg_sq', 'MP_SLIP_REG_SQ'),
    ('reserve_lim', 'MP_RESERVE_LIM'),
)

#: Aircraft MPPI cost weight slots: `(python_key, c_enum)`.
MPPI_WEIGHT_SPEC = (
    ('x', 'MW_X'), ('y', 'MW_Y'), ('z', 'MW_Z'), ('speed', 'MW_SPEED'),
    ('belly', 'MW_BELLY'), ('nose', 'MW_NOSE'), ('spin', 'MW_SPIN'), ('reserve', 'MW_RESERVE'),
    ('touch', 'MW_TOUCH'), ('crash', 'MW_CRASH'), ('ease', 'MW_EASE'), ('thrust', 'MW_THRUST'),
    ('skim', 'MW_SKIM'),
)

#: Aircraft MPPI numerical sentinels: `(c_macro, c_literal, py_value)`.
MPPI_SENTINEL_SPEC = (
    ('MPPI_POS_SLOPE', '1e12', 1e12),
    ('MPPI_V2_EPS', '1e-6', 1e-6),
    ('MPPI_SP_EPS', '1e-12', 1e-12),
    ('MPPI_LOW_INIT', '1e3', 1e3),
    ('MPPI_COST_CAP', '1e18', 1e18),
)

#: Aircraft MPPI reference row offsets: `(c_enum, explicit_val_or_None, py_offset)`.
MPPI_REF_SPEC = (
    ('MR_PLACE', 0, 0),
    ('MR_SPEED', 3, 3),
    ('MR_BELLY', 6, 6),
    ('MR_NOSE', 9, 9),
    ('MR_W_BELLY', 12, 12),
    ('MR_W_NOSE', None, 13),
    ('MR_SKIM', None, 14),
    ('MR_W_SKIM', None, 15),
    ('MR_W_HEIGHT', None, 16),
    ('MR_REF', None, 17),
)

CONSTS = tuple(py for py, _c in MPPI_CONST_SPEC)
WEIGHTS = tuple(py for py, _c in MPPI_WEIGHT_SPEC)
SENTINELS = tuple(val for _m, _lit, val in MPPI_SENTINEL_SPEC)
REF_LAYOUT = tuple(off for _c, _ev, off in MPPI_REF_SPEC)


def _defines(rows, width=26):
    return [f'#define {name:<{width}} {lit}' for name, lit in rows]


def _enum_block(tokens):
    wrapped = textwrap.wrap(', '.join(tokens), width=92)
    return ['enum {'] + ['    ' + line for line in wrapped] + ['};']


def render_drive():
    """Render `drive/inc/drive_defaults.h` with LF line endings."""
    lines = [
        '/** drive_defaults.h - drive defaults: written by host/tools/cores/defaults.py, not by hand. */',
        '#ifndef DRIVE_DEFAULTS_H',
        '#define DRIVE_DEFAULTS_H',
        '',
        '/* Default drive controller placeholders (SI) - mirrored by host SimulatedDrive.DEFAULTS. */',
        *_defines((m, lit) for m, lit, *_rest in DRIVE_LAW_SPEC),
        '',
        '/* Control timing, ambient init, and numerical safety floors. */',
        *_defines(DRIVE_FLOOR_SPEC),
        '',
        '/* Default virtual PMSM + inverter plant parameters (drive_model.c, mirrored in drive.py). */',
        *_defines((m, lit) for m, lit, *_rest in DRIVE_MODEL_SPEC),
        '',
        '/* Default 3-node Cauer junction thermal observer and dynamic PWM parameters (drive_thermal.c). */',
        *_defines(DRIVE_THERMAL_SPEC),
        '',
        '#endif /* DRIVE_DEFAULTS_H */',
        '',
    ]
    return '\n'.join(lines)


def render_mppi():
    """Render `mppi/inc/mppi.h` with LF line endings (self-contained for gcc and CUDA NVRTC)."""
    const_tokens = [c for _py, c in MPPI_CONST_SPEC] + ['MP_CONSTS']
    weight_tokens = [c for _py, c in MPPI_WEIGHT_SPEC] + ['MW_WEIGHTS']
    ref_tokens = [f'{c} = {ev}' if ev is not None else c for c, ev, _off in MPPI_REF_SPEC]
    lines = [
        '/** mppi.h - plane rollout layout: written by host/tools/cores/defaults.py, not by hand. */',
        '#ifndef MPPI_H',
        '#define MPPI_H',
        '',
        '/* Single-source rollout constants, weights, and reference row indices for CPU (gcc/ctypes)',
        ' * and CUDA (NVRTC); generated from tools.cores.defaults and consumed by machine.aircraft.se3mpc. */',
        '',
        '/* The model\'s constants, in this order (machine.aircraft.se3mpc.CONSTS). */',
        *_enum_block(const_tokens),
        '',
        '/* Branchless step ramp, numerical guards, tail-skim height sentinel, and rollout cost ceiling. */',
        *_defines(((m, lit) for m, lit, _v in MPPI_SENTINEL_SPEC), width=14),
        '',
        '/* The cost\'s weights, in this order (machine.aircraft.se3mpc.WEIGHTS); each a sum over steps. */',
        *_enum_block(weight_tokens),
        '',
        '/* A step\'s reference: place, speed, belly and nose directions and weights, tail skim and height. */',
        *_enum_block(ref_tokens),
        '',
        '#ifndef MPPI_FN',
        '#define MPPI_FN',
        '#endif',
        '',
        'MPPI_FN double mppi_plane_rollout(const double *x0, const double *u, const double *ref,',
        '                                  const double *k, const double *c, int nc, int ns,',
        '                                  const double *r, int nr, const double *weight, const double *u0,',
        '                                  int h, double dt, double w_p, const double *wind);',
        '',
        'void mppi_plane_costs(const double *x0, const double *u, const double *ref, const double *k,',
        '                      const double *c, int nc, int ns, const double *r, int nr,',
        '                      const double *weight, const double *u0, int n, int h, double dt, double w_p,',
        '                      const double *wind, double *cost);',
        '',
        '#endif /* MPPI_H */',
        '',
    ]
    return '\n'.join(lines)


def write():
    """Write `drive/inc/drive_defaults.h` and `mppi/inc/mppi.h` with LF line endings."""
    pairs = ((DRIVE_HEADER, render_drive()), (MPPI_HEADER, render_mppi()))
    for path, text in pairs:
        with open(path, 'w', encoding='utf-8', newline='\n') as handle:
            handle.write(text)
    return tuple(path for path, _t in pairs)


if __name__ == '__main__' and '--write' not in sys.argv[1:]:
    sys.exit(__doc__)
if __name__ == '__main__':
    for written in write():
        print(written)
