"""The crafts' drive as the compiler lays it: the world's step, the hover and the pull's table.
"""
import math

from machine.aircraft import design as _d
from machine.body import mechatronics
from machine.solver import drivetrain


def world_step_s(inv):
    """The world's step, s, decimated from the inverter's switching carrier (`solver.drivetrain`)."""
    return drivetrain.control_rates(inv['pwm_hz'])[1]


def hovering(qc, can_j, prop_j, rot_nm, q_kt, g):
    """The quadcopter hovering: its rotors' speed (rad/s) and how long they take to it at the rotor's
    torque (s) - solved here once, for its blocks and its parts alike."""
    w_hover = math.sqrt(float(qc['mass_kg']) * g / (float(qc['rotors']) * q_kt))
    spin_s = round(math.sqrt(0.5) * math.pi * (can_j + prop_j) * w_hover / rot_nm, 2)
    return w_hover, spin_s


def pull_config(qc, mot, inv, fp, can_j, prop_j, w_hover):
    vf = mechatronics.v_frac(inv)
    v_min = round(float(fp['series']) * float(fp['cell_v'][0][1]) * _d.PULL_V_MIN_SHARE)
    v_max = math.ceil(float(inv['volts']) * _d.PULL_V_MAX_SHARE + _d.PULL_V_MAX_MARGIN_V)
    w_nl = _d.PULL_OVERSPEED_X * drivetrain.noload_rad_s(v_max, mot['pole_pairs'], mot['flux_vs'])
    return {'rotors': int(qc['rotors']), 'can_j': can_j, 'prop_j': prop_j,
            'r': float(mot['ohm']), 'lq': float(mot['lq_h']),
            'lam': float(mot['flux_vs']), 'pairs': float(mot['pole_pairs']), 'b': float(mot['viscous_nms']),
            'i_max': float(inv['flight_amps']), 'i_wep': float(inv['wep_amps']), 'v_frac': vf,
            'volts': (float(v_min), float(v_max), _d.PULL_V_STEP_V), 'charges': _d.PULL_CHARGES,
            'over_rad_s': float(round(w_nl, -3)), 'over_x': _d.PULL_OVERSPEED_X, 'halvings': _d.PULL_HALVINGS,
            'w_slew_rad_s': float(round(math.sqrt(2.0) * w_hover, -2))}
