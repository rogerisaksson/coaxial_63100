"""A straight free cruise (`home = 0`): whether a row flies one, and the heading's rate onto its way."""
import math

from machine import libm
from machine.aircraft import compile as aircraft_compile

_AK = aircraft_compile.part('aerokin')

#: Coordinated turn-out heading alignment constants.
FREE_ALIGN_KP, FREE_ALIGN_DT_CAP, FREE_ALIGN_V_MIN = (
    _AK['free_align_kp'], _AK['free_align_dt_cap'], _AK['free_align_v_min'])


def lined(row, vel):
    """1 on a straight free cruise (`home = 0`, past FREE_ALIGN_V_MIN, no slide, roll or flip), else 0."""
    vh = libm.hypot(float(vel[0]), float(vel[2]))
    return ((1.0 - row['home']) * float(abs(row.get('slide', 0.0)) < 1e-6)
            * float(row['speed'] > FREE_ALIGN_V_MIN) * float(vh > FREE_ALIGN_V_MIN)
            * float(row.get('roll', 0.0) == 0.0) * float(row.get('flip', 0.0) == 0.0))


def free_align_rate(heading, row, vel, dt):
    """Coordinated heading alignment rate toward ground velocity on straight free cruise (`home = 0`)."""
    share = lined(row, vel) * float(abs(row.get('turn', 0.0)) < 1e-6)
    v_err = (libm.arctan2(float(vel[0]), float(vel[2])) - libm.arctan2(heading[1], heading[0]) + math.pi) % math.tau - math.pi
    return min(FREE_ALIGN_KP, FREE_ALIGN_DT_CAP / max(dt, 1e-6)) * share * v_err
