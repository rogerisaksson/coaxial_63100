"""A straight free cruise (`home = 0`): whether a row flies one, and the heading's rate onto its way."""
import math

from machine import libm
from machine.aircraft import aerobatics, compile as aircraft_compile

_AK, _SO3 = aircraft_compile.part('aerokin'), aircraft_compile.part('so3')

#: Coordinated turn-out heading alignment constants.
FREE_ALIGN_KP, FREE_ALIGN_V_MIN = _AK['free_align_kp'], _AK['free_align_v_min']


def lined(row, vel):
    """Smooth share in `[0, 1]` on a straight free cruise (`home = 0`, past FREE_ALIGN_V_MIN)."""
    vh = libm.hypot(float(vel[0]), float(vel[2]))
    vm = FREE_ALIGN_V_MIN
    return ((1.0 - row['home']) * (1.0 - aerobatics.ease(abs(row.get('slide', 0.0)) / _SO3['course_slide_m_s']))
            * aerobatics.ease((row['speed'] - aerobatics.BAND_LO * vm) / (aerobatics.BAND_SPAN * vm))
            * aerobatics.ease((vh - aerobatics.BAND_LO * vm) / (aerobatics.BAND_SPAN * vm))
            * float(row.get('roll', 0.0) == 0.0) * float(row.get('flip', 0.0) == 0.0))


def free_align_rate(heading, row, vel, dt):
    """Coordinated heading alignment rate toward ground velocity on straight free cruise (`home = 0`): its way off
    closed at FREE_ALIGN_KP, solved over `dt`, so a step closes what its passes do - taken in one step, the page's
    20 ms plan closed 0.8 of it where its ten 2 ms passes closed 0.57, and out of a turn leant the frame past."""
    share = lined(row, vel) * float(abs(row.get('turn', 0.0)) < 1e-6)
    v_err = (libm.arctan2(float(vel[0]), float(vel[2])) - libm.arctan2(heading[1], heading[0]) + math.pi) % math.tau - math.pi
    span = max(dt, 1e-6)
    return -libm.expm1(-FREE_ALIGN_KP * span) / span * share * v_err
