"""The robot's errand's words to it: a word told once, a turn in place toward its way while off it."""
import functools
import math

from machine import libm


#: Lateral CPG pelvis-sway cross-track deadband on straight legs, m.
_SWAY_M = 0.032
#: Half-blend rotational stopping-lead share exiting spin-in-place into a forward walk.
_SPIN_LEAD = 0.5


def tell(g, gym, heard_fn, cmd):
    """`cmd` as the errand's word to the robot, once: the same twist again would restart its gait."""
    se2 = _mods()[3]
    tw = cmd.get('twist')
    if tw is not None and tw[0] <= 0.0 and tw[1] == 0.0 and tw[2] == 0.0:
        g['_steer_spin'] = g['_steer_arc'] = False
    governing = bool(g.get('_twist_active')) and g.get('active_entry') in se2._SE2
    if g.get('asked') != tw or (tw is not None and not governing and g.get('governed') != tw and se2.doing(g) != 'brake'):
        heard_fn(g, gym, dict(cmd, _errand_cmd=True))


@functools.cache
def _mods():
    """What `steer` reads, imported at its first call and not looked up again each pass."""
    from machine.senses import edge
    from machine.law import latent, modal, se2
    from machine.way import route
    return edge, latent, modal, se2, route


def _away(a, b):
    """rad outside the minor arc between `a` and `b` from 0 (`0` inside it)."""
    return min(abs(a), abs(b)) * float(a * b > 0.0 or abs(a) + abs(b) > math.pi)


def steer(g, gym, heard_fn, err, wz_dir, speed, off, aim_m=1.0, pushing=False, pyaw=None):
    """Turn in place toward `err` rad while misaligned with the aim/way, holding spin-in-place with
    hysteresis until aligned within `modal.LIST_RAD` before walking forward (`_steer_spin`), and
    measuring walking alignment from steady `g['heading']` (`_steer_arc`, `has_heading`) rather than
    CPG-oscillating pelvis yaw; within the walking cone, track pure pursuit with a sway deadband so
    straight legs do not chatter across `still_rad_s`."""
    edge, latent, modal, se2, route = _mods()
    pyaw = float(edge.yaw(g['sense'])) if pyaw is None else float(pyaw)
    spinning = bool(g.get('_steer_spin')) or g.get('active_entry') in ('spin_left', 'spin_right')
    gain = min(1.0, float(g['st'][latent.NOW.start + latent.GAIN]))
    w = gain * float(speed > 0.0 and not spinning)
    hd = float(g['heading'])
    dyaw = w * se2.wrap_angle(hd - pyaw) if (g.get('has_heading') or g.get('_steer_arc')) else 0.0
    err_h, off_h = se2.wrap_angle(err - dyaw), se2.wrap_angle(off - dyaw)
    if speed <= 0.0 or spinning:
        wzp = float(g['sense'][edge.GYRO][1])
        lead = min(modal.LIST_RAD, max(0.0, wzp * math.copysign(1.0, err_h)) * _SPIN_LEAD * se2.STAND_S) * float(speed > 0.0)
        turn = abs(err_h) > modal.LIST_RAD + lead
    else:
        depart = route.CONE * (1.0 + max(0.0, min(1.0, (aim_m - route.AIM_M) / route.ARC_M)))
        enter = (1.0 - w) * depart + w * (route.CONE + 0.5 * modal.LIST_RAD)
        turn = _away(err_h, off_h) > enter or (not pushing and abs(err_h) > max(enter, 0.5 * math.pi))
    arc = not turn and speed > 0.0 and not pushing
    g['_steer_spin'], g['_steer_arc'] = turn, arc
    err_f = se2.wrap_angle(pyaw + err - hd)
    lat_err = aim_m * libm.sin(err_f)
    sway_rad = float(libm.arcsin(min(1.0, _SWAY_M / max(aim_m, 0.5))))
    err_db = math.copysign(max(0.0, abs(err_f) - sway_rad), err_f) if abs(err_f) < route.CONE else err_f
    raw_wz = speed * 2.0 * libm.sin(err_db) / max(aim_m, 1e-6) / se2.STEER['stance_turn']
    wz = 0.0 if (abs(lat_err) <= _SWAY_M and abs(err_f) < route.CONE) else max(-se2.YAW_RATE, min(se2.YAW_RATE, raw_wz))
    hold = float(not turn) * float(not arc)
    g['has_heading'] = hold * float(speed > 0.0)
    g['target_heading'] = se2.wrap_angle(pyaw + err) * hold + float(g.get('target_heading', 0.0)) * (1.0 - hold)
    tw = (0.0, 0.0, se2.YAW_RATE * wz_dir) if turn else ((speed, 0.0, wz) if arc else (speed, 0.0, 0.0))
    tell(g, gym, heard_fn, {'twist': tw})
