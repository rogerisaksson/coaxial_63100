"""The robot's errand's words to it: a word told once, a turn in place toward its way while off it."""
import functools
import math

from machine import libm


#: Lateral CPG pelvis-sway cross-track deadband on straight legs, m.
_SWAY_M = 0.032
#: Half-blend rotational stopping-lead share exiting spin-in-place into a forward walk.
_SPIN_LEAD = 0.5
#: Personal-space influence span beyond `figure.WIDE_HALF` for harmonic dipole corner swirl, m, and fuzzy corridor parameters.
_SWIRL_SPAN_M = 0.35
_SWIRL_HORIZON_S, _SWIRL_REF_SPEED, _MOVE_MIN_M_S, _STERN_BIAS, _GLIDE_CAP_SHARE = 1.0, 0.8, 0.05, 0.35, 0.5
_FUZZY_SWAY_CAP_M, _FUZZY_SWAY_GAIN, _FUZZY_CONE_CAP, _FUZZY_CONE_GAIN = 0.14, 0.24, 0.25, 0.35


def tell(g, gym, heard_fn, cmd):
    """`cmd` as the errand's word to the robot, once: the same twist again would restart its gait."""
    se2 = _mods()[3]
    tw = cmd.get('twist')
    if tw is not None and tw[0] <= 0.0 and tw[1] == 0.0 and tw[2] == 0.0:
        g['_steer_spin'] = g['_steer_arc'] = False
    governing = bool(g.get('_twist_active')) and g.get('active_entry') in se2.SE2
    treading = tw == (0.0, 0.0, 0.0) and g.get('active_entry') == 'place' and se2.doing(g) not in ('brake', 'stand')
    if g.get('asked') != tw or treading or (tw is not None and not governing and g.get('governed') != tw and se2.doing(g) != 'brake'):
        heard_fn(g, gym, dict(cmd, _errand_cmd=True))


@functools.cache
def _mods():
    """What `steer` reads, imported at its first call and not looked up again each pass."""
    from machine.senses import edge
    from machine.law import latent, modal, se2
    from machine.way import route
    return edge, latent, modal, se2, route


@functools.cache
def _swirl_mods():
    """Modules and `dipole-swirl-gain` read by `swirl`, cached once on first walk pass."""
    from machine.body import figure
    from machine.eyes import classes, voxels
    from machine.way import affordance, obstacles
    gain = float(obstacles.laws()['clothoid']['dipole-swirl-gain'])
    return affordance, classes, figure, voxels, gain


def _dipole(t, at, ahead_at, figure, footprint, gain: float) -> float:
    """1/m the robot's way bows round thing `t`'s nearest corner, the robot at `at` and its way's direction `ahead_at`;
    none abreast of the corner or past `_SWIRL_SPAN_M`. A thing that moves is taken where the robot meets it, its stern's side
    the cheaper."""
    (px, pz), (ux, uz) = at, ahead_at
    nx, nz = uz, -ux
    c, axes, h = footprint(t)
    vx, vz = (float(t[7][0]), float(t[7][1])) if (len(t) > 7 and len(t[7]) >= 2) else (0.0, 0.0)
    spd_t = math.hypot(vx, vz)
    tau_c = min(_SWIRL_HORIZON_S, math.hypot(px - float(c[0]), pz - float(c[1])) / _SWIRL_REF_SPEED) if spd_t > _MOVE_MIN_M_S else 0.0
    dx, dz = px - (float(c[0]) + vx * tau_c), pz - (float(c[1]) + vz * tau_c)
    ox = float(axes[0, 0]) * dx + float(axes[0, 1]) * dz
    oz = float(axes[1, 0]) * dx + float(axes[1, 1]) * dz
    ex = ox - max(-float(h[0]), min(float(h[0]), ox))
    ez = oz - max(-float(h[1]), min(float(h[1]), oz))
    d = math.hypot(ex, ez)
    if d <= 1e-6 or d >= figure.WIDE_HALF + _SWIRL_SPAN_M:
        return 0.0
    urx = (float(axes[0, 0]) * ex + float(axes[1, 0]) * ez) / d
    urz = (float(axes[0, 1]) * ex + float(axes[1, 1]) * ez) / d
    fwd = -(urx * ux + urz * uz)
    if fwd <= 0.0:
        return 0.0
    lat = urx * nx + urz * nz
    w = max(0.0, 1.0 - max(0.0, d - figure.WIDE_HALF) / _SWIRL_SPAN_M)
    v_lat = vx * nx + vz * nz
    stern = (-math.copysign(_STERN_BIAS, v_lat) * fwd) if (spd_t > _MOVE_MIN_M_S and abs(v_lat) > 1e-6) else 0.0
    return gain * (2.0 * fwd * lat + stern) * (w * w)


def swirl(g, at, along, slot=-1):
    """Signed harmonic dipole curvature deflection (1/m) bowing smoothly around non-target furniture corners
    ahead of `at` along heading `along`, vanishing once abreast of the corner or beyond `_SWIRL_SPAN_M`."""
    things = g.get('things') or ()
    if not things:
        return 0.0
    affordance, classes, figure, voxels, gain = _swirl_mods()
    at, ahead_at, total = (float(at[0]), float(at[1])), (libm.sin(along), libm.cos(along)), 0.0
    for t in things:
        if len(t) < 4 or (len(t) > 4 and int(t[4]) == slot):
            continue
        if t[0] in classes.SHELL or t[0] in ('door', 'slope'):
            continue
        if not (float(t[1][1]) + float(t[2][1]) > voxels.STAND_M[0]
                and float(t[1][1]) - float(t[2][1]) < voxels.STAND_M[1]):
            continue
        total += _dipole(t, at, ahead_at, figure, affordance.footprint, gain)
    return max(-gain, min(gain, total))


def _away(a, b):
    """rad outside the minor arc between `a` and `b` from 0 (`0` inside it)."""
    return min(abs(a), abs(b)) * float(a * b > 0.0 or abs(a) + abs(b) > math.pi)


def _turn_lim(w: float, slack: float, aim_m: float, modal, route) -> float:
    """rad off its aim the robot walks on with before it stops to turn in place: its gait's share `w` of its arc's
    limit, the corridor's `slack` (m) widening it, the rest of a start's cone."""
    from machine.eyes import voxels
    depart = route.CONE * (1.0 + max(0.0, min(1.0, (aim_m - route.AIM_M) / route.ARC_M)))
    corridor_cone = (libm.arccos(max(0.0, 1.0 - (voxels.CELL_M + slack) / route.ARC_M))
                     if slack > 0.0 else route.CONE + 0.5 * modal.LIST_RAD)
    arc_lim = max(depart, corridor_cone) if slack > 0.0 else (route.CONE + 0.5 * modal.LIST_RAD)
    return (1.0 - w) * depart + w * arc_lim


def _pursuit(err_f: float, speed: float, bend: float, slack: float, aim_m: float, se2, route) -> float:
    """rad/s the robot's arc turns onto an aim `err_f` rad off its heading and `aim_m` m away, its way's `bend` (1/m) fed
    forward; none where its gait's own sway is all that is off."""
    from machine.way import free_floor
    lat_err = aim_m * libm.sin(err_f)
    sway_m = _SWAY_M + min(_FUZZY_SWAY_CAP_M, _FUZZY_SWAY_GAIN * slack)
    cone_db = route.CONE + min(_FUZZY_CONE_CAP, _FUZZY_CONE_GAIN * slack)
    sway_rad = float(libm.arcsin(min(1.0, sway_m / max(aim_m, 0.5))))
    err_db = math.copysign(max(0.0, abs(err_f) - sway_rad), err_f) if abs(err_f) < cone_db else err_f
    ff_wz = speed * float(bend) / se2.STEER['stance_turn']
    # the pursuit's lever no shorter than the robot's own turn carries it at its pace before it takes (its lag, twice:
    # `free_floor.ARC_LAG_S`). On its aim's 0.6 m at 1.16 m/s a heading 8 deg off told the full yaw rate, the turn it
    # got a step later threw its heading 26 deg past, the next the other way - told left and right by turns at its
    # steps' beat, it spun out at 1.3-1.9 m/s
    lever = max(aim_m, speed * 2.0 * free_floor.ARC_LAG_S, 1e-6)
    raw_wz = ff_wz + speed * 2.0 * libm.sin(err_db) / lever / se2.STEER['stance_turn']
    return (0.0 if (abs(lat_err) <= sway_m and abs(err_f) < cone_db and abs(ff_wz) <= 1e-4)
            else max(-se2.YAW_RATE, min(se2.YAW_RATE, raw_wz)))


def _twist(turn: bool, arc: bool, speed: float, vy: float, wz: float, wz_turn: float, se2):
    """The twist told: the turn in place at `wz_turn`, or the walk with its glide `vy` held to its share of a strafe, on
    its `arc` at `wz` or straight on."""
    if turn:
        return 0.0, 0.0, wz_turn
    vy_c = (0.0 if (speed <= 0.0 or vy == 0.0)
            else max(-_GLIDE_CAP_SHARE * se2.STRAFE_SPEED, min(_GLIDE_CAP_SHARE * se2.STRAFE_SPEED, float(vy))))
    return (speed, vy_c, wz) if arc else (speed, vy_c, 0.0)


def steer(g, gym, heard_fn, err, wz_dir, speed, off, *, aim_m=1.0, pushing=False, pyaw=None, bend=0.0, vy=0.0, corridor_m=0.0):
    """Turn in place toward `err` rad while misaligned with the aim/way, holding spin-in-place with
    hysteresis until aligned within `modal.LIST_RAD` (plus gyro stopping lead) before walking forward,
    and tracking continuous racing-line arcs with fuzzy lateral corridor slack `corridor_m`."""
    edge, latent, modal, se2, route = _mods()
    pyaw = float(edge.yaw(g['sense'])) if pyaw is None else float(pyaw)
    spinning = bool(g.get('_steer_spin')) or g.get('active_entry') in ('spin_left', 'spin_right')
    gain = min(1.0, float(g['st'][latent.NOW.start + latent.GAIN]))
    w = gain * float(speed > 0.0 and not spinning)
    hd = float(g['heading'])
    dyaw = w * se2.wrap_angle(hd - pyaw) if (g.get('has_heading') or g.get('_steer_arc')) else 0.0
    err_h, off_h = se2.wrap_angle(err - dyaw), se2.wrap_angle(off - dyaw)
    slack = max(0.0, float(corridor_m))
    if speed <= 0.0 or spinning:
        wzp = float(g['sense'][edge.GYRO][1])
        lead = min(modal.LIST_RAD, max(0.0, wzp * math.copysign(1.0, err_h)) * _SPIN_LEAD * se2.STAND_S) * float(speed > 0.0)
        turn = abs(err_h) > modal.LIST_RAD + lead
    else:
        enter = _turn_lim(w, slack, aim_m, modal, route)
        turn = _away(err_h, off_h) > enter or (not pushing and abs(err_h) > max(enter, 0.5 * math.pi))
    err_f = se2.wrap_angle(pyaw + err - hd)
    arc = not turn and speed > 0.0 and (not pushing or abs(err_f) > route.CONE)
    g['_steer_spin'], g['_steer_arc'] = turn, arc
    wz = _pursuit(err_f, speed, bend, slack, aim_m, se2, route)
    hold = float(not turn) * float(not arc) * float(vy == 0.0)
    g['has_heading'] = hold * float(speed > 0.0)
    g['target_heading'] = se2.wrap_angle(pyaw + err) * hold + float(g.get('target_heading', 0.0)) * (1.0 - hold)
    tell(g, gym, heard_fn, {'twist': _twist(turn, arc, speed, vy, wz, se2.YAW_RATE * wz_dir, se2)})
