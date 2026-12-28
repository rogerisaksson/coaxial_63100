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


#: What the steering is at, one of four: the robot goes straight on, goes on an arc, stops to turn in place, turns in place.
GOES, ARCS, STOPS, TURNS = 'goes', 'arcs', 'stops', 'turns'


def tell(g, gym, heard_fn, cmd):
    """`cmd` as the errand's word to the robot, once: the same twist again would restart its gait. A stop told lets the
    steering go (GOES)."""
    se2 = _mods()[3]
    tw = cmd.get('twist')
    if tw is not None and tw[0] <= 0.0 and tw[1] == 0.0 and tw[2] == 0.0:
        g['_steer'] = GOES
    governing = bool(g.get('_twist_active')) and g.get('active_entry') in se2.SE2
    # a tread, gone in or still to come after the brake it was said in: held back there, a stop was never heard, and the
    # robot trod on its dock 16 s
    treading = tw == (0.0, 0.0, 0.0) and g.get('active_entry') == 'place'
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
    affordance, _classes, figure, _voxels, gain = _swirl_mods()
    at, ahead_at, total = (float(at[0]), float(at[1])), (libm.sin(along), libm.cos(along)), 0.0
    for t in _swirled(things, slot):
        total += _dipole(t, at, ahead_at, figure, affordance.footprint, gain)
    return max(-gain, min(gain, total))


#: The things last sifted for the swirl (`_swirled`): those things, the errand's slot, the ones a way bows round.
_SWIRLED: list = [None, None, ()]


def _swirled(things, slot):
    """Those of `things` the robot's way bows round, in their order: none of its errand's `slot`, of its room's shell,
    a door or a slope, nor out of its standing band - sifted once a look, not each pass of a straight leg (the robot's
    things are the same list from one look to the next)."""
    if _SWIRLED[0] is not things or _SWIRLED[1] != slot:
        _affordance, classes, _figure, voxels, _gain = _swirl_mods()
        _SWIRLED[:] = things, slot, [
            t for t in things
            if len(t) >= 4 and not (len(t) > 4 and int(t[4]) == slot)
            and t[0] not in classes.SHELL and t[0] not in ('door', 'slope')
            and float(t[1][1]) + float(t[2][1]) > voxels.STAND_M[0]
            and float(t[1][1]) - float(t[2][1]) < voxels.STAND_M[1]]
    return _SWIRLED[2]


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


def arc_pace(err: float, aim_m: float, pace: float, turn: float) -> float:
    """m/s the robot goes at the most, no more than `pace`, where its walk's `turn` (rad/s) rounds the pursuit's circle
    onto an aim `err` rad off its heading: the circle's bend 2 sin(err) / lever, its lever the pursuit's own at that
    pace (`_pursuit`: the aim's `aim_m`, no shorter than the turn's lag carries the robot), an aim abeam or behind the
    robot on the tightest, the half turn's. Faster, the told turn is at its most and the robot walks a wider circle
    than the one told, past its aim."""
    from machine.way import free_floor
    lever = max(aim_m, pace * 2.0 * free_floor.ARC_LAG_S)
    return min(pace, turn * lever / max(2.0 * libm.sin(min(abs(err), 0.5 * math.pi)), 1e-9))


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
    # an aim behind the robot bends its arc as one abeam does, the tightest: by its sine alone the turn told died away
    # toward a half turn
    bent = math.copysign(libm.sin(min(abs(err_db), 0.5 * math.pi)), err_db)
    raw_wz = ff_wz + speed * 2.0 * bent / lever / se2.STEER['stance_turn']
    return (0.0 if (abs(lat_err) <= sway_m and abs(err_f) < cone_db and abs(ff_wz) <= 1e-4)
            else max(-se2.YAW_RATE, min(se2.YAW_RATE, raw_wz)))


@functools.cache
def _turned_rad_s() -> float:
    """rad/s the turn told from which the robot's gait is a turn's, not its walk's (`se2`'s gaits' boxes)."""
    from machine.law import rhythm
    return float(rhythm.R['still_rad_s'])


def _twist(now, speed: float, vy: float, wz: float, wz_turn: float, se2):
    """The twist told as the steering stands `now`: a stop where it stops to turn; the turn in place at `wz_turn`; else the
    walk with its glide `vy` held to its share of a strafe, on its arc at `wz` or straight on. The glide is the walk's own
    vernier: none is told with a turn's gait. Set off beside its dock on an arc at its turn's most with the glide (0.12,
    -0.245, -0.7), the robot was heard a strafe, ran to 1.0 m/s in a second and fell."""
    if now in (STOPS, TURNS):
        return 0.0, 0.0, wz_turn * float(now == TURNS)
    wz = wz if now == ARCS else 0.0
    vy_c = (0.0 if (speed <= 0.0 or vy == 0.0 or abs(wz) >= _turned_rad_s())
            else max(-_GLIDE_CAP_SHARE * se2.STRAFE_SPEED, min(_GLIDE_CAP_SHARE * se2.STRAFE_SPEED, float(vy))))
    return speed, vy_c, wz


def turning(err: float, err_h: float, off_h: float, wzp: float, *, speed: float, spinning: bool, w: float, slack: float,
            aim_m: float, pushing: bool, clear: bool) -> bool:
    """Whether the robot turns in place, turning at `wzp` rad/s: stood or `spinning`, till its aim, `err` rad off its body, is
    within its list and its turn's stopping lead; walking, begun where no arc onto its aim is `clear` and its aim and its
    way (`err_h`, `off_h` rad off the heading it holds) are both past its cone (`_turn_lim`), or its aim past a quarter
    turn - and only where its body would not end it at once. Begun by the heading held and ended by the body's, the two up
    to 0.4 rad apart at a walk, it was told a turn and an arc by turns, a pass each, 43 times over 48 errands."""
    _edge, _latent, modal, se2, route = _mods()
    lead = min(modal.LIST_RAD, max(0.0, wzp * math.copysign(1.0, err)) * _SPIN_LEAD * se2.STAND_S) * float(speed > 0.0)
    on = abs(err) > modal.LIST_RAD + lead
    if speed <= 0.0 or spinning:
        return on
    enter = _turn_lim(w, slack, aim_m, modal, route)
    return on and not clear and (_away(err_h, off_h) > enter or (not pushing and abs(err_h) > max(enter, 0.5 * math.pi)))


def stepped(was, turn: bool, arc: bool, stopped: bool):
    """What the steering is at after a pass, `was` before it: `turn`, a turn in place is wanted (`turning`); `arc`, an arc
    onto its aim where none is; `stopped`, the robot is settled and its rhythm still. A turn in place is come to through
    a stop alone, and a stop and a turn are left only as the turn is wanted no more (tests/walked_steer_kit.py). Kept in
    two flags, a turn's and an arc's, with the turn told as soon as it was wanted, the steering told an arc at 7.27 s of
    an exit, a turn in place at 7.77 s going 1.2 m/s, an arc again at 9.38 s, an arc the other way at 10.04 s and a stand
    at 10.50 s - the rhythm never still between, and the robot fell. Told from a stand by its table's row, the rhythm
    still fading, it fell there still. Waited on for soles alike half a stride's period besides (`dock.even`), each turn
    after a leg came 1 to 1.5 s later: told to lie in a bed behind it the robot lay 6 s later, past its check's time."""
    if not turn:
        return ARCS if arc else GOES
    return TURNS if was == TURNS or stopped else STOPS


def at(g):
    """What the steering is at: turning where the robot's gait is a turn in place already, whoever told it."""
    return TURNS if g.get('active_entry') in ('spin_left', 'spin_right') else g.get('_steer', GOES)


def _stopped(g) -> bool:
    """Whether the robot is settled and its rhythm still, what an errand's standing phases go on by."""
    from machine.way import errand
    latent = _mods()[1]
    return float(g['st'][latent.NOW][latent.GAIN]) < 1e-6 and errand.settled_on(g) > 0.0


def steer(g, gym, heard_fn, err, wz_dir, speed, off, *, aim_m=1.0, pushing=False, pyaw=None, bend=0.0, vy=0.0, corridor_m=0.0,
          clear=False):
    """Turn in place toward `err` rad while misaligned with the aim/way, holding spin-in-place with
    hysteresis until aligned within `modal.LIST_RAD` (plus gyro stopping lead) before walking forward,
    and tracking continuous racing-line arcs with fuzzy lateral corridor slack `corridor_m`. Where an arc onto
    the aim is `clear` of the robot's things (`corridor.lazy`) no turn in place begins: the robot keeps going and
    curves onto its aim, from a stand too. An arc is told at the pace its turn rounds it (`arc_pace`). What it is at is
    one value (`at`), moved by `stepped`: a turn in place wanted while the robot goes is a stop told first."""
    edge, latent, modal, se2, route = _mods()
    pyaw = float(edge.yaw(g['sense'])) if pyaw is None else float(pyaw)
    was = at(g)
    spinning = was in (STOPS, TURNS)
    gain = min(1.0, float(g['st'][latent.NOW.start + latent.GAIN]))
    w = gain * float(speed > 0.0 and not spinning)
    hd = float(g['heading'])
    dyaw = w * se2.wrap_angle(hd - pyaw) if (g.get('has_heading') or was == ARCS) else 0.0
    err_h, off_h = se2.wrap_angle(err - dyaw), se2.wrap_angle(off - dyaw)
    slack = max(0.0, float(corridor_m))
    turn = turning(se2.wrap_angle(err), err_h, off_h, float(g['sense'][edge.GYRO][1]), speed=speed, spinning=spinning, w=w,
                   slack=slack, aim_m=aim_m, pushing=pushing, clear=clear)
    err_f = se2.wrap_angle(pyaw + err - hd)
    arc = not turn and speed > 0.0 and (not pushing or abs(err_f) > route.CONE)
    now = stepped(was, turn, arc, turn and was != TURNS and _stopped(g))
    # all but behind the robot its aim's side is its turn's way held (`wz_dir`), not its bearing's sign from pass to pass
    err_f = math.copysign(abs(err_f), wz_dir) if abs(err_f) > math.pi - modal.LIST_RAD else err_f
    speed = arc_pace(err_f, aim_m, speed, route.TURN) if now == ARCS else speed
    wz = _pursuit(err_f, speed, bend, slack, aim_m, se2, route)
    hold = float(now == GOES) * float(vy == 0.0)
    g['has_heading'] = hold * float(speed > 0.0)
    g['target_heading'] = se2.wrap_angle(pyaw + err) * hold + float(g.get('target_heading', 0.0)) * (1.0 - hold)
    tell(g, gym, heard_fn, {'twist': _twist(now, speed, vy, wz, se2.YAW_RATE * wz_dir, se2)})
    g['_steer'] = now     # after the telling: a stop told lets the steering go (`tell`), its own stop it keeps
