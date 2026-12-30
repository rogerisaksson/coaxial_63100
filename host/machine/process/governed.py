"""The robot's twist governed toward what it is asked, within its clothoid and braking envelope.

    governed.govern_twist(g, gym, dt)       # a pass: the governed twist slewed, the gait it asks heard (`gaits`)
"""
import functools
import math

from machine import libm
from machine.process import gaits, sprung


@functools.cache
def _gov_mods():
    from machine.law import rhythm, se2
    from machine.senses import touch
    from machine.way import cocoon, flight
    return rhythm, se2, touch, cocoon, flight


def _slew(val, goal, step):
    return val + max(-step, min(step, goal - val))


def _taken(g, twist, touch, now):
    """The `twist` taken at once where `now`, nothing of it left to slew."""
    if now:
        g['governed'] = twist
        g['twist'] = touch.against(g, twist)
    return True


def _left_alone(g, ae, asked, rhythm, se2, touch, *, raw_asked):
    """Whether the robot's twist is none to slew this pass, gait `ae` playing: it stands or brakes, starts walking,
    no forward or spin gait plays - a first or governed twist applied directly -, shifts aside, or matches already."""
    ax, ay, az = asked
    doing, governed = sprung.doing(g), asked != raw_asked
    if doing in ('brake', 'stand'):
        return True
    if doing == 'init_walk':
        return _taken(g, asked, touch, governed)
    if ae not in se2.SE2_GAITS:
        begins = g.get('governed') == (0.0, 0.0, 0.0) and max(abs(ax), abs(ay), abs(az)) > 0.01
        return _taken(g, (ax, ay, az), touch, governed or begins)
    if ae == 'jog':
        g['_jog_until'] = g['t'] + 0.5 * se2.BRAKE_S
    if abs(ay) > 0.01:
        return _taken(g, (ax, ay, az), touch, governed)
    vx, vy, wz = g.get('governed', (ax, ay, az))
    return (vx == ax and vy == ay and wz == az and abs(az) <= rhythm.R['still_rad_s']
            and se2.gait_for_twist(vx, vy, wz) == ae)


def _rise_kept(g, ae, rise_ae, cocoon):
    """The rise `rise_ae` the robot's entry again, `ae` put by for after it, till the robot is clear of what it rose from."""
    if not cocoon.clear_of_rise(g):
        g['_post_stunt'], g['active_entry'] = ae, rise_ae


def _slew_spin(wz, wz_goal, wind, unwind, dt):
    """`wz` a pass on toward `wz_goal`, rad/s: slowed at `unwind` (rad/s^2), through none, then wound up at `wind`."""
    if wz * (wz_goal - wz) >= 0.0:
        return _slew(wz, wz_goal, (unwind if abs(wz_goal) < abs(wz) else wind) * dt)
    step_0 = min(abs(wz), unwind * dt)
    rem_dt = max(0.0, dt - step_0 / max(unwind, 1e-9))
    wz_mid = wz - math.copysign(step_0, wz)
    return _slew(wz_mid, wz_goal, wind * rem_dt) if abs(wz_mid) <= 1e-12 else wz_mid


def _slewed(g, ae, asked, dt, rhythm, se2):
    """The governed twist a pass on toward `asked`: its speed within the walk's brake and pace at the grip the robot's soles
    hold, its spin let go first where the robot is fast, its walk kept till it spins slowly enough to turn on the spot."""
    ax, ay, az = asked
    vx, vy, wz = g.get('governed', (ax, ay, az))
    still_wz = rhythm.R['still_rad_s']
    grip, vel = g['grip_prior'], g['est']['vel']
    prior = max(min(float(grip[0]), float(grip[1])), 1e-6)
    held = g.get('held', grip)
    mu = min(1.0, max(0.25, min(float(held[0]), float(held[1])) / prior))
    a_brake = se2.WALK_SPEED * se2.WALK_HZ * mu
    a_accel, dwz_wind = 2.0 * a_brake, 2.0 * se2.WALK_HZ * se2.YAW_RATE * mu
    h = float(g['heading'])
    vxp = max(0.0, float(vel[0]) * libm.sin(h) + float(vel[2]) * libm.cos(h))
    fast = abs(az) > still_wz and (vx > se2.MARCH_FROM or ae == 'jog' or g.get('_jog_until', 0.0) > g['t'])
    vx_goal = min(se2.WALK_SPEED, ax) if (fast or (ax > se2.WALK_SPEED and abs(wz) > still_wz)) else ax
    if (vx_goal <= rhythm.R['spin_still_m_s'] and abs(az) > still_wz
            and ae not in ('spin_left', 'spin_right') and vxp > rhythm.R['spin_fast_m_s']):
        vx_goal = rhythm.R['spin_still_m_s'] + rhythm.R['edge_m_s']
    a_vx = (a_accel if ax == 0.0 and abs(az) > still_wz else a_brake) if vx_goal < vx else a_accel
    return (_slew(vx, vx_goal, a_vx * dt), _slew(vy, ay, a_accel * dt),
            _slew_spin(wz, 0.0 if fast else az, dwz_wind, 2.0 * dwz_wind, dt))


def gait_for(ae, twist, az, still_wz, se2, *, fresh):
    """The gait the governed `twist` asks, `ae` playing and `az` (rad/s) asked: a turn's kept as it unwinds, and begun before
    its spin is fast enough to tell; one `fresh`, begun within the last step, kept with no turn asked too: the turn an aim's
    pursuit asks crosses the border of its gait with the robot's sway, and let go at each crossing its gait was a turn's and
    a walk's by turns, under 0.1 s each 62 times over 48 errands. A walk's gait is held against no turn asked: held a step,
    the robot was off its way, 1.5 s later in bed round its corner and once with its toes on its frame."""
    vx, vy, wz = twist
    own = 0.0 if ae not in gaits.TURN_GAITS else -1.0 if ae.endswith('right') else 1.0
    asks = abs(az) > still_wz
    if own and asks and wz * az < 0.0:
        return ae
    wz_box = math.copysign(max(abs(wz), still_wz + 1e-4), az if asks else own) if own and (asks or fresh) else wz
    return se2.gait_for_twist(vx, vy, wz_box)


def _fresh(g, ae, se2):
    """Whether the robot's gait `ae` was begun within the last step (`g['_gait_since']`, laid as it changes)."""
    if g.get('_gait_since', (None, 0.0))[0] != ae:
        g['_gait_since'] = (ae, g['t'])
    return 0.0 <= g['t'] - g['_gait_since'][1] < 0.5 / se2.WALK_HZ


def _gait_heard(g, gym, target):
    """Gait `target` said to the robot where its gym has one."""
    cached = g.get('_gym_by')
    if cached is None or cached[0] is not gym or cached[1] != len(gym):
        cached = g['_gym_by'] = (gym, len(gym), {e[0]: e for e in gym})
    by = cached[2]
    if target in by:
        gaits.heard_say(g, gym, by[target])


def govern_twist(g, gym, dt):
    """Step the robot's governed twist toward `asked` within its clothoid and braking envelope across
    forward and spin gaits (`se2.SE2_GAITS`), switching gait polytopes without zero-crossing chatter."""
    if not g.get('_twist_active') or g.get('_jump_until', 0.0) > g['t']:
        return
    rhythm, se2, touch, cocoon, flight = _gov_mods()
    if gaits.in_stunt_transient(g):
        return
    rise_ae = g['active_entry'] if g.get('_post_stunt') is not None and sprung.doing(g) not in se2.RISE_OF else None
    if rise_ae is not None:
        g['active_entry'] = g.pop('_post_stunt')
    ae, raw_asked = g.get('active_entry'), g.get('asked', (0.0, 0.0, 0.0))
    fresh, asked = _fresh(g, ae, se2), flight.paced(g, cocoon.governed(g, raw_asked))
    alone = _left_alone(g, ae, asked, rhythm, se2, touch, raw_asked=raw_asked)
    if alone and rise_ae is not None:
        _rise_kept(g, ae, rise_ae, cocoon)
    if alone:
        return
    g['governed'] = twist = _slewed(g, ae, asked, dt, rhythm, se2)
    g['twist'] = touch.against(g, twist)
    target = gait_for(ae, twist, asked[2], rhythm.R['still_rad_s'], se2, fresh=fresh)
    if target is not None and target != ae:
        _gait_heard(g, gym, target)
    if rise_ae is not None and g.get('active_entry') not in se2.STUNT_MODES:
        _rise_kept(g, g.get('active_entry'), rise_ae, cocoon)
