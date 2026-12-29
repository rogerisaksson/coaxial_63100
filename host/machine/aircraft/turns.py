"""The quad's turn: its heading's rate inside the yaw's reach, and the rate keeping its nose on it.

    rate, change = turns.slewed(law, asked, free, lined, course, reach, dt)
    about = turns.nose_rate(rate + change / damping, frame_turn, spin, level, least)
    law['heading'] = turns.headed(law['heading'], rate, dt)        # that rate turned on
    back, right = turns.tilts(frame_turn, want, head)              # an axis asked, as the core takes it
    force, rate, change = turns.forced(law, want, dt, (w, a, k))   # the force's own direction, slewed

A heading turned faster than the yaw turns the frame leaves the nose behind, and the nose then runs past where
the heading stops: flown free the heading's rate comes to the one asked inside the yaw's reach, on a straight
free cruise no faster than the pull along the floor turns the course, and that rate's change is what the yaw's
loop is fed on. A frame leant aside turns its nose's heading with every turn about its wing: the rate asked
about its rotors' axis is the one that leaves the heading its own. The force asked of the rotors turns in the world
too, its direction slewed inside what the frame's tilt follows.
"""
import math

from machine import libm
from machine.body.figure import cross


def dot(a, b):
    """`a` along `b`, of three parts each, summed as `sum` rounds."""
    return sum((a[0] * b[0], a[1] * b[1], a[2] * b[2]))


def headed(heading, rate, dt):
    """`heading`, (cos, sin) from z toward x, turned at `rate`, rad/s, for `dt` s: by the half angle, no sine asked."""
    (c, s), half = heading, 0.5 * rate * dt
    return (((1.0 - half * half) * c - 2.0 * half * s) / (1.0 + half * half),
            (2.0 * half * c + (1.0 - half * half) * s) / (1.0 + half * half))


def forced(law, raw_want, dt, reach):
    """`law`'s force axis and its rate `dt` s on toward `raw_want`, a unit vector, inside `reach` - the most it turns at,
    rad/s, and is sped up by, rad/s^2, and its approach's slope, 1/s -: `(want, w_rate, a_rate)`."""
    most_w, most_a, slope = reach
    w_cur, w_rate = law['force'], law['rate']
    w_prev = w_rate
    e = cross(w_cur, raw_want)
    e_norm = math.sqrt(dot(e, e))
    theta = libm.arctan2(e_norm, dot(w_cur, raw_want))
    dt_safe = max(dt, 1e-9)
    w_mag = min(most_w, slope * theta, math.sqrt(2.0 * most_a * theta), theta / dt_safe)
    size = max(e_norm, 1e-9)
    dw = [w_mag * (e[k] / size) - w_rate[k] for k in range(3)]
    dw_norm = math.sqrt(dot(dw, dw))
    sc_a = min(1.0, most_a * dt / max(dw_norm, 1e-9))
    law['rate'] = w_rate = [w_rate[k] + dw[k] * sc_a for k in range(3)]
    a_rate = [(w_rate[k] - w_prev[k]) / max(dt, 1e-6) for k in range(3)]
    d_rot = cross(w_rate, w_cur)
    w_next = [w_cur[k] + d_rot[k] * dt for k in range(3)]
    w_norm = math.sqrt(dot(w_next, w_next))
    has_w = float(w_norm > 1e-12)
    inv_w = has_w / max(w_norm, 1e-12)
    law['force'] = want = [x * inv_w + (1.0 - has_w) * w_cur[k] for k, x in enumerate(w_next)]
    return want, w_rate, a_rate


def righted(up, most_w):
    """The seconds a force axis `up` of the way up (its cosine off up) takes back up at `most_w`, rad/s: a brake's lead."""
    return libm.arccos(max(-1.0, min(1.0, up))) / most_w


def stopping(axis, spin_p, sp_norm, brake):
    """Where `axis`, a unit vector turning at `spin_p` (`sp_norm` its size), rad/s, stops braked at `brake`, rad/s^2."""
    h_st = min(1.0, 0.25 * sp_norm * sp_norm / brake)
    c_st = (1.0 - h_st * h_st) / (1.0 + h_st * h_st)
    s_st = 2.0 * h_st / ((1.0 + h_st * h_st) * max(sp_norm, 1e-9))
    u_sp = cross(spin_p, axis)
    return [c_st * axis[k] + s_st * u_sp[k] for k in range(3)]


def slewed(law, asked, free, lined, course, reach, dt):
    """(the heading's rate, rad/s, its change inside `reach`, rad/s^2): `free` (1) come to `asked` inside
    `reach`, `lined` (1) no faster than `course`, rad/s; with a home (`free` 0) the rate asked itself. The
    law's own rate (`law['turn']`) turned on."""
    asked += lined * (max(-course, min(course, asked)) - asked)
    was = law['turn']
    law['turn'] = rate = free * (was + max(-reach * dt, min(reach * dt, asked - was))) + (1.0 - free) * asked
    return rate, max(-reach, min(reach, (rate - was) / max(dt, 1e-9)))


def nose_rate(ask, turn, spin, level, least):
    """The rate about the rotors' axis, rad/s, for the nose's heading to turn `ask` rad/s, the frame's axes in
    the world `turn` by rows and its rates about them `spin`: `level` (1) the heading's own turn less what the
    frame's turn about its wing gives the nose - the wing off level -, over the axis's stand, `least` of it
    at the least; else the heading's turn along the axis."""
    wing, axis, nose = turn[1][0], turn[1][1], turn[1][2]
    return (level * (ask * (1.0 - nose * nose) - float(spin[0]) * wing) / max(axis, least)
            + (1.0 - level) * ask * axis)


def tilts(turn, want, head):
    """The axis `want` in the level frame of the heading the core holds, `head` - none held yet, both none, the frame's
    nose along the floor -: its tilt back and to the right, the two angles of one turn."""
    held = float(head[0] * head[0] + head[1] * head[1] > 0.0)
    ahead = max(math.hypot(turn[2][2], turn[0][2]), 1e-9)
    head = tuple(held * h + (1.0 - held) * own / ahead
                 for h, own in zip(head, (turn[2][2], turn[0][2])))
    there = (want[0] * head[0] - want[2] * head[1], want[1], want[0] * head[1] + want[2] * head[0])
    flat = math.hypot(there[0], there[2])
    arc = math.atan2(flat, there[1]) / max(flat, 1e-9)
    return -there[2] * arc, there[0] * arc
