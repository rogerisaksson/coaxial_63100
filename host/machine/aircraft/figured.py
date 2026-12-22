"""A quad's figure flown to its reference attitude: paced flips and rolls, both axes asked back.

The reference starts where the frame is - or, row on row, where the figure before left its own - and turns about
the frame's wing and nose by the row's turns, paced at rest at both ends (`aerobatics.paced`): the rates asked
are its own and a pull on what the frame lies off it, about both axes, so a roll still turning when a flip
begins is drained (`asked`). Under them the least collective that leaves the rotors off idle the difference the
rate loop asks (`floor`): at the weight's thrust a rotor drops 4 N before idle, and every snap of a cube ran out
of torque there.
"""
import math

from machine import libm
from machine.aircraft import aerobatics, quad

#: The rotors' arms summed about the wing (their z) and the nose (their x), m.
_ARMS = (sum(abs(z) for _x, z in quad.ROTOR_AT), sum(abs(x) for x, _z in quad.ROTOR_AT))


def _spun(r, a, ang):
    """`r` turned `ang` rad about the world's unit axis `a`."""
    c, s = libm.cos(ang), libm.sin(ang)
    k, (x, y, z) = 1.0 - c, a
    m0 = (c + k * x * x, k * x * y - s * z, k * x * z + s * y)
    m1 = (k * y * x + s * z, c + k * y * y, k * y * z - s * x)
    m2 = (k * z * x - s * y, k * z * y + s * x, c + k * z * z)

    def col(j):
        """The turned frame's column `j`."""
        return (m0[0] * r[0][j] + m0[1] * r[1][j] + m0[2] * r[2][j], m1[0] * r[0][j] + m1[1] * r[1][j] + m1[2] * r[2][j],
                m2[0] * r[0][j] + m2[1] * r[1][j] + m2[2] * r[2][j])
    c0, c1, c2 = col(0), col(1), col(2)
    return [[c0[0], c1[0], c2[0]], [c0[1], c1[1], c2[1]], [c0[2], c1[2], c2[2]]]


def _axes(ref, vel, least, way):
    """(the flip's axis, the roll's), world: on a row asking its `way` (1), across the frame's way and along it where
    it goes past `least` m/s - a flip less than none the top forward on every leg: the quad's yaw lags its way round
    a turnaround, and about its wing a flip came off the line as a back flip on one leg and about a skewed axis on
    the next -, else the reference's own wing and nose (a tossed quad drifting sideways turns about its own)."""
    vx, vz = float(vel[0]), float(vel[2])
    fast = libm.hypot(vx, vz)
    n = max(fast, least)
    path = ((vz / n, 0.0, -vx / n), (vx / n, 0.0, vz / n))
    own = ((ref[0][0], ref[1][0], ref[2][0]), (ref[0][2], ref[1][2], ref[2][2]))
    return (own, path)[int((way >= 0.5) * (fast >= least))]


def _miss(r, ref):
    """The turn, rad, about the frame's own axes from `r` to `ref`: the skew part of r' ref."""
    def m(i, j):
        """r' ref at (i, j)."""
        return r[0][i] * ref[0][j] + r[1][i] * ref[1][j] + r[2][i] * ref[2][j]
    return 0.5 * (m(2, 1) - m(1, 2)), 0.5 * (m(0, 2) - m(2, 0)), 0.5 * (m(1, 0) - m(0, 1))


def asked(law, row, turn, vel, dt, *, loop, least):
    """(the rates asked about the wing and the nose, rad/s) of a figure row flown to its reference, none off one;
    `loop` (TURN_K, TURN_D) on its miss and acceleration lead, the reference kept in `law['figure']` - none off a
    figure, so a figure after another goes on from its reference's end and one after any other row from where the
    frame is -, about its way's axes where the row asks them past `least` m/s (`_axes`)."""
    flip, roll = float(row['flip']), float(row['roll'])
    on = max(float(flip != 0.0), float(roll != 0.0))
    was = law.get('figure')
    start = (was, [list(map(float, turn[0])), list(map(float, turn[1])), list(map(float, turn[2]))])[int(was is None)]
    thr, span = float(row.get('through', -1.0)), max(float(row.get('span', 1.0)), 1e-6)
    told = float(thr >= 0.0)
    xm = min(1.0, max(0.0, thr + 0.5 * dt / span))
    x1 = min(1.0, max(0.0, thr + dt / span))
    pace_m = told * aerobatics.paced(xm) + (1.0 - told)
    lead = told * (aerobatics.paced(x1) + aerobatics.accel(x1) / (span * loop[1])) + (1.0 - told)
    over, about = _axes(start, vel, least, float(row.get('way', 0.0)))
    ref = _spun(_spun(start, over, math.tau * flip * pace_m * dt), about, math.tau * roll * pace_m * dt)
    law['figure'] = (None, ref)[int(on)]
    miss = _miss(turn, start)
    wf, wr = math.tau * flip * lead, math.tau * roll * lead
    w = (over[0] * wf + about[0] * wr, over[1] * wf + about[1] * wr, over[2] * wf + about[2] * wr)
    wing = turn[0][0] * w[0] + turn[1][0] * w[1] + turn[2][0] * w[2]
    nose = turn[0][2] * w[0] + turn[1][2] * w[1] + turn[2][2] * w[2]
    gain = loop[0] / loop[1]
    return -on * (wing + gain * miss[0]), -on * (nose + gain * miss[2])


def floor(spin, asked_rates, damping, reach, up):
    """The least pull, m/s^2, leaving the rotors off idle the difference the rate loop asks of them about the wing
    and the nose (`damping` on the rate's miss about each), no more than `reach`, by `up`, the share of the rotors'
    axis pointing up: a pull asked on a frame upside down pushes it at the floor - at 7 g a cube of 0.3 s halves
    struck it."""
    arm_wing, arm_nose = _ARMS
    apart = (quad.INERTIA[0] * damping[0] * abs(asked_rates[0] - float(spin[0])) / arm_wing
             + quad.INERTIA[2] * damping[1] * abs(asked_rates[1] - float(spin[2])) / arm_nose)
    return max(0.0, up) * min(reach, len(quad.ROTOR_AT) * (quad.K_THRUST * quad.IDLE_RAD_S * quad.IDLE_RAD_S + apart) / quad.MASS_KG)
