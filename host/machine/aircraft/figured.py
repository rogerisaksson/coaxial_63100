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


def _turned(r, axis, ang):
    """`r` turned by `ang` rad about its own `axis` (0 the wing, 2 the nose)."""
    c, s = libm.cos(ang), libm.sin(ang)
    a, b = ((1, 2), (0, 1))[int(axis == 2)]
    out = [list(r[0]), list(r[1]), list(r[2])]
    out[0][a], out[0][b] = c * r[0][a] + s * r[0][b], -s * r[0][a] + c * r[0][b]
    out[1][a], out[1][b] = c * r[1][a] + s * r[1][b], -s * r[1][a] + c * r[1][b]
    out[2][a], out[2][b] = c * r[2][a] + s * r[2][b], -s * r[2][a] + c * r[2][b]
    return out


def _miss(r, ref):
    """The turn, rad, about the frame's own axes from `r` to `ref`: the skew part of r' ref."""
    def m(i, j):
        """r' ref at (i, j)."""
        return r[0][i] * ref[0][j] + r[1][i] * ref[1][j] + r[2][i] * ref[2][j]
    return 0.5 * (m(2, 1) - m(1, 2)), 0.5 * (m(0, 2) - m(2, 0)), 0.5 * (m(1, 0) - m(0, 1))


def asked(law, row, turn, dt, pull):
    """(the rates asked about the wing and the nose, rad/s) of a figure row flown to its reference, none off one;
    `pull` the gain on its miss, 1/s, the reference kept in `law['figure']` - none off a figure, so a figure after
    another goes on from its reference's end and one after any other row from where the frame is."""
    flip, roll = float(row['flip']), float(row['roll'])
    on = max(float(flip != 0.0), float(roll != 0.0))
    was = law.get('figure')
    start = (was, [list(map(float, turn[0])), list(map(float, turn[1])), list(map(float, turn[2]))])[int(was is None)]
    pace = aerobatics.paced(float(row.get('through', -1.0)))
    ref = _turned(_turned(start, 0, -math.tau * flip * pace * dt), 2, -math.tau * roll * pace * dt)
    law['figure'] = (None, ref)[int(on)]
    miss = _miss(turn, ref)
    return (on * (-math.tau * flip * pace + pull * miss[0]), on * (-math.tau * roll * pace + pull * miss[2]))


def floor(spin, asked_rates, damping, reach, up):
    """The least pull, m/s^2, leaving the rotors off idle the difference the rate loop asks of them about the wing
    and the nose (`damping` on the rate's miss about each), no more than `reach`, by `up`, the share of the rotors'
    axis pointing up: a pull asked on a frame upside down pushes it at the floor - at 7 g a cube of 0.3 s halves
    struck it."""
    arm_wing, arm_nose = _ARMS
    apart = (quad.INERTIA[0] * damping[0] * abs(asked_rates[0] - float(spin[0])) / arm_wing
             + quad.INERTIA[2] * damping[1] * abs(asked_rates[1] - float(spin[2])) / arm_nose)
    return max(0.0, up) * min(reach, len(quad.ROTOR_AT) * (quad.K_THRUST * quad.IDLE_RAD_S * quad.IDLE_RAD_S + apart) / quad.MASS_KG)
