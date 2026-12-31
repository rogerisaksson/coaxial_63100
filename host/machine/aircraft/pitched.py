"""A rotor of variable pitch on its drive: its load, and the most pitch it bears before it bogs.

    head = pitched.Head(0.2, 0.8, climb, draws, drag, j, b, least)
    share = pitched.load(head, c, along, edge, w)             # what turning it takes, of its whole pitch's drag w^2, N m
    c = pitched.most(head, torque, w, along, edge)            # the most pull, of its whole pitch's, on a drive that gives `torque`

A governed rotor turns at one speed and pulls by its blades' pitch: its load goes by the pull's square, and by the work the pull does on the
air along it - climbing it costs, sinking it turns the rotor. Pitched to more than its drive holds it slows, pulls less and is asked more
pitch yet, till it stands bogged down: a head held at its whole pitch in a climb sank from 1 960 rpm to 1 210 and pulled less than its craft
weighs. So a law asks for no more than `most`: what the drive's torque holds at the speed the rotor has now, on the amps its board holds and
the volts its bus has, and what the rotor's own turning gives as it is let slow to `least` within GIVE_S. A short pull is paid for by the
turning, a long one by the drive alone, and no pull bogs it. `most_np` is the compiled laws' twin, `most`'s to the bit.
"""
import math
from typing import NamedTuple

#: In how long a rotor is let give what it turns with over its `least`, s; the least it is reckoned to draw its air at, m/s.
GIVE_S, STILL_M_S = 0.1, 0.5


class Head(NamedTuple):

    """What a rotor's load is reckoned by, all at its motor's shaft: the shares of its whole pitch's drag its blades take of themselves and
    its pull's square takes; the climb's work, 1/m (its pull's coefficient over its drag's); the air it draws standing at its whole pull, m a
    radian; that whole drag, N m s^2, its inertia, kg m^2, and its bearings' drag, N m s; and the speed it is let slow to, rad/s."""

    profile: float
    induced: float
    climb: float
    draws: float
    drag: float
    j: float
    b: float
    least: float


def head(rotor, k_thrust, radius, rho, shares, least):
    """The `Head` of a motor's `rotor` (`pull.Rotor`) whose blades, `radius` m, pull `k_thrust` w^2 at their whole pitch in air of `rho`, their drag's
    `shares` (its blades' own, its pull's): known(form: momentum theory, the air a disc draws standing)."""
    draws = math.sqrt(k_thrust / (2.0 * rho * math.pi * radius * radius))
    own, pulls = shares
    return Head(own, pulls, k_thrust / rotor.drag, draws, rotor.drag, rotor.j, rotor.b, least)


def drawn(rotor, c, along, w):
    """What is left of the pull's own load where the disc climbs `along` m/s the way it pulls: it draws less air the more it meets."""
    u = 0.5 * max(0.0, along * math.copysign(1.0, c)) / max(rotor.draws * math.sqrt(abs(c)) * abs(w), STILL_M_S)
    return math.sqrt(1.0 + u * u) - u


def load(rotor, c, along, edge, w):
    """What turning a rotor that pulls `c` of its whole pitch's takes, of that pitch's `drag` w^2, `along` m/s up its shaft and flown edge on so that it
    pulls `edge` times: under 0 the air turns it."""
    return rotor.profile + rotor.induced * c * c * drawn(rotor, c, along, w) + rotor.climb * c * edge * along / max(abs(w), 1.0)


def load_np(rotor, c, along, edge, w):
    """`load` of many at once, for the compiled laws and what a line is sought by."""
    import numpy as np
    pulls = np.maximum(rotor.draws * np.sqrt(np.abs(c)) * np.abs(w), STILL_M_S)
    u = 0.5 * np.maximum(0.0, along * np.copysign(1.0, c)) / pulls
    return rotor.profile + rotor.induced * c * c * (np.sqrt(1.0 + u * u) - u) + rotor.climb * c * edge * along / np.maximum(np.abs(w), 1.0)


def most(rotor, torque, w, along, edge):
    """The most pull, of its whole pitch's, a rotor at motor speed `w` is pitched to on a drive that gives `torque` N m, `along` m/s the way it pulls."""
    slow = max(abs(w), 1.0)
    held = (torque - rotor.b * w + rotor.j * (w - rotor.least) / GIVE_S) / (rotor.drag * slow * slow)
    half = 0.5 * rotor.climb * edge * along / slow
    return (math.sqrt(half * half + rotor.induced * max(0.0, held - rotor.profile)) - half) / rotor.induced


def most_np(rotor, torque, w, along, edge):
    """`most` for the compiled laws."""
    import numpy as np
    slow = np.maximum(np.abs(w), 1.0)
    held = (torque - rotor.b * w + rotor.j * (w - rotor.least) / GIVE_S) / (rotor.drag * slow * slow)
    half = 0.5 * rotor.climb * edge * along / slow
    return (np.sqrt(half * half + rotor.induced * np.maximum(0.0, held - rotor.profile)) - half) / rotor.induced
