"""How fast a helicopter turns itself over: its head resists, its frame weighs, its cyclic gives.

    on = tumbles.On(most, resists, inertia)           # its whole cyclic's moment, N m; what its head resists a turn by, N m a rad/s; its frame's kg m^2
    beat = tumbles.rocked(on, swing_rad, share)       # rad/s it rocks at, that far either way, on that `share` of its cyclic
    s = tumbles.over_s(on, turn_rad_s, share)         # how long half a turn over takes it from rest to rest, pirouetting besides

A blade goes its own way as a gyroscope does, and a head of them follows its frame only by its blades' stiffness: past what a whole cyclic makes good of
that no frame turns, however light. Every function is one of numbers alone.
"""
import math
from typing import NamedTuple

#: The bisection's halvings: a double's 53 bits and a guard; the longest half a turn is sought to, s; how finely it is looked at.
HALVINGS, LONGEST_S, LOOKS = 60, 30.0, 256
#: The least jerk's rate at u of its way: so many times u squared and its rest squared.
LEAST_JERK = 30.0


class On(NamedTuple):

    """What a helicopter turns itself over by: its whole cyclic's moment, N m, its head's resistance, N m a rad/s, its frame's inertia about its three
    axes, across, up and along, kg m^2."""

    most: float
    resists: float
    inertia: tuple


def rocked(on, swing_rad, share):
    """The beat, rad/s, a rocking `swing_rad` either way takes `share` of the cyclic at: its head's resistance and its frame's weight a quarter turn apart."""
    asked, weight, held = share * on.most / swing_rad, on.inertia[0], on.resists * on.resists
    return math.sqrt((math.sqrt(held * held + 4.0 * weight * weight * asked * asked) - held) / (2.0 * weight * weight))


def _asked(on, turn_rad_s, seconds):
    """The most moment, N m, half a turn over in `seconds` asks, moved by the least jerk, the frame pirouetting at `turn_rad_s` under it."""
    across, up, along = on.inertia
    most = 0.0
    for k in range(LOOKS):
        u = (k + 0.5) / LOOKS
        rate = math.pi * LEAST_JERK * u * u * (1.0 - u) * (1.0 - u) / seconds
        gathers = math.tau * LEAST_JERK * u * (1.0 - u) * (1.0 - 2.0 * u) / (seconds * seconds)
        most = max(most, math.hypot(across * gathers + on.resists * rate, (across + up - along) * turn_rad_s * rate))
    return most


def over_s(on, turn_rad_s, share):
    """How long half a turn over takes from rest to rest on `share` of the cyclic, s, the frame pirouetting at `turn_rad_s` besides (0: not)."""
    low, high = 0.0, LONGEST_S
    for _ in range(HALVINGS):
        mid = 0.5 * (low + high)
        low, high = (mid, high) if _asked(on, turn_rad_s, mid) > share * on.most else (low, mid)
    return high
