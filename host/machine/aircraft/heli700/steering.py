"""The 700's cyclic for the moments its frame is to have, against its head's own way."""
import math

from machine.aircraft.heli700.airframe import ACROSS, AGAINST, BENDS_NM, K_CYC, held_back
from machine.aircraft.helicopter.kit import travel


def steered(tau, turned, spin, w, *, lift, gives):
    """The cyclic (about x, about z) for the moments `tau`, N m, on the frame at motor speed `w`."""
    whole, hold = K_CYC * w * w, (w * (AGAINST * spin[0] + ACROSS * spin[2]), w * (AGAINST * spin[2] - ACROSS * spin[0]))
    x = max(-held_back(lift, w), tau[0] + w * (AGAINST * turned[0] + ACROSS * turned[1]) - hold[0])
    z = tau[1] + w * (AGAINST * turned[1] - ACROSS * turned[0]) - hold[1]
    bent = max(1.0, math.sqrt(x * x + z * z) / BENDS_NM)
    x, z = (x / bent + hold[0]) / whole, (z / bent + hold[1]) / whole
    over = max(1.0, math.sqrt(x * x + z * z))
    return travel(x / over, gives[0]), travel(z / over, gives[1])
