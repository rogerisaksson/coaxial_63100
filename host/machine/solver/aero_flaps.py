"""A hingeless blade's bending as it turns: its first swing, and what air, pull and turning bend it by.

    one = aero_flaps.bent(aero_flaps.Blade(0.043, 0.0065, 0.042, 0.427, 0.043, 2, 5.6), 351.0, (1.225, 70e9, 1550.0, 75.0))
    one['stiff'], one['eighth'], ...                      # what a plant steps its blades by (`aircraft.heliquad.blades`)
"""
import math
from typing import NamedTuple

#: How many slices a blade's length and its section's half round are summed in.
SLICES = 200


class Blade(NamedTuple):

    """A blade as it is bought: its chord, how deep its section is, where its bolt and its tip are off its hub's middle,
    m, its weight, kg, how many a rotor has, and its section's lift a radian."""

    chord: float
    deep: float
    root: float
    tip: float
    kg: float
    blades: int
    slope: float


def shape(x):
    """(how far off a beam held at 0 stands at `x` under an even load, its slope and its bend there)."""
    return x * x * (6.0 - 4.0 * x + x * x) / 3.0, 4.0 * x - 4.0 * x * x + 4.0 / 3.0 * x * x * x, 4.0 * (1.0 - x) * (1.0 - x)


def _half(x):
    """Half a NACA four-digit section's depth at `x` of its chord, of that depth.
    known(the NACA four-digit thickness)"""
    return 5.0 * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x * x + 0.2843 * x * x * x - 0.1015 * x * x * x * x)


def stiffness(blade, made_of):
    """What a `blade` holds against its bending, N m^2."""
    modulus, solid, foam = made_of
    spots = [s * s * (3.0 - 2.0 * s) for s in (k / SLICES for k in range(SLICES + 1))]                   # the closer the nearer either edge, where it bends most
    points = [(blade.chord * x, blade.deep * _half(x)) for x in spots]
    area = sum((x - was) * (low + y) for (was, low), (x, y) in zip(points, points[1:]))
    rounds = [(math.hypot(x - was, y - low), 0.5 * (low + y)) for (was, low), (x, y) in zip(points, points[1:])]
    share = (blade.kg / (area * (blade.tip - blade.root)) - foam) / (solid - foam)
    skin = share * area / (2.0 * sum(long for long, _y in rounds))
    offs = [(long, max(0.0, y - 0.5 * skin)) for long, y in rounds]
    return modulus * 2.0 * skin * sum(long * off * off for long, off in offs)


def bent(blade, turns, air):
    """{what a rotor of such `blade`s bends by, turning at `turns` rad/s}, `air` its density, kg/m^3."""
    rho, *made_of = air
    long, along = blade.tip - blade.root, blade.kg / (blade.tip - blade.root)
    rows = []
    for k in range(SLICES):
        x = (k + 0.5) / SLICES
        rows.append((blade.root + long * x, *shape(x)))
    d, q = long / SLICES, 0.5 * rho * blade.chord * blade.slope

    def summed(of):
        return d * sum(of(*row) for row in rows)
    square = blade.tip * blade.tip
    mass = along * summed(lambda r, f, s, b: f * f)
    held = stiffness(blade, made_of) * summed(lambda r, f, s, b: b * b) / (long * long * long * long)
    flung = 0.5 * along * summed(lambda r, f, s, b: (square - r * r) * s * s) / (long * long)
    pulls = summed(lambda r, f, s, b: r * r)
    return {'stiff': held / (mass * turns * turns), 'flung': flung / mass - 1.0, 'eighth': q * summed(lambda r, f, s, b: r * f * f) / mass,
            'gyro': along * summed(lambda r, f, s, b: r * f) / mass, 'swung': q * summed(lambda r, f, s, b: r * r * f) / mass,
            'near': q * summed(lambda r, f, s, b: f) / mass, 'mid': q * summed(lambda r, f, s, b: r * f) / mass, 'coned': q * summed(lambda r, f, s, b: r * s * f) / (long * mass),
            'j': along * summed(lambda r, f, s, b: r * r), 'held': q * summed(lambda r, f, s, b: r * r * r), 'slowed': q * summed(lambda r, f, s, b: r * r * f),
            'far': q * summed(lambda r, f, s, b: r), 'wide': q * pulls, 'cone': q * summed(lambda r, f, s, b: r * r * s) / long,
            'tilts': 0.5 * summed(lambda r, f, s, b: r * r * (s / long + f / r)) / pulls, 'blades': blade.blades}
