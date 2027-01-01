"""What a rotor's wash takes up off the ground and throws into its blades.

    many = grit.grains(wash_m_s, up_m, radius_m, upright)     # grains a second, over bare ground
    pa = grit.GRIT * blade_m_s                                # how hard a large one knocks there, a metre off
"""
import math

#: The wash along the ground.
JET, JET_UP, HOPS_M_S, GRAINS, RISES, GRIT, TURF = 1.6, 5.0, 4.5, 2.0, 0.45, 1.0 / 50.0, 0.15


def grains(wash, up_m, radius_m, upright):
    """How many grains a second a rotor of `radius_m` whose disc stands `up_m` over bare ground."""
    radii = up_m / radius_m
    goes = JET * abs(wash) * upright * upright * 0.5 ** (radii / JET_UP)
    return GRAINS * goes * max(0.0, goes * goes - HOPS_M_S * HOPS_M_S) * math.exp(-(radii / RISES) ** 2)
