"""What a rotor's wash takes up off the ground and throws into its blades.

    many = grit.grains(wash_m_s, up_m, radius_m, upright)     # grains a second, over bare ground
    pa = grit.GRIT * blade_m_s                                # how hard a large one knocks there, a metre off
"""
import math

#: The wash along the ground: how fast over what it was in its disc, over how many of that one's radii up it is half as fast (hovering rotors' wall jets, 1.5 a
#: radius up and 0.6 eight up); from what m/s on grains hop in it (Bagnold's); how many come up into the blades a second by its speed's cube over that, how high
#: its disc stands when it is a third of them, radii, how loud a large one knocks there, Pa a metre off by the blades' m/s, and how many of them lie in grass, a
#: share: assumed.
JET, JET_UP, HOPS_M_S, GRAINS, RISES, GRIT, TURF = 1.6, 5.0, 4.5, 2.0, 0.45, 1.0 / 50.0, 0.15


def grains(wash, up_m, radius_m, upright):
    """How many grains a second a rotor of `radius_m` whose disc stands `up_m` over bare ground, its axis so far `upright`, has thrown into its blades by
    its `wash`."""
    radii = up_m / radius_m
    goes = JET * abs(wash) * upright * upright * 0.5 ** (radii / JET_UP)
    return GRAINS * goes * max(0.0, goes * goes - HOPS_M_S * HOPS_M_S) * math.exp(-(radii / RISES) ** 2)
