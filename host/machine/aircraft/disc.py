"""A collective rotor by its craft's own numbers: its air, its thrust, its lean over the floor.

    disc = Disc(inflow_j0, pitch_per_rad, inflow_floor, tip_r, wake_m_s, k_thrust)      # once, off its airframe
    disc.v0(w), disc.edge(m_s, w), disc.thrust(coll, along, m_s, w)                     # at `w` rad/s of its motor
    clear = cleared(hull, radius=.., up_m=.., tail_m=.., half_m=.., stands_m=.., skim_m=..)
    clear.tan(h, v, inverted, skim, fore)                                               # the most it may lean, a tangent

Each beside its twin for the compiled laws (`v0_np(disc, w)`, `edge_np`, `tan_np(clear, ..)`): the same steps on numpy's
arrays, to the bit, a function a compiled step calls by its name.
"""
import math
from typing import NamedTuple

#: What a craft keeps between its lowest point and the floor, m, and how far ahead it looks at the rate it sinks, s.
MARGIN_M, LOOK_S = 0.025, 0.15


class Disc(NamedTuple):

    """What a disc's air is reckoned by: its advance ratio of no thrust and that a rad/s of its motor over the still air's, its
    edgewise lift's most, its tips' m a radian of its motor, the wake's own speed, m/s, its thrust a (rad/s)^2, N."""

    j0: float
    per_rad: float
    floor: float
    tip_r: float
    wake_m_s: float
    k_thrust: float

    def v0(self, w_m):
        """Zero-thrust axial climb speed at full collective (`coll = 1`), m/s."""
        return self.j0 * max(1.0, self.per_rad * abs(w_m))

    def edge(self, v_horiz, w_m):
        """Translational edgewise lift factor at horizontal airspeed `v_horiz`."""
        return 1.0 + (1.0 - self.floor) * min(self.floor, v_horiz / max(abs(w_m) * self.tip_r, self.wake_m_s))

    def thrust(self, coll, along, v_horiz, w_m):
        """Main-rotor axial thrust, N, for collective `coll`, axial airspeed `along` and edgewise `v_horiz`."""
        c_eff = max(-1.0, min(1.0, coll - along / self.v0(w_m)))
        return self.k_thrust * w_m * w_m * c_eff * self.edge(v_horiz, w_m)


class Clear(NamedTuple):

    """How a helicopter stands over the floor, m: its fin's reach aft, how far that is under it upright and inverted, its disc's rim
    from its middle and the cosine and sine of how far over the disc's plane that lies, its disc's radius, what it stands on, and
    how deep a row that skims asks its blades' tips."""

    fin_reach: float
    fin_up: float
    fin_inv: float
    rim: float
    rim_c: float
    rim_s: float
    radius: float
    stands: float
    skim: float

    def tan(self, h, v, inv, skim=0.0, fore=1.0):
        """Maximum safe tilt tangent keeping both main rotor disc and tail fin above the floor - the disc's rim `skim` in it as
        far as the row skims, and then the fin by how much of the tilt lies `fore` and aft, which is what lowers it."""
        y_cg = max(0.0, h + min(0.0, v) * LOOK_S) + self.stands
        fin_drop = self.fin_up + inv * (self.fin_inv - self.fin_up)
        margin, reach = MARGIN_M - skim * (MARGIN_M + self.skim), self.fin_reach * (1.0 - skim * (1.0 - fore))
        # the rim's lowest where the disc is leant: the hub over the middle upright, under it inverted
        over = y_cg - margin
        q = max(0.0, min(1.0, over / self.rim))
        free = float(over >= self.radius + inv * (self.rim - self.radius))
        sin_disc = max(free, min(1.0, q * self.rim_c + (1.0 - 2.0 * inv) * math.sqrt(1.0 - q * q) * self.rim_s))
        sin_fin = max(0.0, min(1.0, (y_cg - fin_drop - MARGIN_M) / max(reach, 1e-6)))
        sin_c = min(sin_disc, sin_fin)
        return sin_c / math.sqrt(max(1.0 - sin_c * sin_c, 1e-12))


def v0_np(disc, w_m):
    """`Disc.v0`."""
    import numpy as np
    return disc.j0 * np.maximum(1.0, disc.per_rad * np.abs(w_m))


def edge_np(disc, vh, w_m):
    """`Disc.edge`."""
    import numpy as np
    return 1.0 + (1.0 - disc.floor) * np.minimum(disc.floor, vh / np.maximum(np.abs(w_m) * disc.tip_r, disc.wake_m_s))


def tan_np(clear, h, v, inv, skim, fore):
    """`Clear.tan`."""
    import numpy as np
    y_cg = np.maximum(0.0, h + np.minimum(0.0, v) * LOOK_S) + clear.stands
    fin_drop = clear.fin_up + inv * (clear.fin_inv - clear.fin_up)
    margin, reach = MARGIN_M - skim * (MARGIN_M + clear.skim), clear.fin_reach * (1.0 - skim * (1.0 - fore))
    over = y_cg - margin
    q = np.clip(over / clear.rim, 0.0, 1.0)
    free = np.where(over >= clear.radius + inv * (clear.rim - clear.radius), 1.0, 0.0)
    sin_disc = np.maximum(free, np.minimum(1.0, q * clear.rim_c + (1.0 - 2.0 * inv) * np.sqrt(1.0 - q * q) * clear.rim_s))
    sin_fin = np.clip((y_cg - fin_drop - MARGIN_M) / np.maximum(reach, 1e-6), 0.0, 1.0)
    sin_c = np.minimum(sin_disc, sin_fin)
    return sin_c / np.sqrt(np.maximum(1.0 - sin_c * sin_c, 1e-12))


def cleared(hull, *, radius, up_m, tail_m, half_m, stands_m, skim_m):
    """The `Clear` of a helicopter whose `hull` is laid in shares of its rotor's `radius` (`compile.part('mujoco')`): its disc `up_m` over
    its middle and `half_m` thick to either side, its tail rotor `tail_m` behind."""
    tip = up_m + half_m
    rim = math.hypot(radius, tip)
    return Clear(tail_m + hull['fin_size'][2] * radius, (hull['fin_size'][1] - hull['fin_y']) * radius,
                 (hull['fin_size'][1] + hull['fin_y']) * radius, rim, radius / rim, tip / rim, radius, stands_m, skim_m)
