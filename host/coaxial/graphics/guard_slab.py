"""A guard's slab on the surface under it: its outline, its cells; on a hoop, one even plate.

    slab = Slab(at, x, (top, foot), mid, half, form)    # on the surface `at(y, about)` (`guards._reach`)
    points = slab.skinned(yy, about, off)               # the points `off` over it
    corners, triangles = slab.latticed(cy, ca, tall, wide)      # its honeycomb's bars
"""
import math

from machine.body.guards import SKIN_M

#: A guard's outline is a superellipse of AROUND corners - a box of the power POWER unless its
#: row tells its own, its taper and its tilt (`machine.body.guards.shape`) -, and what fills it
#: is laid in RINGS rings on the surface: a fan from its middle cut over a thigh's hollows and
#: hid its cells. A hexagon is FILL of its cell's pitch across its flats; a plate that spans what
#: it covers is told at SPANS heights.
AROUND, RINGS, FILL, SPANS = 32, 6, 0.685, 24
_FAN = ((0, 1, 2), (0, 2, 3), (0, 3, 5), (3, 4, 5))


def banded():
    """The triangles between two outlines of AROUND corners, the first's before the second's."""
    from coaxial.model.blocks import numpy as np
    k = np.arange(AROUND)
    return np.vstack([np.stack([k, k + AROUND, (k + 1) % AROUND], 1),
                      np.stack([(k + 1) % AROUND, k + AROUND, (k + 1) % AROUND + AROUND], 1)])


def ways(np):
    """The six ways from a hexagon's middle to its corners, rad."""
    return np.arange(6) * (math.pi / 3.0)


class Slab:

    """A guard's slab on the surface `at` (`guards._reach`'s), from a height down to another (`ends`), `half` deg either side of
    `mid` about the axis: a box its corners round, tapered and slanted as `form` (power, taper, tilt) has it; one that
    `spans`, an even plate over it (`reached`)."""

    def __init__(self, at, x, ends, mid, half, form, spans=False):
        from coaxial.model.blocks import numpy as np
        self.np, self.at, self.x, self.spans = np, at, x, spans
        self.am, self.ah = math.radians(mid), math.radians(half)
        self.ym, self.yh = (ends[0] + ends[1]) / 2.0, (ends[0] - ends[1]) / 2.0
        self.radius = float(self.reached(np.array([self.ym]), np.array([self.am]))[0]) + SKIN_M
        self.power, self.taper, tilt = form
        self.slant = math.tan(math.radians(tilt)) * self.radius               # its middle line's rise a radian round, m
        t = np.arange(AROUND) * (2.0 * math.pi / AROUND)
        self.u, self.v = (np.sign(f(t)) * np.abs(f(t)) ** (2.0 / self.power) for f in (np.cos, np.sin))     # its corners round

    def reached(self, yy, about):
        """How far from the axis the slab's surface is at the heights `yy` and the angles `about`. A guard clipped on a hoop
        `spans`: each way round, the least that is nowhere under the surface at SPANS heights from its foot to its top and
        bends one way alone. Laid row by row over the mechanism a back's guard bulged at the boards' bay, sank 40 mm and
        rose again at the neck's foot."""
        if not self.spans:
            return self.at(yy, about)
        np, k = self.np, self.np.arange(SPANS)[:, None]
        first, last = np.triu_indices(SPANS, 1)
        told = np.stack([self.at(np.full(len(about), self.ym + self.yh * (2.0 * i / (SPANS - 1) - 1.0)), about) for i in range(SPANS)])
        t = np.clip(0.5 * ((yy - self.ym) / self.yh + 1.0), 0.0, 1.0) * (SPANS - 1)
        a, b = k[first], k[last]
        line = told[first] + (told[last] - told[first]) * (t - a) / (b - a)          # each chord, where it passes over t
        return np.where((a <= t) & (t <= b), line, 0.0).max(axis=0)

    def bent(self, my, hy, ha, uu, vv):
        """(heights, angles) of the outline's (`uu`, `vv`) about (`my`, am), `hy` and `ha` its half sizes."""
        wide = ha * (1.0 + self.taper * vv)
        return my + hy * vv + self.slant * wide * uu, self.am + wide * uu

    def skinned(self, yy, about, off=SKIN_M):
        """The points `off` over the surface at the heights `yy` and the angles `about`."""
        np, r = self.np, self.reached(yy, about) + off
        return np.stack([self.x * r * np.cos(about), yy, r * np.sin(about)], 1)

    def hexed(self, cy, ca, tall, wide, off=SKIN_M):
        """Each hexagon's corners about (`cy`, `ca`), one up: `tall` to it, `wide` to a corner aside, m."""
        np, turn = self.np, ways(self.np)
        return self.skinned((cy[:, None] + tall * np.cos(turn)).ravel(), (ca[:, None] + wide / self.radius * np.sin(turn)).ravel(), off)

    def hexes(self, cy, ca, tall, wide, off):
        """Hexagons (`hexed`), filled."""
        np = self.np
        return self.hexed(cy, ca, tall, wide, off), (
            6 * np.arange(len(cy))[:, None, None] + np.array(_FAN)[None]).reshape(-1, 3)

    def ringed(self, my, hy, ha, off, inner):
        """A band between two outlines of the box about (`my`, am): `hy`, `ha` and `inner`'s."""
        iy, jy, ja = inner
        return self.np.vstack([self.skinned(*self.bent(my, hy, ha, self.u, self.v), off),
                               self.skinned(*self.bent(iy, jy, ja, self.u, self.v), off)]), banded()

    def filled(self, my, hy, ha, off):
        """The box about (`my`, am) filled, in RINGS rings on the surface."""
        np, k = self.np, self.np.arange(AROUND)
        s = np.arange(RINGS, 0, -1)[:, None] / RINGS
        heights, angles = self.bent(my, hy * s, ha * s, self.u, self.v)
        corners = np.vstack([self.skinned(heights.ravel(), angles.ravel(), off),
                             self.skinned(np.array([my]), np.array([self.am]), off)])
        rows = [banded() + i * AROUND for i in range(RINGS - 1)]
        return corners, np.vstack(rows + [np.stack([np.full(AROUND, RINGS * AROUND), k + (RINGS - 1) * AROUND,
                                                    (k + 1) % AROUND + (RINGS - 1) * AROUND], 1)])

    def latticed(self, cy, ca, tall, wide):
        """The open honeycomb's bars about cells (`cy`, `ca`) on the guard's face: each a hexagonal ring from its opening
        (`tall`, `wide`) out to where its neighbours' meet, black, nothing behind - the seat's net. A net, no depth: a
        dark wall or a back ring seen aside took the rim light's blue (`lit.light`), a ninth and then a twenty-fifth
        of the robot in blue."""
        np = self.np
        rings = [self.hexed(cy, ca, s * tall, s * wide).reshape(len(cy), 6, 3) for s in (1.0 / FILL, 1.0)]
        corners = np.stack(rings, 1).reshape(-1, 3)          # a cell's ring out, then in: 6 each
        k, j, c = np.arange(6), (np.arange(6) + 1) % 6, 12 * np.arange(len(cy))[:, None, None]
        tris = [np.stack([k, j, 6 + j], 1), np.stack([k, 6 + j, 6 + k], 1)]
        return corners, (c + np.vstack(tris)[None]).reshape(-1, 3)
