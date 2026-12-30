"""A guard's slab, one even plate over what lies under it: its outline, its cells.

    slab = Slab((shell, hard, room), x, (top, foot), mid, half, form)    # over the points `shell`, `room` off `hard`
    points = slab.skinned(yy, about, off)               # the points `off` over it
    corners, triangles = slab.latticed(cy, ca, tall, wide)      # its honeycomb's bars
"""
import math

from coaxial.graphics import thin_plate
from machine.body.guards import SKIN_M

#: A guard's outline is a superellipse of AROUND corners - a box of the power POWER unless its
#: row tells its own, its taper and its tilt (`machine.body.guards.shape`) -, and what fills it
#: is laid in RINGS rings on the surface: a fan from its middle cut over a thigh's hollows and
#: hid its cells. A hexagon is FILL of its cell's pitch across its flats.
AROUND, RINGS, FILL = 32, 6, 0.685
#: What lies under a guard is sought anew over its plate as it lies so far, PASSES times at the most: a plate further out reaches
#: further aside. An outline is nowhere narrower than SHARP of its half width.
PASSES, SHARP = 8, 0.25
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

    """A guard's slab, one even plate over what lies under it (`thin_plate`): from a height down to another (`ends`), `half` deg
    either side of `mid` about the axis, a box its corners round, tapered and slanted as `form` (power, taper, tilt) has it.
    `under` is what it covers: the points of the shell it lies on, the mechanism's, and the room it leaves those, m."""

    def __init__(self, under, x, ends, mid, half, form):
        np = self._outlined(x, ends, mid, half, form)
        tilt = form[2]
        self.slant = math.tan(math.radians(tilt)) * float(self._cylindric(under[0])[:, 2].max())    # its middle line's rise a radian round
        self.tall = self.yh + abs(self.slant) * self.wide
        shell, hard, room = self._cylindric(under[0]), self._cylindric(under[1]), under[2]
        away, aside, met = hard + (0.0, 0.0, room), hard[:, 2] * np.sin(hard[:, 1]), np.zeros(len(hard), bool)
        for _ in range(PASSES):
            y, way, reach = np.vstack([shell[self._within(shell[:, 0], shell[:, 1])], away[met]]).T
            self.lain = thin_plate.over((y - self.ym) / self.tall, way / self.wide, reach, (self.tall, self.wide * float(reach.max())))
            more = ~met & self._within(hard[:, 0], hard[:, 1]) & self._within(hard[:, 0], self._bearing(aside))
            if not more.any():
                break
            met |= more
        self.radius = float(self.reached(np.array([self.ym]), np.array([self.am]))[0]) + SKIN_M

    def _outlined(self, x, ends, mid, half, form):
        """The slab's outline, level and over nothing yet; numpy."""
        from coaxial.model.blocks import numpy as np
        self.np, self.x, self.aside = np, x, 0.0                              # the upright it is laid round, aside of the trunk's or limb's
        self.am, self.ah = math.radians(mid), math.radians(half)
        self.ym, self.yh = (ends[0] + ends[1]) / 2.0, (ends[0] - ends[1]) / 2.0
        self.power, self.taper = form[:2]
        t = np.arange(AROUND) * (2.0 * math.pi / AROUND)
        self.u, self.v = (np.sign(f(t)) * np.abs(f(t)) ** (2.0 / self.power) for f in (np.cos, np.sin))     # its corners round
        self.wide, self.tall, self.slant = self.ah * (1.0 + abs(self.taper)), self.yh, 0.0
        return np

    def _cylindric(self, points):
        """(height, way round from its middle, rad, how far from the axis) of those of `points` its box may lie over."""
        np = self.np
        points = points[np.abs(points[:, 1] - self.ym) <= self.tall]
        out = self.x * points[:, 0] - self.aside
        way = (np.arctan2(points[:, 2], out) - self.am + math.pi) % (2.0 * math.pi) - math.pi
        rows = np.stack([points[:, 1], way, np.hypot(out, points[:, 2])], 1)
        return rows[np.abs(way) <= self.wide]

    def _within(self, y, way):
        """Which of the heights `y` and ways round `way` from its middle lie in its outline (`bent`)."""
        np = self.np
        v = (y - self.ym - self.slant * way) / self.yh
        u = way / (self.ah * np.maximum(1.0 + self.taper * v, SHARP))
        return np.abs(u) ** self.power + np.abs(v) ** self.power <= 1.0

    def _bearing(self, aside):
        """How far round from its middle the plate as it lies now stands `aside` of its middle's normal, m: a part beside its rim
        is passed by, not over - a guard between two horns that stand ahead of it bent up over both."""
        np = self.np
        way = np.linspace(-self.wide, self.wide, thin_plate.CELLS)
        out = self.reached(np.full(len(way), self.ym), self.am + way) * np.sin(way)
        return np.interp(aside, np.maximum.accumulate(out), way, left=-math.pi, right=math.pi)

    def reached(self, yy, about):
        """How far from the axis its surface is at the heights `yy` and the angles `about`, m."""
        way = (about - self.am + math.pi) % (2.0 * math.pi) - math.pi
        return thin_plate.at(self.lain, (yy - self.ym) / self.tall, way / self.wide)

    def bent(self, my, hy, ha, uu, vv):
        """(heights, angles) of the outline's (`uu`, `vv`) about (`my`, am), `hy` and `ha` its half sizes."""
        wide = ha * (1.0 + self.taper * vv)
        return my + hy * vv + self.slant * wide * uu, self.am + wide * uu

    def skinned(self, yy, about, off=SKIN_M):
        """The points `off` over the surface at the heights `yy` and the angles `about`."""
        np, r = self.np, self.reached(yy, about) + off
        return np.stack([self.x * (self.aside + r * np.cos(about)), yy, r * np.sin(about)], 1)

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


class Flat(Slab):

    """A slab that lies flat over what is under it, square to its middle's way out: a name's plate, printed lying."""

    def __init__(self, under, x, ends, mid, half, form):
        np = self._outlined(x, ends, mid, half, form)
        y, way, reach = np.vstack([self._cylindric(under[0]), self._cylindric(under[1]) + (0.0, 0.0, under[2])]).T
        on, (v, u) = self._within(y, way), thin_plate.spread()
        far = float((reach[on] * np.cos(way[on])).max())
        self.lain, self.radius = thin_plate.through(v, u, far / np.cos(u * self.wide)), far + SKIN_M


class Cup(Slab):

    """A slab domed as a cup (`cup`: `machine.body.guards.CUP`), round an upright of its own: the form told, moved out until all of it clears
    what is under it. How far out its middle stands over its rim runs out gently above where that is most and rounds off under it."""

    def __init__(self, under, x, cup):
        (aside, up), (tall, wide) = cup['at'], (0.5 * cup['tall_m'], 0.5 * cup['wide_m'])
        far, v, u = 0.0, *thin_plate.spread()
        for _ in range(PASSES):
            np = self._outlined(x, (up + tall, up - tall), 90.0 - cup['toe_deg'],
                                math.degrees(math.atan2(wide, far or 2.0 * wide)), (cup['power'], 0.0))
            self.aside = aside
            y, way, reach = self._cylindric(under[1]).T
            on = self._within(y, way)
            high = self._domed(cup, (y[on] - up) / tall, way[on] / self.wide)
            far = float((reach[on] * np.cos(way[on]) + under[2] - cup['deep_m'] * high).max())
        self.lain = thin_plate.through(v, u, (far + cup['deep_m'] * self._domed(cup, v, u)) / np.cos(u * self.wide))
        self.radius = far + cup['deep_m'] + SKIN_M

    def _domed(self, cup, v, u):
        """How far out the cup is at the shares (`v`, `u`) of its half sizes, 1 where it is most, `low` under its middle, 0 at its rim."""
        np = self.np
        over = v + cup['low']
        rise = over / np.where(over > 0.0, 1.0 + cup['low'], 1.0 - cup['low'])
        off = np.minimum(np.hypot(u, rise), 1.0)
        return (1.0 - off * off) ** np.interp(rise / np.maximum(off, 1e-9), (-1.0, 1.0), cup['ends'])


class Arc(Slab):

    """A slab over nothing, bent evenly `around` its axis, m: a plate that stands by itself, `tall` and `wide`, behind the axis; `form` its
    outline's power and taper."""

    def __init__(self, tall, wide, around, form):
        self._outlined(1.0, (tall / 2.0, -tall / 2.0), -90.0, math.degrees(wide / 2.0 / around), form)
        v, u = thin_plate.spread()
        self.lain, self.radius = thin_plate.through(v, u, 0.0 * u + around), around
