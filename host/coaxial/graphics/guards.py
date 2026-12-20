"""The robot's guards: honeycomb foam in rims, stood off its tubes on struts - a rider's protectors.

Inside each limb is a carbon tube a bone's girth (`machine.body.skeleton`'s runs); outside it,
where a rider wears protectors, a guard: a slab of foam, honeycomb on its face and under it -
a hexagon a cell, a groove between two -, a rim round it riveted at its corners, laid where
the limb's surface is (`surfaces`: a body's beside the figure, else the robot's own shell's),
clear of the drums and the tubes by it, and held off the tube on two struts - or clipped on a
carbon hoop round behind it where its build tells hoops, to be taken off and changed. Air shows
between a guard and
its tube and between a guard and the slats under it, and no guard closes its limb: a
shoulder's cap and one down each arm, one on a thigh's outside and one over a knee and a
shin; the trunk wears a cup a side, a sternum's and a back's over its shoulder blades, and
its hips, its seat and the small of its back none - open all the way.

    parts = guards.laid(surfaces)     # [(name, parent, offset, mesh)]: 'guard_' and its segment
                                      # surfaces {segment: (its shell's corners, the mechanism's by it)}
"""
import math

from coaxial.graphics.livery import BOLT, FOAM, FRAME, STEEL, TUBE, VOID
from coaxial.graphics.panels import LIMBS
from coaxial.graphics.shapes import joined, strut
from machine.body.guards import (AIR_M, CAP_M, CLIP_M, HOOP_M, LAYOUT, POWER, SKIN_M, SLIM, STRUT_R, STRUTS,
                                 THICK_M, held, hoops, shape, tubes)

#: A surface is told about its axis in rows ROW_M along it and SECTORS round it: a body's
#: corners stand 12-14 mm apart. Where the mechanism stands by it - a drum, a tube - the
#: surface is no nearer than AIR_M past that and a guard's foam (the robot's build's,
#: `machine.body.guards`): told of the body's corners and the mechanism's as one, a place the
#: body had no corner in was a tube's, and a guard sank to its limb's axis there. The surface
#: falls off a drum in a skirt, SKIRT times a place no lower than its four neighbours' mean:
#: over a step a pad's backing cut through its cells.
ROW_M, SECTORS, SKIRT = 0.015, 24, 3
#: A pad's cells PITCH_M from middle to middle, a hexagon FILL of that across its flats, and
#: between its face's cells and those under it a backing no dot of which is drawn
#: (`livery.VOID`): seen through its grooves to the tube behind, a pad's dots were all lit and
#: it was a grey slab. A pad's honeycomb is fitted to its window - whole cells across it and
#: down it, a cell's flats its column's sides -: on a lattice of its own pitch, its cells a
#: twelfth of a turn off it, a pad kept half its window's cells and wore a black margin. A
#: guard's outline is a superellipse of AROUND corners - a box of the power POWER unless its
#: row tells its own, its taper and its tilt (`machine.body.guards.shape`) -, and what fills it
#: is laid in RINGS rings on the surface: a fan from its middle cut over a thigh's hollows and
#: hid its cells.
PITCH_M, FILL, PROUD_M, AROUND, RINGS = 0.0165, 0.685, 0.003, 32, 6
#: A guard is a slab: its face SKIN_M over the surface, THICK_M of foam under it, on two struts
#: STRUT_R round STRUTS of its half width either side of its middle (the build's). The rim is
#: BAND_M wide - as wide as the slab is thick: a slim build's guards wear a slim rim - and no
#: more than BAND of its lesser side, HEADER_M at the head of one that bears a name
#: (`lettering`), two and a half rims, a rivet RIVET_R round in each of its corners, CORNER of
#: the way out to them. Slots through a pad took its cells: of a thigh's a handful were left,
#: two dark eyes in it.
BAND_M, BAND, HEADER_M, RIVET_R, CORNER = THICK_M, 0.2, max(2.5 * THICK_M, CAP_M + 2.0 * THICK_M), 0.0045, 0.78
#: A limb's guards by the end of its segment's name: (its name, from and to down the limb,
#: shares of its length, its middle about the limb, deg from its outer side toward ahead, its
#: half width, deg, its kind: 'pad' a honeycomb pad under a header, 'cap' one with no header,
#: 'slat' a bar, 'plate' one in the rim's gunmetal - a name's plate), each's place the build's
#: (`machine.body.guards.LAYOUT`). None closes its limb, and a leg's inside and its back wear
#: none: a rider's shoulder cup and elbow guard, a pad on a thigh's outside, a knee cup and a
#: shin guard, slats under them.
LIMB = {limb: tuple((name, float(at[0]), float(at[1]), float(at[2]), float(at[3]), kind, shape(at))
                    for (name, kind), at in zip(named, LAYOUT[limb]) if at)
        for limb, named in (('upper_arm', (('cap', 'cap'), ('guard', 'pad'))), ('forearm', (('guard', 'pad'), ('slat', 'slat'))),
                            ('thigh', (('guard', 'pad'), ('slat', 'slat'), ('slat', 'slat'))),
                            ('shank', (('knee', 'cap'), ('guard', 'pad'), ('slat', 'slat'))))}
#: The trunk's guards, its frame: (its name, from and to up it, m, its middle about its upright,
#: deg from its left toward ahead, its half width, deg, its kind, its outline) - a cup a side, a
#: sternum's, two slats down its belly, a back's over its shoulder blades and a plate under that
#: - its name's, under the hair, seen from behind as the page looks: a header on the back's
#: guard lay under the hair. None under its ribs behind, none on its hips: open all the way - a
#: thigh at its most bent and turned sweeps the pelvis's front and sides with its guard.
TRUNK = tuple((name, float(at[0]), float(at[1]), float(at[2]), float(at[3]), kind, shape(at)) for (name, kind), at in zip(
    (('left_cup', 'cap'), ('right_cup', 'cap'), ('sternum', 'cap'), ('belly', 'slat'), ('belly', 'slat'),
     ('back', 'cap'), ('spine', 'plate')), LAYOUT['torso']) if at)
_FAN = ((0, 1, 2), (0, 2, 3), (0, 3, 5), (3, 4, 5))
#: How far short of the last row a place between two is held, just over one, so one follows it; the cosine from which a
#: strut lies straight back, and how far aside it is then taken, m.
ROW_SHORT, BACK, ASIDE_M = 1.001, 0.999, 0.002


def _reach(corners, x, hard, behind=0.0, air=AIR_M, skirt=SKIRT):
    """`at(y, about)`: how far a shell's `corners` (its part's frame, its axis its y) stand from
    that axis at the heights `y` and the ways round `about`, rad from its side `x` (1 its
    left's +x, -1 its right's) toward ahead: its furthest in each row and sector, a cell with
    none its neighbours' round its row, a row with none its neighbours'; no nearer than the
    mechanism's corners `hard` there and `air`, a guard's foam and what stands `behind` it (a
    hoop) past them; skirted (`skirt`)."""
    from coaxial.model.blocks import numpy as np
    low = min(float(corners[:, 1].min()), float(hard[:, 1].min(initial=np.inf)))
    ys = np.arange(low, max(float(corners[:, 1].max()), float(hard[:, 1].max(initial=-np.inf))) + ROW_M, ROW_M)

    def told(points):
        table = np.zeros((len(ys), SECTORS))
        turn = np.arctan2(points[:, 2], x * points[:, 0]) / (2.0 * math.pi) * SECTORS
        np.maximum.at(table, (np.rint((points[:, 1] - ys[0]) / ROW_M).astype(int), np.floor(turn).astype(int) % SECTORS),
                      np.hypot(points[:, 0], points[:, 2]))
        return table
    table, k = told(corners), np.arange(SECTORS)
    rows = np.flatnonzero(table.any(axis=1))
    for r in rows:
        table[r] = np.interp(k, k[table[r] > 0.0], table[r, table[r] > 0.0], period=SECTORS)
    table = np.stack([np.interp(np.arange(len(ys)), rows, table[rows, c]) for c in k], 1)
    by = told(hard)
    table = np.maximum(table, np.where(by > 0.0, by + air + THICK_M - SKIN_M + behind, 0.0))
    for _ in range(skirt):
        tall = np.pad(table, ((1, 1), (0, 0)), 'edge')
        table = np.maximum(table, (np.roll(table, 1, 1) + np.roll(table, -1, 1) + tall[:-2] + tall[2:]) / 4.0)

    def at(yy, about):
        v, u = np.clip((yy - ys[0]) / ROW_M, 0.0, len(ys) - ROW_SHORT), (about / (2.0 * math.pi) * SECTORS - 0.5) % SECTORS
        i, j = v.astype(int), u.astype(int)
        low, high = (table[row, j] + (u - j) * (table[row, (j + 1) % SECTORS] - table[row, j]) for row in (i, i + 1))
        return low + (v - i) * (high - low)
    return at


def _banded():
    """The triangles between two outlines of AROUND corners, the first's before the second's."""
    from coaxial.model.blocks import numpy as np
    k = np.arange(AROUND)
    return np.vstack([np.stack([k, k + AROUND, (k + 1) % AROUND], 1),
                      np.stack([(k + 1) % AROUND, k + AROUND, (k + 1) % AROUND + AROUND], 1)])


class _Slab:

    """A guard's slab on the surface `at` (`_reach`'s), from the height `top` down to `foot`, `half` deg either side of
    `mid` about the axis: a box its corners round, tapered and slanted as `form` (power, taper, tilt) has it."""

    def __init__(self, at, x, top, foot, mid, half, form):
        from coaxial.model.blocks import numpy as np
        self.np, self.at, self.x = np, at, x
        self.am, self.ah, self.ym, self.yh = math.radians(mid), math.radians(half), (top + foot) / 2.0, (top - foot) / 2.0
        self.radius = float(at(np.array([self.ym]), np.array([self.am]))[0]) + SKIN_M
        self.power, self.taper, tilt = form
        self.slant = math.tan(math.radians(tilt)) * self.radius               # its middle line's rise a radian round, m
        t = np.arange(AROUND) * (2.0 * math.pi / AROUND)
        self.u, self.v = (np.sign(f(t)) * np.abs(f(t)) ** (2.0 / self.power) for f in (np.cos, np.sin))     # its corners round

    def bent(self, my, hy, ha, uu, vv):
        """(heights, angles) of the outline's (`uu`, `vv`) about (`my`, am), `hy` and `ha` its half sizes."""
        wide = ha * (1.0 + self.taper * vv)
        return my + hy * vv + self.slant * wide * uu, self.am + wide * uu

    def skinned(self, yy, about, off=SKIN_M):
        """The points `off` over the surface at the heights `yy` and the angles `about`."""
        np, r = self.np, self.at(yy, about) + off
        return np.stack([self.x * r * np.cos(about), yy, r * np.sin(about)], 1)

    def hexed(self, cy, ca, tall, wide, off=SKIN_M):
        """Each hexagon's corners about (`cy`, `ca`), one up: `tall` to it, `wide` to a corner aside, m."""
        np, turn = self.np, _ways(self.np)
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
                               self.skinned(*self.bent(iy, jy, ja, self.u, self.v), off)]), _banded()

    def filled(self, my, hy, ha, off):
        """The box about (`my`, am) filled, in RINGS rings on the surface."""
        np, k = self.np, self.np.arange(AROUND)
        s = np.arange(RINGS, 0, -1)[:, None] / RINGS
        heights, angles = self.bent(my, hy * s, ha * s, self.u, self.v)
        corners = np.vstack([self.skinned(heights.ravel(), angles.ravel(), off),
                             self.skinned(np.array([my]), np.array([self.am]), off)])
        rows = [_banded() + i * AROUND for i in range(RINGS - 1)]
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


def _ways(np):
    """The six ways from a hexagon's middle to its corners, rad."""
    return np.arange(6) * (math.pi / 3.0)


def _honeycomb(slab, im, ih, iw):
    """The open honeycomb in the window about (`im`, am), `ih` and `iw` half its height and its angle: its bars black and
    nothing behind them (the seat's net, the user's pick), fitted to the rim's window - `across` whole cells in its middle
    row, a row off it half a cell aside, `down` rows -, those within its round corners. A slat is one too, a row or two of
    cells in a narrow rim."""
    np, am, radius = slab.np, slab.am, slab.radius
    widest = iw * (1.0 + abs(slab.taper))                # the lattice over its widest row, slanted with it
    across = max(1, int(2.0 * widest * radius / PITCH_M + 0.5))
    tall, rise = 2.0 * FILL / math.sqrt(3.0) + 1.0 - FILL, math.sqrt(3.0) / 2.0     # a cell with a groove, a row: of a pitch
    rise = rise if across > 1 else tall
    down = max(1, int((2.0 * ih / PITCH_M - tall) / rise + 1.5))
    pa, pv = 2.0 * widest * radius / across, 2.0 * ih / ((down - 1) * rise + tall)
    counts = [across - (i - down // 2) % 2 * (across > 1) for i in range(down)]
    cy = np.concatenate([np.full(n, im + (i - (down - 1) / 2.0) * rise * pv) for i, n in enumerate(counts)])
    ca = np.concatenate([am + (np.arange(n) - (n - 1) / 2.0) * pa / radius for n in counts])
    cy = cy + slab.slant * (ca - am)
    turn, ry, ra = _ways(np), pv * FILL / math.sqrt(3.0), pa * FILL / math.sqrt(3.0)
    hy, ha = cy[:, None] + ry * np.cos(turn), ca[:, None] + ra / radius * np.sin(turn)
    vv = (hy - im - slab.slant * (ha - am)) / ih
    keep = (np.abs(vv) ** slab.power + np.abs((ha - am) / (iw * (1.0 + slab.taper * vv))) ** slab.power < 1.0).all(axis=1)
    return slab.latticed(cy[keep], ca[keep], ry, ra)


def _guard(at, x, top, foot, mid, half, kind, *, form=(POWER, 0.0, 0.0), clip=None):
    """(mesh, [a strut's foot on it]): a guard on the surface `at` (`_reach`'s) from the height
    `top` down to `foot`, `half` deg either side of `mid` about the axis - a slab, its outline
    `form`'s (`machine.body.guards.shape`: a box its corners round, tapered and slanted where
    told): its wall, and on its face and under it a 'slat''s plate or its rim - HEADER_M at its
    head where its `kind` is 'pad', a rivet in each corner - and within that its pad: a backing
    and, on its face and under it, its cells, a hexagon each; its feet on its slanted middle, or
    at the height `clip` where a hoop holds it."""
    from coaxial.model.blocks import numpy as np
    slab, low = _Slab(at, x, top, foot, mid, half, form), SKIN_M - THICK_M
    am, ah, ym, yh, radius = slab.am, slab.ah, slab.ym, slab.yh, slab.radius
    band = min(BAND_M, BAND * 2.0 * min(yh, ah * radius))
    edge = slab.bent(ym, yh, ah, slab.u, slab.v)
    out = [(np.vstack([slab.skinned(*edge), slab.skinned(*edge, low)]), _banded(), FRAME)]
    if kind == 'plate':
        out += [(*slab.filled(ym, yh, ah, off), ink) for off, ink in ((SKIN_M, FRAME), (low, FOAM))]
        ra = am + (ah - yh / radius) * np.array([-1.0, 1.0])
        ry = ym + slab.slant * (ra - am)
    else:
        head = HEADER_M if kind == 'pad' else band
        window = ym + (band - head) / 2.0, yh - (band + head) / 2.0, ah - band / radius
        out += [(*slab.ringed(ym, yh, ah, off, window), FRAME) for off in (SKIN_M, low)]
        out.append((*_honeycomb(slab, *window), VOID))
        ry, ra = slab.bent(ym, CORNER * (yh - band / 2.0), CORNER * (ah - band / 2.0 / radius),
                           np.array([-1.0, 1.0, -1.0, 1.0]), np.array([1.0, 1.0, -1.0, -1.0]))
    out.append((*slab.hexes(ry, ra, RIVET_R, RIVET_R, SKIN_M + PROUD_M), BOLT))
    base, cs, ts, ms = 0, [], [], []
    for corners, triangles, ink in out:
        cs.append(corners)
        ts.append(triangles + base)
        ms.append(np.full(len(corners), ink))
        base += len(corners)
    corners = np.vstack(cs)
    fa = am + STRUTS * ah * np.array([-1.0, 1.0])
    return ((corners, np.vstack(ts), np.zeros((len(corners), 2)), np.concatenate(ms)),
            slab.skinned(ym + slab.slant * (fa - am) if clip is None else np.full(2, clip), fa, low))


def _strutted(feet, tubes, stand=None):
    """[mesh]: a strut from each of `feet` (n, 3) to the nearest point of the `tubes` [(a, b,
    radius)], its frame - or, by `stand` (foot, that point -> point), where it first meets what
    stands in its way."""
    from coaxial.model.blocks import numpy as np
    out = []
    for foot in feet:
        near = []
        for a, b, _r in tubes:
            a, b = np.asarray(a, float), np.asarray(b, float)
            on = a + (b - a) * float(np.clip((foot - a) @ (b - a) / ((b - a) @ (b - a)), 0.0, 1.0))
            near.append((float(np.linalg.norm(foot - on)), on))
        on = min(near, key=lambda pair: pair[0])[1]
        on = stand(foot, on) if stand else on
        way = (foot - on) / np.linalg.norm(foot - on)
        if way[2] < -BACK:                    # `shapes.strut` lays none straight back
            on = on + (ASIDE_M, 0.0, 0.0)
        out.append(strut(on, foot, STRUT_R, STEEL))
    return out


def _bar(path, outs, material):
    """A bar of HOOP_M's section through `path` (n, 3), its width along `outs` (n, 3), its thickness up: a hoop's
    cut from a flat sheet."""
    from coaxial.model.blocks import numpy as np
    up, (w, t) = np.array([0.0, 1.0, 0.0]), HOOP_M
    signs = ((-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0))
    corners = np.vstack([p + o * (a * w / 2.0) + up * (b * t / 2.0) for p, o in zip(path, outs) for a, b in signs])
    tris = [(4 * i + j, 4 * i + 4 + j, 4 * i + 4 + (j + 1) % 4) for i in range(len(path) - 1) for j in range(4)]
    tris += [(4 * i + j, 4 * i + 4 + (j + 1) % 4, 4 * i + (j + 1) % 4) for i in range(len(path) - 1) for j in range(4)]
    end = 4 * (len(path) - 1)
    tris += [(0, 2, 1), (0, 3, 2), (end, end + 1, end + 2), (end, end + 2, end + 3)]
    return corners, np.array(tris), np.zeros((len(corners), 2)), np.full(len(corners), material)


def _hooped(at, x, hoop, stand=None):
    """[mesh]: a hoop (`machine.body.guards.hoops`) on the surface `at` - its x times `x` -: flat at its height round
    from and to, its middle CLIP_M and half its width behind its guards' backs, and a leg in from each end in its own
    plane toward the axis - by `stand`, to where it first meets what stands in its way: the hoop and its legs one
    sheet's cut."""
    from coaxial.model.blocks import numpy as np
    y, about = hoop[0], np.radians(np.linspace(hoop[1], hoop[2], 33))
    r = at(np.full(len(about), y), about) + SKIN_M - THICK_M - CLIP_M - HOOP_M[0] / 2.0
    outs = np.stack([x * np.cos(about), np.zeros(len(about)), np.sin(about)], 1)
    out = [_bar(outs * r[:, None] + (0.0, y, 0.0), outs, TUBE)]
    for end, o in ((outs[0] * r[0] + (0.0, y, 0.0), outs[0]), (outs[-1] * r[-1] + (0.0, y, 0.0), outs[-1])):
        on = np.array([0.0, y, 0.0])
        on = stand(end, on) if stand else on
        side = np.array([o[2], 0.0, -o[0]])
        out.append(_bar(np.array([end, on]), np.array([side, side]), TUBE))
    return out


def _clipped(feet):
    """[mesh]: a clip from each of a guard's `feet` (on its back, at its hoop's height) in round the hoop - snapped on,
    a screw through it to keep it."""
    from coaxial.model.blocks import numpy as np
    out = []
    for foot in feet:
        way = np.array([foot[0], 0.0, foot[2]]) / max(float(np.hypot(foot[0], foot[2])), 1e-9)
        out.append(strut(foot - way * (CLIP_M + HOOP_M[0]), foot, 0.75 * HOOP_M[1], FRAME))
    return out


def _slimmed(corners):
    """The trunk's `corners` pulled in toward its axis to SLIM of it, its back by its small and out at the thorax over it,
    but no nearer the axis than its guards stand; as they are with no slimming."""
    if SLIM >= 1.0:
        return corners
    from coaxial.model.blocks import numpy as np
    body = corners * (SLIM, 1.0, SLIM)
    dorsal = body[:, 2] < 0.0
    svank = 0.028 * np.exp(-((body[:, 1] - 0.145) / 0.065) ** 2)  # known(form: the small of the back, a Gaussian up the trunk, m)
    thorax = 0.004 * np.exp(-((body[:, 1] - 0.305) / 0.045) ** 2)  # known(form: the thorax over it, another)
    body[dorsal, 2] = np.minimum(body[dorsal, 2] + svank[dorsal] - thorax[dorsal], -0.020)  # known(form: the back's least reach, m)
    return body


def _rows(seg, corners):
    """(the part whose hoops hold its guards, its surface, [(top, foot, mid, half, kind, form)]) of the segment `seg`, or
    None where that wears none: a limb's by LIMB, the trunk's by TRUNK."""
    limb = seg.partition('_')[2]
    if limb in LIMB:
        long = LIMBS[limb][0]
        return limb, corners, [(-a * long, -b * long, mid, half, kind, form)
                               for _name, a, b, mid, half, kind, form in LIMB[limb]]
    if seg == 'torso':
        return seg, _slimmed(corners), [
            (high, low, mid, half, kind, form) for _name, low, high, mid, half, kind, form in TRUNK]
    return None


def _made(seg, corners, hard):
    """(its side, its hoops' part, its surface, [(a guard's slab and feet, its clip)]) of a segment, None where it wears none."""
    told = _rows(seg, corners)
    if told is None:
        return None
    (part, body, rows), x = told, -1.0 if seg.startswith('right_') else 1.0
    sk = 2 if seg == 'torso' and SLIM < 1.0 else SKIRT
    plain = _reach(body, x, hard, air=AIR_M, skirt=sk)  # and, where a hoop stands behind a guard, room for it
    lifted = _reach(body, x, hard, HOOP_M[0] + CLIP_M, air=AIR_M, skirt=sk) if hoops(part) else plain
    return x, part, lifted, [(_guard(plain if clip is None else lifted, x, top, foot, mid, half, kind, form=form, clip=clip), clip)
                             for top, foot, mid, half, kind, form in rows for clip in (held(part, top, foot, mid),)]


def laid(surfaces, runs=None, stands=None):
    """[(name, parent, offset, mesh)]: the robot's guards, a part ('guard_' and its segment) a
    segment that wears any (LIMB, TRUNK), rigid on it: each guard's slab on the segment's
    surface - `surfaces` {segment: (its shell's corners, the mechanism's by it), its frame}, the
    trunk's pulled in toward its axis to SLIM of it - and its two struts to the segment's nearest
    tube (`machine.body.guards.tubes`, or `runs` {segment: [(a, b, radius)]} where a sketch lays
    its own, `stands` {segment: stand} where a strut stops at what it meets first, `_strutted`) -
    or, where its build tells its segment's hoops, its two clips on the hoop behind it, each hoop
    a bar round behind its guards with a leg in from each end (`_hooped`)."""
    made, out = [(seg, _made(seg, *surface)) for seg, surface in surfaces.items()], []
    for seg, (x, part, lifted, guards) in [(seg, got) for seg, got in made if got is not None]:
        tube, stand = (runs or {}).get(seg) or tubes(seg), (stands or {}).get(seg)
        kept = [s for (_mesh, feet), clip in guards for s in (_strutted(feet, tube, stand) if clip is None else _clipped(feet))]
        kept += [m for hoop in hoops(part) for m in _hooped(lifted, x, hoop, stand)]
        out.append(('guard_' + seg, seg, (0.0, 0.0, 0.0), joined([mesh for (mesh, _feet), _clip in guards] + kept)))
    return out
