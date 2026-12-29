"""The robot's guards: honeycomb foam in rims, stood off its tubes on struts - a rider's protectors.

Inside each limb is a carbon tube a bone's girth (`machine.body.skeleton`'s runs); outside it,
where a rider wears protectors, a guard: a slab of foam, honeycomb on its face and under it -
a hexagon a cell, a groove between two -, a rim round it riveted at its corners, laid where
the limb's surface is (`surfaces`: a body's beside the figure, else the robot's own shell's),
clear of the drums and the tubes by it, and held off the tube on two struts. Air shows between a guard and
its tube and between a guard and the slats under it, and no guard closes its limb: a
shoulder's cap and one down each arm, one on a thigh's outside and one over a knee and a
shin; the trunk wears a cup a side, a sternum's and a back's over its shoulder blades, and
its hips, its seat and the small of its back none. What the built robot wears down its back
is `back_plates`'.

    parts = guards.laid(surfaces)     # [(name, parent, offset, mesh)]: 'guard_' and its segment
                                      # surfaces {segment: (its shell's corners, the mechanism's by it)}
"""
import math

from coaxial.graphics.guard_slab import FILL, Flat, Slab, banded, ways
from coaxial.graphics.livery import BOLT, FOAM, FRAME, STEEL, VOID
from coaxial.graphics.panels import LIMBS
from coaxial.graphics.shapes import joined, strut
from machine.body.guards import AIR_M, CAP_M, LAYOUT, POWER, SKIN_M, SLIM, STRUT_R, STRUTS, THICK_M, shape, tubes
from machine.body.lapped import LAPPED

#: A pad's cells PITCH_M from middle to middle, a hexagon FILL of that across its flats, and
#: between its face's cells and those under it a backing no dot of which is drawn
#: (`livery.VOID`): seen through its grooves to the tube behind, a pad's dots were all lit and
#: it was a grey slab. A pad's honeycomb is fitted to its window - whole cells across it and
#: down it, a cell's flats its column's sides -: on a lattice of its own pitch, its cells a
#: twelfth of a turn off it, a pad kept half its window's cells and wore a black margin.
#: A guard's outline and what fills it: `guard_slab`.
PITCH_M, PROUD_M = 0.0165, 0.003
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
#: The cosine from which a strut lies straight back, and how far aside it is then taken, m.
BACK, ASIDE_M = 0.999, 0.002


def cells(slab, im, ih, iw):
    """(heights, angles, how tall, how wide): the honeycomb's cells in the window about (`im`, am), `ih` and `iw` half its
    height and its angle, fitted to the rim's window - `across` whole cells in its middle row, a row off it half a cell
    aside, `down` rows -, those within its round corners. A slat is one too, a row or two of cells in a narrow rim."""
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
    turn, ry, ra = ways(np), pv * FILL / math.sqrt(3.0), pa * FILL / math.sqrt(3.0)
    hy, ha = cy[:, None] + ry * np.cos(turn), ca[:, None] + ra / radius * np.sin(turn)
    vv = (hy - im - slab.slant * (ha - am)) / ih
    keep = (np.abs(vv) ** slab.power + np.abs((ha - am) / (iw * (1.0 + slab.taper * vv))) ** slab.power < 1.0).all(axis=1)
    return cy[keep], ca[keep], ry, ra


def _guard(under, x, top, foot, mid, half, kind, *, form=(POWER, 0.0, 0.0)):
    """(mesh, [a strut's foot on it]): a guard over what is `under` it (`Slab`) from the height
    `top` down to `foot`, `half` deg either side of `mid` about the axis - a slab, its outline
    `form`'s (`machine.body.guards.shape`: a box its corners round, tapered and slanted where
    told): its wall, and on its face and under it a 'slat''s plate or its rim - HEADER_M at its
    head where its `kind` is 'pad', a rivet in each corner - and within that its pad: a backing
    and, on its face and under it, its cells, a hexagon each; its feet on its slanted middle."""
    from coaxial.model.blocks import numpy as np
    slab, low = (Flat if kind == 'plate' else Slab)(under, x, (top, foot), mid, half, form), SKIN_M - THICK_M
    am, ah, ym, yh, radius = slab.am, slab.ah, slab.ym, slab.yh, slab.radius
    band = min(BAND_M, BAND * 2.0 * min(yh, ah * radius))
    edge = slab.bent(ym, yh, ah, slab.u, slab.v)
    out = [(np.vstack([slab.skinned(*edge), slab.skinned(*edge, low)]), banded(), FRAME)]
    if kind == 'plate':
        out += [(*slab.filled(ym, yh, ah, off), ink) for off, ink in ((SKIN_M, FRAME), (low, FOAM))]
        ra = am + (ah - yh / radius) * np.array([-1.0, 1.0])
        ry = ym + slab.slant * (ra - am)
    else:
        head = HEADER_M if kind == 'pad' else band
        window = ym + (band - head) / 2.0, yh - (band + head) / 2.0, ah - band / radius
        out += [(*slab.ringed(ym, yh, ah, off, window), FRAME) for off in (SKIN_M, low)]
        # Black bars and nothing behind them: the seat's net, the user's pick.
        out.append((*slab.latticed(*cells(slab, *window)), VOID))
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
            slab.skinned(ym + slab.slant * (fa - am), fa, low))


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
    """(its surface, [(top, foot, mid, half, kind, form)]) of the segment `seg`, or None where that wears none: a limb's by LIMB, the
    trunk's by TRUNK."""
    limb = seg.partition('_')[2]
    if limb in LIMB:
        long = LIMBS[limb][0]
        return corners, [(-a * long, -b * long, mid, half, kind, form) for _name, a, b, mid, half, kind, form in LIMB[limb]]
    if seg == 'torso':
        return _slimmed(corners), [(high, low, mid, half, kind, form) for _name, low, high, mid, half, kind, form in TRUNK]
    return None


def _made(seg, corners, hard):
    """[(a guard's mesh, its feet)] of a segment, none where it wears none; a name's plate level with the plates either side of it."""
    body, rows = _rows(seg, corners) or (None, ())
    room = {'plate': AIR_M + THICK_M - SKIN_M + LAPPED.get('name_off_m', 0.0)}
    return [_guard((body, hard, room.get(kind, AIR_M + THICK_M - SKIN_M)), -1.0 if seg.startswith('right_') else 1.0, top, foot, mid, half,
                   kind, form=form) for top, foot, mid, half, kind, form in rows]


def laid(surfaces, runs=None, stands=None):
    """[(name, parent, offset, mesh)]: the robot's guards, a part ('guard_' and its segment) a
    segment that wears any (LIMB, TRUNK), rigid on it: each guard's slab on the segment's
    surface - `surfaces` {segment: (its shell's corners, the mechanism's by it), its frame}, the
    trunk's pulled in toward its axis to SLIM of it - and its two struts to the segment's nearest
    tube (`machine.body.guards.tubes`, or `runs` {segment: [(a, b, radius)]} where a sketch lays
    its own, `stands` {segment: stand} where a strut stops at what it meets first, `_strutted`)."""
    out = []
    for seg, surface in surfaces.items():
        made = _made(seg, *surface)
        if made:
            struts = _strutted([foot for _mesh, feet in made for foot in feet], (runs or {}).get(seg) or tubes(seg), (stands or {}).get(seg))
            out.append(('guard_' + seg, seg, (0.0, 0.0, 0.0), joined([mesh for mesh, _feet in made] + struts)))
    return out
