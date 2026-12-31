#!/usr/bin/env python3
"""The heliquad's frame under its rotors' loads by finite elements: its barrels, hatch, knots and arms.

    python -X utf8 tools/render/heliquad_frame.py    # its twist, flex, stress and modes: whole, and with a part of it left out
    row = heliquad_frame.judged(hatch=False)         # one of them
    frame, hubs = heliquad_frame.laid()              # the elements, and the node each rotor's disc is at

The barrels (`heliquad_barrel`) are one thin shell (`tools.render.shells`) round the hull's belly, sides and humps, open over the pack; the hatch, a truss, a
sheet as stiff in shear as its bars at 45 degrees; the plates of the knots, sheets across the hull; the arms, the housings on their ends and the rotors' shafts
beams; the clamps, the hatch's teeth and the motors' flanges stiff joints; the drives, the heads and the pack their masses at their places. Every print is as stiff as
its filament's own row in the library tells, across its layers where it stands, along them where it lies. The craft is held by nothing: its loads stand against its
own mass. A mesh that is not whole is refused before a matrix is laid (`heliquad_meshed`).
"""
import argparse
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.aircraft import heliquad_form as form  # noqa: E402
from machine.body import mechatronics, structural  # noqa: E402
from tools.dev import background  # noqa: E402
from tools.render import heliquad_barrel as barrel, heliquad_hatch, heliquad_knot as knot, heliquad_meshed, shells, topo_rings  # noqa: E402

M = 1e-3
#: A roll-wrapped carbon tube as it is sold, (E, G), Pa; a rotor's shaft's steel. known(shape: a common tube's, most of its cloth along it and round it)
TUBE, STEEL = (70e9, 5e9), tuple(1e9 * v for v in structural.STEEL[:2])
#: A print's nu, and a print's of carbon-filled nylon, kg/m^3.
NU, PRINT_KG_M3 = 0.33, 1060.0
#: The most memory it may hold as it is solved by hand, GB.
HELD_GB = 4.0
#: A joint - a clamp, a motor's flange, a tooth - as a bar so stiff it does not give, (I, J, A) and its (E, G).
STIFF = ((2e-9, 4e-9, 2e-4), (200e9, 80e9))
#: The mesh's step, mm; the stress told of a sheet: what this share of its elements stand under, %, for a corner's one tells its mesh.
STEP, TOLD = 6.0, 99.5
#: What an opening barred at 45 degrees gives back of the wall's stiffness that is cut out of it, what the slots over the fins do and what the gills leave of theirs; a hatch's truss, as a sheet of its
#: bars, mm, no thicker than it is found to be as stiff as (`heliquad_shaped.sheet`: 2.16).
BARRED, SLOTTED, GILLED, TRUSS = 0.40, 0.02, 0.45, 2.1
#: Where the gills are cut, from where to where along the hull, and half how high.
GILLS = (75.0, 160.0), (-150.0, -80.0), 16.0
#: A printed housing as a box: its breadth, amid its socket's and its wheel's, its height and its walls, mm (`heliquad_housing`); what it, the pulley and the lid's own weigh there, kg; a
#: disc with its hub, grips and blades, kg; what a housing holds back a turn, kg m^2.
HOUSED, CASE_KG, DISC_KG, CASE_KG_M2 = (60.0, 20.2, 2.8), 0.22, 0.27, 2.0e-4
#: A motor's shaft's hole's radius in a plate; a box round a barrel's section: half its breadth, its foot and its top; what of a barrel lies lower bears the pack, mm.
SHAFTED, ROUND_ALL, UNDER = 13.0, (66.0, -60.0, 62.0), -40.0
#: A motor's flange's radius; where an arm's nodes stand from the hull's middle, in its clamp and on out, mm.
FLANGE, CLAMPED, ALONG = 27.0, (22.0, 30.0, 38.0, 46.0, 54.0), (90.0, 160.0, 260.0, 360.0, 440.0)
#: A drive with its board and sink, kg, and what it holds back a turn, kg m^2; the electronics on the hatch, the hull and all else hung on the frame, kg.
DRIVE_KG, DRIVE_KG_M2, TRAY_KG, HUNG_KG = 0.65, 9e-4, 0.16, 0.9
#: The loads: every rotor up, g; how much of its spin's whole moment a disc of two blades swings up to as the frame turns (`heliquad_form.TURNED`), twice in each of its turns.
G_UP, SWUNG = 7.0, 2.0
#: The barrels' line round the hull, part by part from its belly's corner to its hump's top: a part's name, how thick it is, mm.
PARTS = (('chine', barrel.WALLED), ('side', barrel.WALLED), ('shelf', 4.0), ('hump', barrel.WALLED), ('hump', barrel.WALLED))
#: The lips beside the pack, mm.
LIPPED = barrel.HUMP[0] - heliquad_hatch.LIP


def filament(lying):
    """(E, G, nu), Pa, of a print, its loads along its layers (`lying`) or across them, by the library's own row of its filament."""
    along, across = (float(v) for v in mechatronics.materials()['filament']['paht_cf'][2:4])
    young = 1e6 * (along if lying else across)
    return young, young / (2.0 * (1.0 + NU)), NU


class Built:

    """The frame as it is laid: its nodes and what lies between them, mm till it is `framed`."""

    def __init__(self):
        self.nodes, self.shells, self.beams, self.weights, self.sheets = [], [], [], [], {}

    def nodes_at(self, points):
        """The numbers of new nodes at `points` (x, y, z)."""
        first = len(self.nodes)
        self.nodes += [tuple(map(float, p)) for p in points]
        return list(range(first, len(self.nodes)))

    def sheet(self, name, quads, thick, made):
        """A skin `thick` of `quads` [(its four nodes round)], each parted across by turns, on `name`'s nodes."""
        triangles = [t for a, b, c, d, odd in quads for t in ([(a, b, c), (a, c, d)] if odd else [(a, b, d), (b, c, d)])]
        self.shells.append((triangles, thick, made))
        self.sheets[name] = sorted({*self.sheets.get(name, ()), *(n for t in triangles for n in t)})

    def near(self, name, spot):
        """The node of the sheet `name` nearest `spot`."""
        return min(self.sheets[name], key=lambda n: math.dist(self.nodes[n], spot))

    def tied(self, pairs):
        """Stiff joints between the nodes of `pairs`."""
        self.beams.append((pairs, *STIFF, 0.0))

    def seated(self, node, name, where):
        """The `node` of what lies flat on the sheet `name` joined to all of its nodes that `where` (x, y, z) tells it lies on: held by its screws'
        nodes alone a plate gave there as no plate does under a flange."""
        self.tied([(node, n) for n in self.sheets[name] if where(*self.nodes[n])])

    def framed(self):
        """(the `shells.Frame` of it, each node's number in that), its mesh whole."""
        import numpy as np
        used = sorted({n for rows, *_rest in (*self.shells, *self.beams) for row in rows for n in row})
        new = {n: k for k, n in enumerate(used)}

        def ends(rows):
            """The numbers in the frame of the nodes of `rows`, a row each."""
            return np.array([[new[n] for n in row] for row in rows])
        points, skins, rods = M * np.array([self.nodes[n] for n in used]), [ends(rows) for rows, *_rest in self.shells], [ends(rows) for rows, *_rest in self.beams]
        heliquad_meshed.whole(points, np.concatenate(skins), np.concatenate(rods))
        frame = shells.Frame(points)
        for triangles, (_rows, thick, made) in zip(skins, self.shells):
            frame.shell(triangles, M * thick, made, PRINT_KG_M3)
        for pairs, (_rows, section, made, kg_m3) in zip(rods, self.beams):
            frame.beam(pairs, section, made, kg_m3)
        for n, kg, about in self.weights:
            frame.weighs([new[n]], kg, about)
        return frame, new


def line(z):
    """The middle of the barrels' wall at `z`, on the right from the belly's corner to the hump's top, [(x, y)]: one more than PARTS."""
    half = 0.5 * barrel.WALLED
    corners, (_foot, (x, side), (back, top)) = form.corners(0.0, half), barrel.humped(half)[:3]
    high, rise = barrel.FALLS
    y = min(top, high + rise * max(0.0, abs(z) - barrel.BAY) - half)
    shelf = barrel.FOOT + half
    return [corners[-1], corners[-2], (form.half_at(0.0, shelf, half), shelf), (x, shelf), (x, side), (back + (top - y) * (x - back) / (top - side), y)]


def _ring(z, steps):
    """The line all round at `z` as points, `steps` to each part, and across its belly and its top: from the belly's right corner by the top to the left and back."""
    right, half = line(z), []
    for (a, b), (c, d), many in zip(right, right[1:], steps):
        half += [(a + (c - a) * k / many, b + (d - b) * k / many) for k in range(many)]
    half.append(right[-1])
    across = max(2, round(2.0 * half[0][0] / STEP))
    over = [(half[-1][0] * (1.0 - 2.0 * k / across), half[-1][1]) for k in range(1, across)]
    under = [(-half[0][0] * (1.0 - 2.0 * k / across), half[0][1]) for k in range(1, across)]
    return half + over + [(-x, y) for x, y in reversed(half)] + under


def ringed(z):
    """The barrels' line all round at `z`, a corner a point: [(x, y)]."""
    return _ring(z, [1] * len(PARTS))


def _named(steps):
    """The part's name and thickness of each stretch of a ring, as `_ring` goes round."""
    half = [part for part, many in zip(PARTS, steps) for _ in range(many)]
    across = max(2, round(2.0 * line(0.0)[0][0] / STEP))
    return half + [('hump', barrel.BACK)] * across + half[::-1] + [('belly', barrel.WALLED)] * across


def _aired(x, y, z):
    """[(what is left of the hump's stiffness, whether it is at (`x`, `y`, `z`))] of its openings: the slots over the fins of the inner drive there, the grille's bars."""
    from tools.render import heliquad_scoops as scoops
    (low, high, half), end = barrel.AIRED, math.copysign(1.0, z)
    fin = next(scoops.fins_z(row) for row in form.ROTORS if row[2] == end and row[2] * row[3] < 0.0)
    over = y > barrel.HUMP[1]
    return [(SLOTTED, over and abs(z - fin) < STEP and abs(x) < scoops.FUNNEL + STEP), (BARRED, over and low < abs(z) < high and abs(x) < half)]


def _let(x, _y, z):
    """... of the belly's: the bars over the way the air goes out by."""
    from tools.render import heliquad_scoops as scoops
    return [(BARRED, abs(x) < half and low < z < high) for half, low, high in scoops.let()]


def _gilled(_x, y, z):
    """... of a side's: its gills."""
    return [(GILLED, abs(y) < GILLS[2] and low < z < high) for low, high in GILLS[:2]]


#: The openings in the barrels' wall by where round it they are.
OPENED = {'hump': _aired, 'belly': _let, 'side': _gilled}


def _share(name, x, y, z):
    """What of its stiffness the barrels' wall has at (`x`, `y`, `z`): the least that any opening there leaves of it."""
    return min((left for left, there in (OPENED[name](x, y, z) if name in OPENED else ()) if there), default=1.0)


def _stations(end, bay):
    """The places along the hull the barrels' skin has a ring of nodes at: one at either end of the opening over the pack, STEP apart about."""
    import numpy as np
    out, amid = np.linspace(end, bay, round((end - bay) / STEP) + 1), np.linspace(-bay, bay, round(2.0 * bay / STEP) + 1)
    return [*(-out), *amid[1:-1], *out[::-1]]


def _barrels(built, holes):
    """The two barrels, one skin from plate to plate; (its stations along the hull, its nodes, a row a station)."""
    end, bay = barrel.END - 0.5 * barrel.PLATE, barrel.BAY
    zs, right = _stations(end, bay), line(end)
    steps = [max(1, round(math.dist(a, b) / STEP)) for a, b in zip(right, right[1:])]
    names, at = _named(steps), [built.nodes_at([(x, y, z) for x, y in _ring(z, steps)]) for z in zs]
    lip, many, by = sum(steps[:4]), len(at[0]), {}
    over = range(lip, len(names) - [name for name, _thick in names].count('belly') - lip)                # what is open over the pack
    for i in range(len(zs) - 1):
        for j, (name, thick) in enumerate(names):
            nodes = at[i][j], at[i][(j + 1) % many], at[i + 1][(j + 1) % many], at[i + 1][j]
            x, y, z = (sum(built.nodes[n][k] for n in nodes) / 4.0 for k in range(3))
            beside = abs(z) < bay and name == 'hump'                                      # the lips on beside the pack
            if beside and j in over:
                continue
            by.setdefault((LIPPED if beside else thick, _share(name, x, y, z) if holes else 1.0), []).append((*nodes, (i + j) % 2))
    made = filament(lying=False)
    for (thick, share), quads in by.items():
        built.sheet('barrel', quads, thick, (made[0] * share, made[1] * share, made[2]))
    return zs, at


def _hooked(built, half, end, high):
    """The hatch, `half` broad and to its `end` long at the height `high`, tied by its hooks and teeth to the lips and by its tabs to the beams at the opening's ends."""
    lips = {side: [n for n in built.sheets['barrel'] if side * built.nodes[n][0] > half and built.nodes[n][1] > barrel.HUMP[1] - 1.0 and abs(built.nodes[n][2]) < end] for side in (1.0, -1.0)}
    for side in (1.0, -1.0):
        built.tied([(built.near('hatch', (side * half, high, z)), min(lips[side], key=lambda n, z=z: abs(built.nodes[n][2] - z))) for z in heliquad_hatch.HOOKED])
        beam = [n for n in built.sheets['barrel'] if abs(built.nodes[n][2] - side * barrel.BAY) < 0.1 and built.nodes[n][1] > barrel.HUMP[1]]
        built.tied([(built.near('hatch', (x, high, side * end)), min(beam, key=lambda n, x=x: abs(built.nodes[n][0] - x))) for x in heliquad_hatch.TABS])


def _hatched(built):
    """The hatch: its truss as a sheet, a rim round it."""
    import numpy as np
    (half, end, high, thick), (young, _shear, nu) = heliquad_hatch.shut(), filament(lying=True)
    xs, zs = np.linspace(-half, half, round(2.0 * half / STEP) + 1), np.linspace(-end, end, round(2.0 * end / STEP) + 1)
    at = [built.nodes_at([(x, high, z) for x in xs]) for z in zs]
    quads = [(at[i][j], at[i][j + 1], at[i + 1][j + 1], at[i + 1][j], (i + j) % 2) for i in range(len(zs) - 1) for j in range(len(xs) - 1)]
    built.sheet('hatch', quads, TRUSS, (0.5 * young, 0.25 * young, nu))                                   # known(form: bars at 45 degrees, half of their stiffness along, a quarter in shear)
    rim, made = (thick ** 3 * 8.0 / 12.0, thick ** 3 * 8.0 / 3.0, thick * 8.0), filament(lying=True)[:2]     # known(shape: a rim 8 mm broad)
    for edge in (at[0], at[-1], [row[0] for row in at], [row[-1] for row in at]):
        built.beams.append((list(zip(edge[:-1], edge[1:])), tuple(v * M ** p for v, p in zip(rim, (4, 4, 2))), made, PRINT_KG_M3))
    _hooked(built, half, end, high)


def _inside(z):
    """What tells whether a barrel's plate at `z` has metal at (x, y): within the wall there, off the motor's shaft's hole."""
    from machine.aircraft import heliquad_shape_rows as rows
    ring, pockets = ringed(z), [hole for hole in rows.INNER[1:]]

    def has(x, y):
        """known(form: a ray's crossings, an odd count of them inside)"""
        odd = False
        for (a, b), (c, d) in zip(ring, ring[1:] + ring[:1]):
            odd ^= (b > y) != (d > y) and x < a + (y - b) / (d - b) * (c - a)
        return odd and math.hypot(x, y - form.BOOM_Y) > SHAFTED and not any(topo_rings.holds(hole, (x, y)) for hole in pockets)
    return has


def _knots(built, zs, at):
    """The knots' four plates, a drive screwed on each: the barrels' own ends, joined to them all round, and the outer ones."""
    import numpy as np
    from machine.aircraft import heliquad_shape_rows as rows
    (wide, foot, top, _off), thick, lying = knot.OUTER, barrel.PLATE, filament(lying=True)
    for name, _side, end, ahead in form.ROTORS:
        inner = end * ahead < 0.0
        z = end * form.HUB_Z + ahead * (form.BULK[0] + 0.5 * thick)
        has, (a, b, c) = (_inside(z), ROUND_ALL) if inner else ((lambda x, y: math.hypot(x, y - form.BOOM_Y) > SHAFTED and not any(topo_rings.holds(hole, (x, y)) for hole in rows.OUTER[1:])), (wide, foot, top))
        xs, ys = np.linspace(-a, a, round(2.0 * a / STEP) + 1), np.linspace(b, c, round((c - b) / STEP) + 1)
        grid = [built.nodes_at([(x, y, z) for x in xs]) for y in ys]
        built.sheet(name, [(grid[i][j], grid[i][j + 1], grid[i + 1][j + 1], grid[i + 1][j], (i + j) % 2) for i in range(len(ys) - 1) for j in range(len(xs) - 1)
                           if has(0.5 * (xs[j] + xs[j + 1]), 0.5 * (ys[i] + ys[i + 1]))], thick, lying)
        drive, = built.nodes_at([(0.0, form.BOOM_Y, form.drive_z(end, ahead, 0.5 * (form.BULK[1] + form.BOARD_Z)))])
        built.seated(drive, name, lambda x, y, _z: math.hypot(x, y - form.BOOM_Y) < FLANGE)
        built.weights.append((drive, DRIVE_KG, DRIVE_KG_M2))
        if inner:
            built.tied([(n, built.near(name, built.nodes[n])) for n in at[min(range(len(zs)), key=lambda i, z=z: abs(zs[i] - z))]])


def disc_kg_m2():
    """What a rotor's disc holds back a turn about its shaft, as the craft's plant has it, kg m^2."""
    from machine.aircraft.heliquad import airframe as craft
    return craft.MANIFEST['aerodynamics']['collective_rotors']['rotor_inertia'] * craft.GEAR ** 2


def _arms(built, across, wall):
    """The four arms in their clamps between the plates, a housing on each end and a rotor's shaft up out of it: {(side, end): the node in its disc}."""
    from tools.render import heliquad_housing as housing
    out, lean = {}, math.radians(form.CANT_DEG)
    wide, high, thick = HOUSED
    boxed = ((wide * high ** 3 - (wide - 2.0 * thick) * (high - 2.0 * thick) ** 3) / 12.0, 2.0 * thick * ((wide - thick) * (high - thick)) ** 2 / (wide + high), wide * high - (
        wide - 2.0 * thick) * (high - 2.0 * thick))
    boxed, (foot, neck, _head), print_ = tuple(v * M ** p for v, p in zip(boxed, (4, 4, 2))), knot.CLAMP_Y, filament(lying=False)[:2]
    for _name, side, end, ahead in form.ROTORS:
        z = form.hub_z(end, ahead)
        at = built.nodes_at([(side * x, form.BOOM_Y, z) for x in (*CLAMPED, *ALONG, form.ARM[1], form.HUB_X)])
        built.beams.append((list(zip(at[:-2], at[1:-1])), structural.tube_section(0.5 * M * across, M * wall), TUBE, structural.CF_KG_M3))
        built.beams.append(([(at[-2], at[-1])], boxed, print_, PRINT_KG_M3))
        for name in (row[0] for row in form.ROTORS if row[2] == end):
            for n, x0 in zip(at, CLAMPED):
                built.seated(n, name, lambda x, y, _z, x0=side * x0: abs(x - x0) < 0.5 * (CLAMPED[1] - CLAMPED[0]) + 0.5 and foot < y < neck)
        tower, disc = built.nodes_at([(side * form.HUB_X, form.BOOM_Y + h * math.cos(lean), z - end * h * math.sin(lean)) for h in (housing.TOWER[1], form.DISC)])
        built.tied([(at[-1], tower)])
        built.beams.append(([(tower, disc)], structural.tube_section(M * housing.SHAFT[0], M * (housing.SHAFT[0] - housing.SHAFT[1])), STEEL, structural.STEEL_KG_M3))
        built.weights += [(at[-1], CASE_KG, CASE_KG_M2), (disc, DISC_KG, 0.5 * disc_kg_m2())]
        out[(side, end)] = disc
    return out


def laid(across=2.0 * form.BOOM_R, wall=form.BOOM_WALL, hatch=True, holes=True):
    """(the frame, {(side, end): the node at a rotor's disc}) on arms `across` by `wall` mm, its hatch left out or its openings shut where told so."""
    built = Built()
    zs, at = _barrels(built, holes)
    if hatch:
        _hatched(built)
    _knots(built, zs, at)
    hubs = _arms(built, across, wall)
    pack = float(mechatronics.crafts()['heliquad']['pack_kg'])
    under = [n for n in built.sheets['barrel'] if abs(built.nodes[n][2]) < 0.5 * form.PACK[2] and built.nodes[n][1] < UNDER]
    held = [n for name, *_rest in form.ROTORS for n in built.sheets[name]]
    built.weights += [(n, pack / len(under), 0.0) for n in under] + [(n, HUNG_KG / len(held), 0.0) for n in held]
    if hatch:
        built.weights += [(n, TRAY_KG / len(built.sheets['hatch']), 0.0) for n in built.sheets['hatch']]
    frame, new = built.framed()
    return frame, {k: new[n] for k, n in hubs.items()}


def loads():
    """{a load: {(side, end): the six on that rotor's disc, N and N m}} at the most the law asks: all up; a whole turn, one diagonal's two up and the
    other's down; a whole pitch and roll at once; and what the discs' own spin does as the frame rolls and as it pitches at its quickest."""
    import numpy as np
    from machine.aircraft.heliquad import airframe as craft
    whole = craft.K_EACH * craft.GOV_RAD_S ** 2
    up, spun = G_UP * craft.MASS_KG * craft.GRAVITY / craft.ROTORS, SWUNG * disc_kg_m2() * craft.GOV_RAD_S / craft.GEAR * form.TURNED
    lean = math.radians(form.CANT_DEG)

    def six(end, thrust=0.0, about=(0.0, 0.0, 0.0)):
        """A disc's thrust along its shaft and its moments."""
        return np.array([0.0, thrust * math.cos(lean), -end * thrust * math.sin(lean), *about])
    return {'pull': {(s, e): six(e, up) for s, e in craft.SIDES}, 'turn': {(s, e): six(e, s * e * craft.TURN * whole) for s, e in craft.SIDES},
            'corner': {(s, e): six(e, craft.TILT * whole * (s - e)) for s, e in craft.SIDES},
            'rolling': {(s, e): six(e, 0.0, (s * e * spun, 0.0, 0.0)) for s, e in craft.SIDES}, 'pitching': {(s, e): six(e, 0.0, (0.0, 0.0, -s * e * spun)) for s, e in craft.SIDES}}


def judged(**how):
    """{'twist' {load: deg from arms to arms}, 'gives' {load: mm a disc goes at the most, deg it leans at the most}, 'mpa' {load: the worst of any sheet},
    'hz' the first modes, 'kg'} of the frame laid `how`."""
    import numpy as np
    frame, hubs = laid(**how)
    out: dict = {'mpa': {}, 'twist': {}, 'gives': {}, 'kg': float(frame.mass[:, 0].sum())}
    asked = loads()
    every = frame.freely({hubs[k]: np.stack([load[k] for load in asked.values()], 1) for k in hubs})                    # all the loads by one factoring of the frame
    for n, name in enumerate(asked):
        moved = every[..., n]
        out['mpa'][name] = 1e-6 * max(float(np.percentile(s, TOLD)) for s in frame.stress(moved))
        rolled = {e: (moved[hubs[(1.0, e)], 1] - moved[hubs[(-1.0, e)], 1]) / (2.0 * M * form.HUB_X) for e in (1.0, -1.0)}
        out['twist'][name] = math.degrees(rolled[1.0] - rolled[-1.0])
        at = np.array([moved[n] for n in hubs.values()])
        out['gives'][name] = 1e3 * float(np.abs(at[:, 1]).max()), math.degrees(float(np.abs(at[:, 3:]).max()))
    out['hz'] = [round(float(f), 1) for f in frame.modes(8)[0]]
    return out


#: The ways it is looked at (`laid`), by name: whole, its hatch off, its openings shut, arms of the next tubes that are sold.
WAYS = {'whole': {}, 'no hatch': {'hatch': False}, 'no opening': {'holes': False}, 'arms 40 (37)': {'across': 40.0, 'wall': 1.5}, 'arms 50 (47)': {'across': 50.0, 'wall': 1.5}}


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('ways', nargs='*', default=list(WAYS), help='some of: ' + ', '.join(WAYS))
    args = parser.parse_args(argv)
    background.guarded(HELD_GB, alone=True)
    for name in args.ways:
        row = judged(**WAYS[name])
        print('%-18s %.2f kg; modes %s Hz' % (name, row['kg'], ' '.join('%.0f' % f for f in row['hz'])))
        for load in row['mpa']:
            print('    %-9s twist %6.2f deg, a disc %5.2f mm and %4.2f deg, %4.0f MPa' % (load, row['twist'][load], *row['gives'][load], row['mpa'][load]), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
