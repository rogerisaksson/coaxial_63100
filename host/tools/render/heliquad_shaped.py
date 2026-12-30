#!/usr/bin/env python3
"""The heliquad's flat prints shaped by their loads: a rim, lands and a truss between, as a table.

    python -X utf8 tools/render/heliquad_shaped.py             # each shaped: what it weighs and how many times over it carries
    python -X utf8 tools/render/heliquad_shaped.py --write     # ... and their outlines laid in heliquad_shape_rows.py

A piece is a room, what of that is kept whatever its loads - its rim, a land round every hole -, where it is held and its loads (`PIECES`). The tree's optimiser shapes it (`topo`,
extruded: each column through one density), in the frame's filament, which carries SAFE times each: it prints lying, or in the barrel's end, its layers along the loads. The
cut's smoothed rings (`topo_outline`) are the table CAD stands (`heliquad_hatch`, `heliquad_knot`, `heliquad_barrel`). What is asked is what the whole frame's own reckoning asks
(`heliquad_frame.loads`): the shear that runs round the barrels through the hatch; an arm's bending and its twist through its clamp's keys into the two plates.
"""
import argparse
import functools
import math
import os
import sys
from typing import Any, NamedTuple

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.aircraft import heliquad_form as form  # noqa: E402

#: How many times over a print carries its loads; how many voxels a density is spread over - a rib is about that broad at the least -; how the cut's edge is eased, voxels, and in how many
#: steps a voxel.
SAFE, REACH, EASED, FINE = 2.0, 2.6, 0.9, 4
#: How broad a rim is kept, a land round a hole past its edge, mm.
RIM, LAND = 5.0, 4.5
#: The least pocket that is one, mm2.
LEAST_MM2 = 60.0
PATH = os.path.join(os.path.dirname(os.path.abspath(form.__file__)), 'heliquad_shape_rows.py')
NOTICE = "The heliquad's flat prints' outlines: written by host/tools/render/heliquad_shaped.py, not by hand."


class Piece(NamedTuple):

    """A flat print: its outline and the openings in that, rings of (u, v) mm; its thickness and its voxel, mm; what share of its room it may keep; its lands, (u, v, radius); where it is
    held, (u, v, radius); its loads, {a name: [(u, v, radius, N along u, N along v)]}."""

    outline: tuple
    openings: tuple
    thick: float
    voxel: float
    share: float
    lands: tuple
    held: tuple
    loads: dict


def _round(u, v, r, many=24):
    """A circle as a ring."""
    return tuple((u + r * math.cos(math.tau * k / many), v + r * math.sin(math.tau * k / many)) for k in range(many))


def _asked():
    """What the frame's own loads come to: (the shear round the barrels as the craft turns, N a mm; the moment an arm bends its clamp with at the most, N mm; the one it twists it with)."""
    import numpy as np
    from tools.render import heliquad_frame as frame
    loads, (side, end) = frame.loads(), (1.0, 1.0)
    turn = 2.0 * abs(loads['turn'][(side, end)][1]) * form.HUB_X
    ring = np.array(frame.ringed(0.0))
    area = 0.5 * abs(float(np.sum(ring[:, 0] * np.roll(ring[:, 1], -1) - np.roll(ring[:, 0], -1) * ring[:, 1])))
    bends = max(1e3 * abs(loads['pitching'][(side, end)][5]), abs(loads['pull'][(side, end)][1]) * (form.HUB_X - 0.5 * sum(frame.CLAMPED[1:4:2])))
    return turn / (2.0 * area), bends, 1e3 * abs(loads['rolling'][(side, end)][3])


def hatch():
    """The hatch, (across, along the hull): sheared by what runs round the barrels, from its hooks to its teeth and from its tabs at one end to those at the other. known(shape: a pad's
    size under the boxes)"""
    from tools.render import heliquad_hatch as laid
    half, end, _high, thick = laid.shut()
    shear = _asked()[0]
    along, across = 2.0 * end * shear, 2.0 * half * shear
    hooks, teeth = [(-half, z) for z in laid.HOOKED], [(half, z) for z in (*laid.TOOTHED, *laid.PINNED)]
    tabs = [(u, way * end) for way in (1.0, -1.0) for u in laid.TABS]
    r = 0.5 * laid.LONG + 2.0
    sheared = [(u, v, r, 0.0, math.copysign(along / len(hooks), -u)) for u, v in hooks] + [(u, v, r, 0.0, math.copysign(along / len(teeth), -u)) for u, v in teeth] + [
        (u, v, r, math.copysign(across / len(laid.TABS), -v), 0.0) for u, v in tabs]
    pads = tuple((x, z, 7.0) for x in (-24.0, 24.0) for z in (-50.0, -18.0, 12.0, 50.0))
    outline = ((half, -end), (half, end), (-half, end), (-half, -end))
    return Piece(outline, tuple(_round(*hole) for hole in laid.LED), thick, 3.0, 0.42, tuple((u, v, r) for u, v in hooks + teeth + tabs) + tuple((u, v, r_ + LAND) for u, v, r_ in laid.LED) + pads,
                 ((0.0, 0.0, 4.0),), {'a turn': sheared})


def _keyed(bends, twists):
    """The loads a plate has from the clamps on its two sides, each half of what an arm asks: as an arm bends, a pull at its upper key and a push at its lower; as it twists, a push up
    or down on both and what the clamp turns back by."""
    from tools.render import heliquad_knot as knot
    (xu, yu), (xl, yl) = knot.KEYS
    r, apart, deep = knot.KEYED[0] + LAND, yu - yl, 2.0 * form.BULK[0]
    bent = 0.5 * bends / apart
    up = twists / deep
    back = up * 0.5 * (xu + xl) / apart                                                   # the couple of the two sides' pushes, taken back at each side's keys
    pitching = [(side * x, y, r, side * way * bent, 0.0) for side in (1.0, -1.0) for (x, y), way in (((xu, yu), 1.0), ((xl, yl), -1.0))]
    rolling = [(side * x, y, r, way * back, 0.5 * side * up) for side in (1.0, -1.0) for (x, y), way in (((xu, yu), 1.0), ((xl, yl), -1.0))]
    return {'an arm bent': pitching, 'an arm twisted': rolling}


def _walled(outline, shear):
    """The loads a barrel's end has as the craft turns: an arm's turn on it at each side's keys, both the same way, and all round its rim the wall's shear against them. known(shape: how
    far apart the places along the rim are, and how broad each is)"""
    from tools.render import heliquad_knot as knot
    (xu, yu), (xl, yl) = knot.KEYS
    ring = list(outline) if sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(outline, (*outline[1:], outline[0]))) > 0.0 else list(outline)[::-1]
    r, out, turned = knot.KEYED[0] + LAND, [], 0.0
    for a, b in zip(ring, (*ring[1:], ring[0])):
        many = max(1, round(math.dist(a, b) / 12.0))
        for k in range(many):
            u, v = (p + (q - p) * (k + 0.5) / many for p, q in zip(a, b))
            fu, fv = (-shear * (q - p) / many for p, q in zip(a, b))
            out.append((u, v, 7.0, fu, fv))
            turned += u * fv - v * fu
    pull = 0.5 * turned / (yu - yl)                                                        # a pull at each upper key and a push at each lower, that hold the wall's
    return out + [(side * x, y, r, way * pull, 0.0) for side in (1.0, -1.0) for (x, y), way in (((xu, yu), 1.0), ((xl, yl), -1.0))]


def _plate(outline, thick, more, share, land=()):
    """A plate a motor is screwed on, (across, up): its outline, its thickness, `more` holes (u, v, r), what `share` of its room it may keep, what more `land` there is.
    known(shape: a motor's flange's land and what it is held within, mm)"""
    from tools.render import heliquad_barrel as barrel, heliquad_knot as knot
    _shear, bends, twists = _asked()
    y, (half, _tall, air), (hole, high, r) = form.BOOM_Y, knot.KEYED, barrel.LIGHT
    keys = [(side * u, v, half + air) for u, v in knot.KEYS for side in (1.0, -1.0)]
    round_ = [(0.0, y, 12.0), *((u, v, barrel.PILLAR[1]) for u, v in barrel.rods()), *((side * barrel.CLOSED[0], barrel.CLOSED[1], barrel.PILLAR[1]) for side in (1.0, -1.0)), *(
        (side * hole, y + high, r) for side in (1.0, -1.0)), *more]
    squares = [((u + q, v), (u, v + q), (u - q, v), (u, v - q)) for u, v, q in keys]
    lands = [*land, (0.0, y, 23.6), *((u, v, r_ + LAND) for u, v, r_ in round_[1:]), *((u, v, q + 0.5 * LAND) for u, v, q in keys)]
    return Piece(outline, (*(_round(u, v, r_) for u, v, r_ in round_), *squares), thick, 2.0, share, tuple(lands), ((0.0, y, 20.0),), _keyed(bends, twists))


def outer():
    """The outer plate of a knot, whole under its pillars' gussets. known(shape: how broad it is there)"""
    from tools.render import heliquad_barrel as barrel, heliquad_knot as knot
    (wide, foot, top, off), (_tall, out) = knot.OUTER, knot.GUSSET
    gussets = tuple((x, y + math.copysign(k * out / 3.0, form.BOOM_Y - y), 5.0) for x, y in barrel.rods() for k in range(4))
    return _plate(((wide, foot + off), (wide, top - off), (wide - off, top), (off - wide, top), (-wide, top - off), (-wide, foot + off), (off - wide, foot), (wide - off, foot)), barrel.PLATE, (), 0.55, gussets)


def inner():
    """A barrel's own end, its rim the barrel's wall: known(shape: a millimetre within that's outside)."""
    from tools.render import heliquad_barrel as barrel, heliquad_frame as frame, heliquad_placed as placed, heliquad_shells as shells
    more = [(*placed.TRUNK, placed.TRUNK_R + barrel.EASY), *((x, y, 2.0) for x, y in shells.fixed())]
    outline = tuple(frame.ringed(barrel.END - barrel.PLATE))
    piece = _plate(outline, barrel.PLATE, more, 0.62)
    return piece._replace(loads={**piece.loads, 'a turn': _walled(outline, _asked()[0])})


#: The pieces by their names in the table.
PIECES = {'HATCH': hatch, 'OUTER': outer, 'INNER': inner}


def stood(rings, plane, high):
    """The prism of `rings` - its outline, then its pockets - stood `high` on a sketch."""
    solid = plane.polyline(rings[0]).close().extrude(high)
    return solid.newObject([solid.val().cut(*(v for ring in rings[1:] for v in plane.polyline(ring).close().extrude(high).vals()))]) if rings[1:] else solid


def pocketed(rings, plane, high):
    """[what is cut] for the pockets of `rings`, all but their outline, `high` through."""
    return [plane.polyline(ring).close().extrude(high) for ring in rings[1:]]


def _within(ring, u, v):
    """Which of the places (u, v) lie within the closed `ring` of corners: known(form: a ray's crossings, an odd count of them)."""
    import numpy as np
    out = np.zeros(u.shape, bool)
    for a, b in zip(ring, (*ring[1:], ring[0])):
        if a[1] != b[1]:
            out ^= ((a[1] > v) != (b[1] > v)) & (u < (b[0] - a[0]) * (v - a[1]) / (b[1] - a[1]) + a[0])
    return out


@functools.cache
def case(name):
    """The case of the piece `name` (`topo.case`), and where its first voxel's corner is, mm."""
    import numpy as np
    from scipy import ndimage
    from tools.render import topo
    piece = PIECES[name]()
    h, outline = piece.voxel, np.array(piece.outline)
    lo = outline.min(axis=0) - h
    count = np.ceil((outline.max(axis=0) + h - lo) / h).astype(int)
    u, v = np.meshgrid(*[lo[k] + (np.arange(count[k]) + 0.5) * h for k in range(2)], indexing='ij')
    room = _within(piece.outline, u, v)
    whole = room.copy()
    for ring in piece.openings:
        room &= ~_within(ring, u, v)
    rim = whole & ~np.asarray(ndimage.binary_erosion(whole, iterations=max(1, round(RIM / h))), bool)

    def spot(row):
        """The voxels within a circle (u, v, radius)."""
        return room & (np.hypot(u - row[0], v - row[1]) < row[2])
    kept = np.any([rim & room, *(spot(row) for row in piece.lands)], axis=0)
    told = SAFE * h / piece.thick                                                        # a voxel's slab carries what the whole thickness does

    def part(a, b, r, fu, fv):
        return spot((a, b, r))[:, None, :], told * np.array([fu, 0.0, fv]), np.zeros(3), np.array([a - lo[0], 0.5 * h, b - lo[1]])
    held = np.any([spot(row) for row in piece.held], axis=0) if any(spot(row).any() for row in piece.held) else kept
    more: Any = {'thin': True, 'reach': REACH}
    return topo.case('heliquad %s' % name.lower(), room[:, None, :], kept[:, None, :], held[:, None, :], [[part(*p) for p in parts] for parts in piece.loads.values()], h, piece.share,
                     extruded=True, **more), lo


def shaped(name):
    """What the optimiser makes of the piece `name` (`topo.shaped`)."""
    from tools.render import topo
    return topo.shaped(case(name)[0])


def sheet():
    """How thick a sheet of bars at 45 degrees, as the frame's own reckoning takes the hatch for, is as stiff in shear as the hatch is as it is shaped, mm."""
    import numpy as np
    from tools.render import heliquad_frame as frame, heliquad_hatch as laid, knee_topo as kt, topo, topo_solve
    c, got, (young, _shear, _nu) = case('HATCH')[0], shaped('HATCH'), frame.filament(lying=True)
    (_mesh, basis, cells, fixed, each), solid = topo.meshed(c), got['solid']
    own = np.where(solid[tuple(cells.T)], 1e-6 * young, 1e-6 * young * topo.VOID)
    free = np.setdiff1d(np.arange(basis.N), fixed)
    load, more = each[0], {'thin': True}
    moved = topo_solve.moved(basis, kt.unit(c['h']), own, [load], free, [None], **more)[0]
    half, end, _high, thick = laid.shut()
    work = 0.5 * float(np.asarray(load) @ np.asarray(moved)) * thick / (c['h'] * SAFE ** 2)               # a voxel's slab bears SAFE times its share, and moves SAFE times as far
    return _asked()[0] ** 2 * 4.0 * half * end / (2.0 * 0.25 * 1e-6 * young * work)


def rings(name):
    """[((u, v) mm, ...)]: the piece's own outline, as it is asked, then its pockets', smooth, a corner told where a ring turns off a straight line; the openings are not among them."""
    from tools.render import topo_outline, topo_rings
    piece, (c, lo) = PIECES[name](), case(name)
    (_z0, _z1, found), = topo_outline.runs(shaped(name)['solid'], c['h'], FINE, EASED)
    laid = [topo_rings.eased(topo_rings.smooth([(float(lo[0] + a), float(lo[1] + b)) for b, a in ring])) for ring in found]
    middles = [(sum(p[0] for p in hole) / len(hole), sum(p[1] for p in hole) / len(hole)) for hole in piece.openings]
    pockets = [ring for ring in laid if len(ring) > 2 and abs(topo_rings.area(ring)) > LEAST_MM2 and not any(topo_rings.holds(ring, at) for at in middles)]
    whole = max(pockets, key=lambda ring: abs(topo_rings.area(ring)), default=())
    return [tuple(piece.outline), *(ring for ring in sorted(pockets, key=lambda ring: -abs(topo_rings.area(ring))) if abs(topo_rings.area(ring)) < 0.5 * abs(topo_rings.area(piece.outline)) or ring is not whole)]


def text(found):
    """The table of {a piece's name: its rings}."""
    rows = ['"""%s"""' % NOTICE, '# A piece: its outline, then its pockets: [(u, v)] mm - a hatch across the hull and along it, a plate across it and up.']
    for name, held in found.items():
        rows += ['%s = (' % name, *('    (' + ', '.join('(%g, %g)' % p for p in ring) + '),' for ring in held), ')']
    return '\n'.join([*rows, ''])


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('pieces', nargs='*', default=list(PIECES), help='some of: ' + ', '.join(PIECES))
    parser.add_argument('--write', action='store_true', help='their outlines laid in heliquad_shape_rows.py')
    args = parser.parse_args(argv)
    import numpy as np
    from machine.body import mechatronics
    from tools.dev import background
    from tools.render import heliquad_frame
    background.guarded(heliquad_frame.HELD_GB, alone=True)
    for name in args.pieces:
        (c, _lo), got = case(name), shaped(name)
        piece, room, solid = PIECES[name](), np.asarray(c['room']), np.asarray(got['solid'])
        gram = c['h'] ** 2 * piece.thick * float(mechatronics.materials()['paht_cf_kg_m3']) * 1e-6
        print('%-6s %.0f g of %.0f, %.1f times over %.0f times its loads, cut at %.1f, %d lost' % (
            name, float(solid.sum()) * gram, float(room.sum()) * gram, got['margin'], SAFE, got['level'], got['lost']), flush=True)
    if args.write:
        with open(PATH, 'w', encoding='utf-8', newline='\n') as f:
            f.write(text({name: rings(name) for name in PIECES}))
    return 0


if __name__ == '__main__':
    sys.exit(main())
