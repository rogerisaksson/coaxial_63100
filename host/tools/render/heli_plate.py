#!/usr/bin/env python3
"""The 700 class helicopter's sides shaped by their loads: a thick print with pockets, as a table.

    python -X utf8 tools/render/heli_plate.py             # the side shaped: what it weighs and how many times over it carries
    python -X utf8 tools/render/heli_plate.py --write     # ... and its outline laid in plate_rows.py
    python -X utf8 tools/render/heli_plate.py --laid      # how many times over the outline as it is laid carries, each load named

The room is the form's outline (`form.SIDE`), what holds it the gear's screws, what is kept the lands round every screw (`form.SCREWS`), the
legs' edges and the tray's rail; the loads are half the craft's, a side's own (`loads`). The tree's optimiser shapes it (`topo`, extruded: each
column through one density), in the frame's filament, which carries SAFE times each: it prints lying, its layers along the loads. The cut's
smoothed rings (`topo_outline`) are the table CAD stands (`heli_frame`).
"""
import argparse
import functools
import os
import sys
from typing import NamedTuple

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.aircraft.heli_form import form  # noqa: E402
from machine.body import mechatronics  # noqa: E402
from tools.render.cad_shapes import MM  # noqa: E402

#: The most memory its finite elements may hold, GB: the system itself refuses the process more (`background.guarded`).
HELD_GB = 6.0
#: The voxel, mm, a side one through; what share of its room it may keep; how many times over it is to carry; a screw's land's radius, mm.
H_MM, SHARE, SAFE, LAND_MM = 3.0, 0.42, 2.0, 7.0
#: How many voxels a density is spread over - a rib is that broad at the least -, how the cut's edge is eased, voxels, and in how many steps a
#: voxel; how deep a rail the tray lies on is kept, mm.
REACH, EASED, FINE, RAIL_MM = 3.0, 0.9, 4, 6.0
#: The legs are broad and hollow: their edge is kept, so broad, mm - the front one's up to its rail, the rear one's to the boom's clamps.
FRONT_MM, REAR_MM, RIM_MM = 60.0, 124.0, 10.0
#: What the craft is asked: g up its mast on its whole pitch, and the share of that its upper bearing takes; the most its law lets its blades bend its mast by,
#: N m, twice that as the two of them push by turns (`heli700.airframe.BENDS_NM`), and the rad/s2 of pitch it turns it by in the mean; g as it is dropped on
#: one leg, half as much along; g of its packs then, and as it lands on its nose.
LIFT_G, UPPER_SHARE, PITCH_RAD_S2, MAST_NM, LAND_G, NOSE_G = 8.0, 0.3, 290.0, 200.0, 10.0, 20.0
#: The tail's thrust at the most, a servo's push at its horn, stalled, N; the share of the tail's side load a side's own screws of the clamps take.
TAIL_N, SERVO_N, TAIL_SHARE = 101.0, 235.0, 0.5
#: A side's thickness, mm; the pitch of the boom's root's pull in the lift, N m.
THICK_MM, DROOP_NM = MM * (form.SIDE.outside - form.SIDE.inside), 8.5
#: How far off the line past it a corner of a ring lies that is told, mm, and to how many decimals; how long the wiggles are that are evened out of
#: a ring, mm; the least pocket that is one, mm2; the fewest corners a ring is told in.
OFF_MM, DIGITS, SMOOTH_MM, LEAST_MM2, CORNERS = 0.12, 1, 5.0, 40.0, 16
G_M_S2 = float(mechatronics.environment(None)['g_m_s2'])
PATH = os.path.join(os.path.dirname(os.path.abspath(form.__file__)), 'plate_rows.py')
NOTICE = "The 700 class helicopter's sides' outline: written by host/tools/render/heli_plate.py, not by hand."


class Hung(NamedTuple):

    """What hangs on the sides: its mass, kg, and how far from the mast its middle is, m."""

    kg: float
    off: float


#: The whole, its packs, its boom, the belt in that, the tail's end: as `heli_solids` weighs them.
WHOLE_KG, PACKS = 6.40, Hung(kg=1.815, off=0.135)
BOOM, BELT, TAIL = Hung(kg=0.168, off=0.50), Hung(kg=0.020, off=0.49), Hung(kg=0.200, off=0.97)


def _screws():
    """The side's screws by what each holds, the skids' two legs apart."""
    behind, ahead = (tuple(p for p in form.SCREWS['skid'] if (p[0] > 0.0) == way) for way in (False, True))
    return {**{k: v for k, v in form.SCREWS.items() if k != 'skid'}, 'front': ahead, 'rear': behind}


def loads():
    """{a load's name: [(the screws it acts at, N ahead, N up, N m of pitch, nose up)]} on one side."""
    half, g = 0.5, G_M_S2
    tail_nm, pack_nm = (half * PITCH_RAD_S2 * sum(part.kg * part.off ** 2 for part in parts) for parts in ((BOOM, BELT, TAIL), (PACKS,)))
    lower, upper = form.SCREWS['gear'], form.SCREWS['upper']
    apart = upper[0][1] - 0.5 * (lower[0][1] + lower[-1][1])
    couple = TAIL_N * -form.TAIL.z / (form.SIDE.inside + form.SIDE.outside)           # the tail's thrust times its arm, over the sides' distance
    leg, packs = half * WHOLE_KG * LAND_G * g, half * PACKS.kg * NOSE_G * g
    behind = BOOM.kg + BELT.kg + TAIL.kg
    return {
        'up the mast': [('upper', 0.0, half * WHOLE_KG * LIFT_G * g * UPPER_SHARE, 0.0), ('rail', 0.0, -half * PACKS.kg * LIFT_G * g, 0.0),
                        ('boom', 0.0, -half * behind * LIFT_G * g, DROOP_NM)],
        'pitch': [('upper', half * MAST_NM / apart, 0.0, 0.0), ('boom', 0.0, 0.0, tail_nm), ('rail', 0.0, 0.0, pack_nm)],
        "the tail's thrust": [('boom', TAIL_SHARE * couple, 0.0, 0.0)],
        'the front leg': [('front', -half * leg, leg, 0.0)], 'the rear leg': [('rear', half * leg, leg, 0.0)],
        'the packs ahead': [('rail', -packs, 0.0, 0.0)], 'the packs down': [('rail', 0.0, -packs, 0.0)],
        'a servo': [('servo', 0.0, SERVO_N, 0.0)]}


def _within(ring, z, y):
    """Which of the places (z, y) lie within the closed `ring` of corners: known(form: a ray's crossings, an odd count of them)."""
    import numpy as np
    out = np.zeros(z.shape, bool)
    for a, b in zip(ring, np.roll(ring, -1, axis=0)):
        if a[1] != b[1]:
            out ^= ((a[1] > y) != (b[1] > y)) & (z < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0])
    return out


def _web(z, y):
    """Which of the places (z, y) lie where a rear servo's horn and rod go by outside the side (`form.GROOVE`): a web there, thinner than the side, that
    carries with it and is no part of what is shaped."""
    import numpy as np
    aft, ahead, foot, _floor = MM * np.array(form.GROOVE)
    return _within(MM * np.array(form.SIDE.outline), z, y) & (z > aft) & (z < ahead) & (y > foot) & ~_within(MM * np.array(form.SIDE.window), z, y)


def _webbed():
    """How thick the web is, a share of the side."""
    return (form.GROOVE.floor - form.SIDE.inside) / (form.SIDE.outside - form.SIDE.inside)


def _padded(z, y):
    """How thick the side is at the places (z, y), a share of its thickness: more where it is padded (`form.PAD`)."""
    import numpy as np
    return np.where(_within(MM * np.array(form.PAD.outline), z, y), 1.0 + MM * form.PAD.thick / THICK_MM, 1.0)


def _grid():
    """(the z and the y of every voxel's middle, the (z, y) of the first one's corner), mm."""
    import numpy as np
    outline = MM * np.array(form.SIDE.outline)
    lo = outline.min(axis=0) - H_MM
    count = np.ceil((outline.max(axis=0) + H_MM - lo) / H_MM).astype(int)
    z, y = np.meshgrid(*[lo[k] + (np.arange(count[k]) + 0.5) * H_MM for k in range(2)], indexing='ij')
    return z, y, lo


@functools.lru_cache(maxsize=2)
def case(share=SHARE):
    """The side's case (`topo.case`) and the (z, y) mm its first voxel's corner stands at."""
    import numpy as np
    from scipy import ndimage
    from machine.body import structural
    from tools.render import topo
    z, y, lo = _grid()
    room = _within(MM * np.array(form.SIDE.outline), z, y) & ~_within(MM * np.array(form.SIDE.window), z, y)
    web = _web(z, y)
    room = room & ~web
    lands = {name: np.any([np.hypot(z - MM * a, y - MM * b) < LAND_MM for a, b in at], axis=0) & room for name, at in _screws().items()}
    rail = room & (z > MM * form.TRAY.aft) & (y > MM * form.TRAY.foot - RAIL_MM) & (y < MM * form.TRAY.foot)
    within = np.asarray(ndimage.binary_erosion(room, iterations=round(RIM_MM / H_MM)), bool)
    legs = room & (y < np.where(z < 0.0, REAR_MM, FRONT_MM)) & ~within
    told = SAFE * H_MM / THICK_MM                                # a voxel's slab carries what the side's whole thickness does

    def part(name, ahead, up, pitch):
        at = MM * np.mean(_screws()[name], axis=0) - lo
        return (lands[name][:, None, :], told * np.array([ahead, 0.0, up]), told * np.array([0.0, MM * pitch, 0.0]), np.array([at[0], 0.5 * H_MM, at[1]]))
    kept = np.any([*lands.values(), rail, legs], axis=0)
    return (topo.case('heli side', room[:, None, :], kept[:, None, :], lands['gear'][:, None, :], [[part(*p) for p in parts] for parts in loads().values()],
                      H_MM, share, extruded=True, thin=True, reach=REACH, mounted=(web * _webbed() * MM * structural.PAHT_CF[0])[:, None, :]), lo)


def carries(rings):
    """{a load's name: how many times over the side of these `rings`, mm, carries it}, SAFE of them asked: its voxels solved anew, whole
    where a ring covers their middle."""
    import numpy as np
    from machine.body import structural
    from tools.render import knee_topo as kt, topo, topo_solve
    c, _lo = case()
    z, y, _lo = _grid()
    held = np.logical_xor.reduce([_within(np.array(ring), z, y) for ring in rings]) & c['room'][:, 0, :]
    mesh, basis, cells, fixed, each = topo.meshed(c)
    solid, e0, web = held[cells[:, 0], cells[:, 2]], MM * structural.PAHT_CF[0], _web(z, y)[cells[:, 0], cells[:, 2]]
    free, k0 = np.setdiff1d(np.arange(basis.N), fixed), kt.unit(H_MM)
    young = np.where(web, e0 * _webbed(), np.where(solid, e0 * _padded(z, y)[cells[:, 0], cells[:, 2]], e0 * topo.VOID))
    read, out = solid & topo.read_in(c, cells, c['kept'][tuple(cells.T)]), {}
    for name, load, moved in zip(loads(), each, topo_solve.moved(basis, k0, young, each, free, [None] * len(each), thin=True)):
        worst = kt.stresses(basis, mesh, k0, young, [load], fixed, H_MM, e0=e0, moved=[moved, -moved])[:, 0][read | web].max()
        out[name] = SAFE * structural.PAHT_CF[2] / float(worst)
    return out


def rings(share=SHARE):
    """[[(z, y) mm]]: the shaped side's outline, then its pockets', smooth and within its room; a corner told where a ring turns off a
    straight line."""
    from tools.render import topo, topo_outline
    c, lo = case(share)
    (_z0, _z1, found), = topo_outline.runs(topo.shaped(c)['solid'], H_MM, FINE, EASED)
    out = [_eased(_kept_in(_smooth([(float(lo[0] + across), float(lo[1] + deep)) for deep, across in ring]))) for ring in found]
    return sorted((ring for ring in out if len(ring) > 2 and abs(_area(ring)) > LEAST_MM2), key=lambda ring: -abs(_area(ring)))


def _area(ring):
    return 0.5 * sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(ring, ring[1:] + ring[:1]))


def _kept_in(ring):
    """The `ring` with what lies out of the side's outline brought to the nearest place on that."""
    import numpy as np
    p, corners = np.array(ring), MM * np.array(form.SIDE.outline)
    way = np.roll(corners, -1, axis=0) - corners
    share = np.clip(((p[:, None] - corners) * way).sum(axis=2) / (way * way).sum(axis=1), 0.0, 1.0)
    near = corners + share[..., None] * way
    best = np.hypot(*(p[:, None] - near).transpose(2, 0, 1)).argmin(axis=1)
    return list(map(tuple, np.where(_within(corners, p[:, 0], p[:, 1])[:, None], p, near[np.arange(len(p)), best])))


def _smooth(ring):
    """The `ring` a point a mm with what turns within SMOOTH_MM of it evened out, and as wide as it was: the grid's steps along a slant
    are no edge to print."""
    import numpy as np
    p = np.array([*ring, ring[0]])
    along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    n = max(CORNERS, round(along[-1]))
    at = np.arange(n) * along[-1] / n
    q = np.stack([np.interp(at, along, p[:, k]) for k in range(2)], 1)
    keeps = np.exp(-2.0 * (np.pi * SMOOTH_MM * np.fft.fftfreq(n, along[-1] / n)) ** 2)
    keeps = keeps * (2.0 - keeps)                                # once more what the first pass took: a small pocket keeps its size
    return list(map(tuple, np.fft.ifft(np.fft.fft(q, axis=0) * keeps[:, None], axis=0).real))


def _eased(ring):
    """The `ring` without the corners that lie within OFF_MM of the line past them (Douglas and Peucker's), from its two farthest apart."""
    import numpy as np
    p = np.array(ring)
    far = int(np.argmax(np.hypot(*(p - p[0]).T)))

    def kept(a, b):
        if b - a < 2:
            return []
        way = p[b % len(p)] - p[a]
        off = np.abs(way[0] * (p[a + 1:b, 1] - p[a, 1]) - way[1] * (p[a + 1:b, 0] - p[a, 0])) / max(float(np.hypot(*way)), 10.0 ** -DIGITS)
        k = a + 1 + int(np.argmax(off))
        return [*kept(a, k), k, *kept(k, b)] if off.max() > OFF_MM else []
    told = [(round(float(p[k, 0]), DIGITS), round(float(p[k, 1]), DIGITS)) for k in (0, *kept(0, far), far, *kept(far, len(p)))]
    return [a for a, b in zip(told, told[1:] + told[:1]) if a != b]


def outline():
    """[[(z, y)]] mm: the side's rings as they are laid, the first its outline."""
    from machine.aircraft.heli_form import plate_rows
    return plate_rows.RINGS


def text(found):
    """The table of the rings `found`."""
    rows = ['    (' + ', '.join('(%g, %g)' % p for p in ring) + '),' for ring in found]
    return '\n'.join(['"""%s"""' % NOTICE, "# Its outline, then its pockets: [(z, y)] mm, the helicopter's own axes.", 'RINGS = (', *rows, ')', ''])


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    p.add_argument('--share', type=float, default=SHARE)
    p.add_argument('--write', action='store_true', help='its outline laid in plate_rows.py')
    p.add_argument('--laid', action='store_true', help='how many times over the outline as it is laid carries each load')
    args = p.parse_args(argv)
    from tools.dev import background
    background.guarded(HELD_GB, alone=True)
    if args.laid:
        for name, times in carries(outline()).items():
            print('%-20s %.1f times over, %.0f asked' % (name, times, SAFE))
        return 0
    from machine.body import mechatronics
    from tools.render import topo
    c, _lo = case(args.share)
    got = topo.shaped(c)
    gram = H_MM ** 2 * THICK_MM * float(mechatronics.materials()['paht_cf_kg_m3']) / MM ** 2
    print('share %.2f: %.0f g of %.0f, %.1f times over %.0f times its loads, cut at %.1f, %d lost' % (
        args.share, float(got['solid'].sum()) * gram, float(c['room'].sum()) * gram, got['margin'], SAFE, got['level'], got['lost']))
    if args.write:
        with open(PATH, 'w', encoding='utf-8', newline='\n') as f:
            f.write(text(rings(args.share)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
