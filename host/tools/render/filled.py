"""How each print is filled: lines round every face and a gyroid core, the lightest that holds.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/filled.py [--write] [PIECE ...]
    got = filled.read('yoke')        # {(lines, fill): (its walls' margin, its core's, g)}, the solid's among them
    row = filled.chosen(got)         # {'lines', 'fill', 'margin', 'solid', 'kg'}: the lightest that holds, else the solid
    rows = filled.stated()           # the build's own, `machine/body/fills/`, as `--write` left them

A print is read through the elements as `fe_prints` reads it - its own case, or held where it bears and loaded where its drive or a
hand bears - but filled: a voxel within the lines of a face is solid, one deeper is the core, a share of the solid's modulus
(`stiffness`). The print's margin is the least of two past `structural.MARGIN`: the lines' stress against the print's allowable, along its
layers and across them, and the core's own against what an open cell of its fill takes (`strength`). Roofs and floors are as thick
as its walls. A piece no load is laid on is told so and filled as the build's `[frame]` fills any other.
"""
import argparse
import functools
import json
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import knee_topo as kt  # noqa: E402
from tools.render import topo, topo_solve  # noqa: E402

#: A line's width as the nozzle lays it, mm; the fillings tried, the lightest first: lines round every face and the core's fill, and
#: all solid. Three lines and 0.15 is what a slicer takes unasked.
LINE_MM, SOLID = 0.42, (0, 1.0)
FILLS = ((3, 0.15), (5, 0.25), (8, 0.40), (12, 0.40), (16, 0.60), SOLID)
#: How many times over `structural.MARGIN` a filling carries its loads to be chosen: a tenth over, for the robot weighs more as its
#: prints are filled and its loads go with its weight.
ENOUGH = 1.1
#: A gyroid core's modulus of its fill f, a share of the solid's: f - (1 - f)^0.77 f^1.2 (printed coupons, Applied Sciences 12, 2180,
#: eq. 12); its strength, a share of the solid's: 0.3 f^1.5, Gibson and Ashby's open cell, the low side of what coupons take.
STIFF, STRONG = (0.77, 1.2), (0.3, 1.5)
#: How many cells a voxel's side is parted in to tell how much of it is lines; the least share of a voxel that is read as lines, or core.
FINE, TRACE = 3, 0.05
#: Where the build's rows are kept, a build a file.
FOLDER = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'machine', 'body', 'fills')


def stiffness(fill):
    """The core's modulus at `fill`, a share of the solid's."""
    return 1.0 if fill >= 1.0 else fill - (1.0 - fill) ** STIFF[0] * fill ** STIFF[1]


def strength(fill):
    """The core's strength at `fill`, a share of the solid's."""
    return 1.0 if fill >= 1.0 else STRONG[0] * fill ** STRONG[1]


def lined(room, h, lines):
    """[across, up, deep]: how much of each of a room's voxels (bool, `h` mm a side) lies within `lines` lines of a face; every one whole
    where there are none (SOLID)."""
    import numpy as np
    from scipy import ndimage
    if not lines:
        return np.ones(room.shape)
    fine: Any = room
    for axis in range(3):
        fine = np.repeat(fine, FINE, axis)
    far: Any = ndimage.distance_transform_edt(np.pad(fine, 1))
    far = (far[1:-1, 1:-1, 1:-1] - 0.5) * h / FINE       # to a cell's middle from the nearest cell outside, half a cell off
    n = room.shape
    return np.clip((lines * LINE_MM - far) / (h / FINE) + 0.5, 0.0, 1.0).reshape(
        n[0], FINE, n[1], FINE, n[2], FINE).mean(axis=(1, 3, 5))


def held(c, fills=FILLS):
    """{(lines, fill): (the lines' margin, the core's, g)} of one `topo` case filled each way of `fills`: the core's None where there
    is none."""
    import numpy as np
    from machine.body import structural
    mesh, basis, cells, fixed, loads = topo.meshed(c)
    own, stiff = topo.own_voxels(c, cells)
    free, k0 = np.setdiff1d(np.arange(basis.N), fixed), kt.unit(c['h'])
    e0, allow = 1e3 * structural.PAHT_CF[0], structural.PAHT_CF[2]
    at = tuple(cells.T)
    seen, starts, out = own & topo.read_in(c, cells, c['kept'][at]), [None] * len(loads), {}
    for lines, fill in fills:
        share = lined(c['room'], c['h'], lines)[at]
        young = np.where(own, e0 * (share + (1.0 - share) * stiffness(fill)), stiff)
        moved = topo_solve.moved(basis, k0, young, loads, free, starts)
        s = kt.stresses(basis, mesh, k0, young, loads, fixed, c['h'], e0=e0, moved=moved + [-u for u in moved])
        walls, core = seen & (share > TRACE), seen & (share < 1.0 - TRACE)
        along, across = (float(s[walls, k].max(initial=1e-9)) for k in (0, 3))
        crushed = float((s[core, 0] * stiffness(fill)).max(initial=1e-9))
        grams = float((share + (1.0 - share) * fill)[own].sum()) * c['h'] ** 3 * 1e-9 * kt.DENSITY * 1e3
        out[lines, fill] = (min(allow / along, kt.ACROSS_SHARE * allow / across),
                            allow * strength(fill) / crushed if core.any() and fill < 1.0 else None, grams)
    return out


def cases(name):
    """(what its loads rest on, its `topo` cases): the print `name` as `fe_prints` reads it, a trunk's yoke by its own sketch."""
    import importlib
    from tools.render import fe_prints
    if name in fe_prints.CASES:
        module, called = fe_prints.CASES[name]
        return 'case', [importlib.import_module('tools.render.' + module).cases(topo.PLACES[0])[called]]
    if name == 'trunk yoke':
        from tools.render import trunk_shaped
        return 'case', [trunk_shaped.cases()['yoke']]
    got = fe_prints.case(name)
    return got['loads'], got['case'] or []


def read(name, fills=FILLS):
    """(what its loads rest on, {(lines, fill): (the lines' margin, the core's, g)}): the least over the print's cases; {} where no load is
    laid on it."""
    rests, some = cases(name)
    each = [held(c, fills) for c in some]
    if not each:
        return rests, {}
    least = lambda k, f: min((e[f][k] for e in each if e[f][k] is not None), default=None)
    return rests, {f: (least(0, f), least(1, f), each[0][f][2]) for f in fills}


def chosen(got, enough=ENOUGH):
    """{'lines', 'fill', 'margin', 'solid'}: of a print's fillings (`read`'s) the lightest whose lines and core both carry its loads
    `enough` times over, else all solid; and what it carries so, and solid."""
    solid = got[SOLID][0]
    margin = {f: min(m for m in row[:2] if m is not None) for f, row in got.items()}
    lines, fill = min((f for f in got if margin[f] >= enough), key=lambda f: got[f][2], default=SOLID)
    return {'lines': lines, 'fill': fill, 'margin': round(margin[lines, fill], 2), 'solid': round(solid, 2)}


@functools.lru_cache(maxsize=None)
def stated(robot=None):
    """{print: its row (`chosen`'s and what its loads rest on)} of the build `robot`, the one laid else; {} where it has none."""
    import tomllib
    from machine.body import mechatronics
    path = os.path.join(FOLDER, (robot or mechatronics.ROBOT) + '.toml')
    if not os.path.exists(path):
        return {}
    with open(path, 'rb') as f:
        return tomllib.load(f)


def told(rows):
    """The rows as the build's file holds them."""
    head = ('# How each print of the build is filled: written by host/tools/render/filled.py, not by hand.\n'
            '# Lines of %.2f mm round every face - none: all solid - and the gyroid core\'s fill; how many times over the safety factor it\n'
            '# carries its loads so, and all solid; what those loads rest on: a case of its own, its drive\'s measured axes (directional),\n'
            '# each joint\'s largest laid every way (envelope), a drive\'s peak, which only bounds it, or a hand\'s press.\n' % LINE_MM)
    return head + ''.join('\n["%s"]\n%s\n' % (name, '\n'.join('%s = %s' % (k, json.dumps(v)) for k, v in row.items()))
                          for name, row in sorted(rows.items()))


def main(argv=None):
    from machine.body import mechatronics
    from tools.render import prints, upper_printed
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('names', nargs='*', help="prints (`prints`'), every one by default")
    parser.add_argument('--write', action='store_true', help="keep them as the build's own")
    args = parser.parse_args(argv)
    rows = dict(stated())
    for name in args.names or [p[0] for p in prints.PIECES + prints.trunk() + upper_printed.rows()]:
        try:
            rests, got = read(name)
        except Exception as fault:                       # told and passed: one print's fault reads no other
            print('%-28s %s: %s' % (name, type(fault).__name__, fault), flush=True)
            continue
        if not got:
            print('%-28s no load is laid on it (%s)' % (name, rests), flush=True)
            continue
        rows[name] = dict(chosen(got), loads=rests)
        print('%-28s %s' % (name, json.dumps(rows[name])), flush=True)
    if args.write:
        os.makedirs(FOLDER, exist_ok=True)
        with open(os.path.join(FOLDER, mechatronics.ROBOT + '.toml'), 'w', encoding='utf-8', newline='\n') as f:
            f.write(told(rows))
    return 0


if __name__ == '__main__':
    sys.exit(main())
