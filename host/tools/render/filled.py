"""How each print is filled: so many lines round every face that they alone carry its loads.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/filled.py [--write] [--part 3/16] [PIECE ...]
    got = filled.read('yoke')        # {lines: (its walls' margin, g)}, all solid (SOLID) among them
    row = filled.chosen(got)         # {'lines', 'fill', 'margin', 'solid'}: the fewest lines that hold, else all solid
    rows = filled.stated()           # the build's own, `machine/body/fills/`, as `--write` left them

A print's strength means nothing unless the drives sit clamped in it: each is read with them mounted, or not at all (`fe_prints`).

A print is read through the elements as `fe_prints` reads it - its own case, or held where it bears and loaded where its drive or a
hand bears - but walled: a voxel within the lines of a face is solid, one deeper is the gyroid core CORE, and that is counted as nothing
(NOTHING of the solid's modulus, no more than keeps the walls' numbers apart). What coupons tell of a printed gyroid is its stiffness;
its strength is told by none, and counted by an open cell's it gave way before the walls did. So the walls bear all of it, and the core
holds them apart. The print's margin is past `structural.MARGIN`: the lines' stress against the print's allowable, along its layers and
across them. Roofs and floors are as thick as its walls. Nothing is read while one of the prints asked for is not one closed solid
(`bodied.loose`). A piece no load is laid on is told so and filled as the build's `[frame]` fills any other. `--part` reads the k-th of n
shares of them: a machine each (`.github/workflows/prints.yml`).
"""
import argparse
import functools
import json
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import knee_loads as kl, knee_topo as kt  # noqa: E402

#: A line's width as the nozzle lays it, mm; the lines round every face tried, the fewest first, and all solid; the core's fill inside them,
#: and what it is counted as, a share of the solid's modulus.
LINE_MM, SOLID, CORE, NOTHING = kl.LINE, 0, 0.15, 4e-3
LINES = (3, 5, 6, 8, 10, 12, 14, 17, SOLID)
#: How many times over `structural.MARGIN` a filling carries its loads to be chosen: a tenth over, for the robot weighs more as its
#: prints are filled and its loads go with its weight.
ENOUGH = 1.1
#: How much of what a print bears all solid its lines must bear where that is less than ENOUGH: what more of them would bear is not there to be had.
NEARLY = 0.97
#: The voxels a print is read on, mm, or how many at the most: four lines of the nozzle a side, a line a small cell (`cut_cells`).
VOXEL_MM, CELLS = 2.4, 200000
#: Where the build's rows are kept, a build a file.
FOLDER = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'machine', 'body', 'fills')


def held(c, lines=LINES):
    """{lines: (their margin, g)} of one `topo` case with so many round every face."""
    import numpy as np
    from tools.render import case_read
    got = case_read.opened(c)
    deep, out = case_read.depths(got), {}
    for n in lines:
        walls = deep < (n * LINE_MM if n else np.inf)
        share = case_read.borne(got, case_read.kept(got, walls, NOTHING), got.part & walls)
        out[n] = (case_read.margin(got, share), case_read.grams(got, np.where(walls, 1.0, CORE)))
    return out


def breaks(margin):
    """How many times the worst load measured a print of this `margin` breaks at: its stress against what the filament's bars part at,
    conditioned (`materials.toml` [filament]), along the layers or across them, whichever is nearer - `margin` 1 is what the build allows,
    a share of that under loads `structural.MARGIN` times those measured."""
    from machine.body import mechatronics, structural
    along, across, *_rest, lost = mechatronics.materials()['filament']['paht_cf']
    allow = structural.PAHT_CF[2]
    return margin * structural.MARGIN * (1.0 - lost) * min(along / allow, across / (kt.ACROSS_SHARE * allow))


def cases(name, voxel=None, cells=None):
    """(what its loads rest on, its `topo` cases): the print `name` as `fe_prints` reads it, a trunk's yoke by its own sketch; on voxels of
    `voxel` mm where its sketch lays them, on `cells` of them at the most where its region does, else as either tells."""
    import importlib
    from tools.render import cut_cells, fe_prints
    if name in fe_prints.CASES:
        module, called = fe_prints.CASES[name]
        return 'case', [importlib.import_module('tools.render.' + module).one(called, voxel=voxel)]
    if name == 'trunk yoke':
        from tools.render import trunk_shaped
        return 'case', [trunk_shaped.one('yoke', voxel=voxel)]
    got = fe_prints.case(name, cells or fe_prints.CELLS)
    return got['loads'], [cut_cells.laid(c, got['solid']) for c in got['case'] or []]


def read(name, lines=LINES):
    """(what its loads rest on, {lines: (their margin, g)}): the least over the print's cases; {} where no load is laid on it."""
    rests, some = cases(name, VOXEL_MM, CELLS)
    each = [held(c, lines) for c in some]
    return rests, {n: (min(e[n][0] for e in each), each[0][n][1]) for n in lines} if each else {}


def chosen(got, enough=ENOUGH):
    """{'lines', 'fill', 'margin', 'solid'}: of a print's walls (`read`'s) the fewest lines that carry its loads `enough` times over, or NEARLY
    what it carries solid where that is less, else all solid; what it carries so, at how many times the worst load measured it breaks, and what it carries solid."""
    enough = min(enough, NEARLY * got[SOLID][0])
    lines = min((n for n in got if n != SOLID and got[n][0] >= enough), default=SOLID)
    return {'lines': lines, 'fill': 1.0 if lines == SOLID else CORE, 'margin': round(got[lines][0], 2), 'breaks': round(breaks(got[lines][0]), 1),
            'solid': round(got[SOLID][0], 2)}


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
            '# Lines of %.2f mm round every face - none: all solid - and the gyroid core\'s fill; how many times over the safety factor the\n'
            '# lines alone carry its loads, at how many times the worst load measured they break, and the margin all solid; what those loads rest on: a case of its own, its drive\'s measured axes (directional),\n'
            '# each joint\'s largest laid every way (envelope), a drive\'s peak, which only bounds it, or a hand\'s press.\n' % LINE_MM)
    return head + ''.join('\n["%s"]\n%s\n' % (name, '\n'.join('%s = %s' % (k, json.dumps(v)) for k, v in row.items()))
                          for name, row in sorted(rows.items()))


def _reads(names, told_by):
    """(print, what its loads rest on, its walls' readings) of each of `names`: from the lines `told_by` another machine told, else read here."""
    if told_by:
        with open(told_by, encoding='utf-8') as f:
            rows = [json.loads(line) for line in f if line.startswith('{')]
        yield from ((row['print'], row['loads'], {int(n): tuple(got) for n, got in row['walls'].items()}) for row in rows if row['print'] in names)
        return
    for name in names:
        try:
            yield (name, *read(name))
        except Exception as fault:                       # told and passed: one print's fault reads no other
            print('%-28s %s: %s' % (name, type(fault).__name__, fault), flush=True)


def main(argv=None):
    from machine.body import mechatronics
    from tools.render import bodied, prints, upper_printed
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('names', nargs='*', help="prints (`prints`'), every one by default")
    parser.add_argument('--part', default='1/1', help='the k-th of n shares of them, k/n')
    parser.add_argument('--told', help='a file of the lines this told on other machines: laid, nothing read')
    parser.add_argument('--write', action='store_true', help="keep them as the build's own")
    args = parser.parse_args(argv)
    share, shares = (int(n) for n in args.part.split('/'))
    names = ([n for n in args.names if n] or [p[0] for p in prints.PIECES + prints.trunk() + upper_printed.rows()])[share - 1::shares]
    faults = [] if args.told else bodied.loose(names)
    for name, why in faults:
        print('%-28s is no one closed solid: %s' % (name, why), flush=True)
    if faults:
        print('nothing read: %d of %d prints are put right first' % (len(faults), len(names)))
        return 1
    rows = dict(stated())
    for name, rests, got in _reads(names, args.told):
        rows.update({name: dict(chosen(got), loads=rests)} if got else {})
        print(json.dumps({'print': name, 'loads': rests, 'walls': {n: [round(v, 3) for v in row] for n, row in got.items()}}), flush=True)
    if args.write:
        os.makedirs(FOLDER, exist_ok=True)
        with open(os.path.join(FOLDER, mechatronics.ROBOT + '.toml'), 'w', encoding='utf-8', newline='\n') as f:
            f.write(told(rows))
    return 0


if __name__ == '__main__':
    sys.exit(main())
