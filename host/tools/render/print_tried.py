"""A print tried with its sketch's numbers changed: what its walls bear then, and where it gives first.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/print_tried.py PRINT LINES[,LINES] [module.NAME=VALUE ...]
                                     # print_tried.py multi-clamp 0,12 knee_clamped.WEB_X=1.6

A print's shape hangs on its sketch's constants, and where it is weak tells which. Each NAME is set in its module of `tools.render` before
anything is drawn, the print's one solid read (`filled`'s walls, its core as nothing), and each load told by its margin and by the place
its stress is the highest at, the drawing's frame, mm.
"""
import argparse
import ast
import importlib
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: How many of a load's worst voxels are told: the worst, and one some way down the list, which stands beside it or somewhere else.
TOLD = (0, 20)


def set_(tried):
    """Each `module.NAME=VALUE` of `tried` set in its module of `tools.render`; [(NAME, what it was, what it is)]."""
    out = []
    for word in tried:
        where, value = word.split('=', 1)
        module, name = where.rsplit('.', 1)
        found = importlib.import_module('tools.render.' + module)
        out.append((where, getattr(found, name), ast.literal_eval(value)))
        setattr(found, name, out[-1][2])
    return out


def tried(name, lines):
    """[(which case, lines, [(a load's margin, [the places it tells most at, mm])])] of the print `name` with each of `lines` round its faces."""
    import numpy as np
    from tools.render import case_read, filled
    out = []
    for case_, c in enumerate(filled.cases(name)[1]):
        got, (turn, corner) = case_read.opened(c), c['stands']
        deep = case_read.depths(got)
        for n in lines:
            walls, told = deep < (n * filled.LINE_MM if n else np.inf), []
            moves = case_read.moved(got, case_read.kept(got, walls, filled.NOTHING))
            for row in np.eye(len(got.loads)) if got.rows is None else got.rows:
                share = np.where(got.seen, case_read.shared(got, moves, got.part & walls, row[None]), 0.0)
                order = np.argsort(share)[::-1]
                told.append((round(float(1.0 / share[order[0]]), 2),
                             [((corner + (got.cells[order[at]] + 0.5) * c['h']) @ turn).round().astype(int).tolist() for at in TOLD if at < len(order)]))
            out.append((case_, n, told))
    return out


def main(argv=None):
    from tools.render.filled import breaks
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('name', help="the print (`prints`')")
    parser.add_argument('lines', help='lines round every face, commas between; 0 all solid')
    parser.add_argument('tried', nargs='*', help="a sketch's constant and what it is to be, module.NAME=VALUE")
    args = parser.parse_args(argv)
    for where, was, now in set_(args.tried):
        print('%s: %s, was %s' % (where, now, was))
    for case_, lines, told in tried(args.name.replace('_', ' '), [int(n) for n in args.lines.split(',')]):
        least = min(margin for margin, _spots in told)
        print('%s, case %d, %s: x%.2f, breaks at %.1f times the worst load measured' % (
            args.name, case_, '%d lines' % lines if lines else 'all solid', least, breaks(least)))
        for load, (margin, spots) in enumerate(told):
            print('    load %d x%.2f at %s' % (load, margin, ' and '.join('(%d, %d, %d)' % tuple(spot) for spot in spots)), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
