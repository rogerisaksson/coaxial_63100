"""Which of a print's hollow corners to round, and how much: read off the elements, one after another.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/roots_found.py 'trunk yoke' [--aim 1.1] [--write]

The print is read as it stands, its drives clamped in it (`filled.cases`, `case_read`). Each place that bears more than it is asked and stands by a
hollow edge has that edge rounded, the largest of ROUNDS the kernel closes (`rooted`); the solid is read again, and what is rounded stays only where
it bears more for it. So on till it bears `--aim`, or no round is left to try. The rows are laid with the print's windows (`windowed`).
"""
import argparse
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The rounds tried, mm, the largest first; how near a hollow edge the place stands that it is rounded for, mm; how many times the print is read.
ROUNDS, NEAR_MM, READINGS = (8.0, 6.0, 5.0, 4.0, 3.0, 2.0), 6.0, 8
#: How much of what it bore before a print must bear for a round to stay, a share: the grid's own noise; how many of the places left are told.
WORSE, TOLD = 0.98, 8


def spots(got, share, aim):
    """[((3,) mm, how many times over it bears)]: the places, the drawing's frame, where the case `got` (`case_read.opened`) bears more than one `aim`-th
    of what it may (`share`), the most first, NEAR_MM apart."""
    import numpy as np
    turn, corner = got.c['stands']
    at = ((got.cells + 0.5) * got.c['h'] + corner) @ turn
    left, out = np.where(got.seen, share, 0.0), []
    while left.max() > 1.0 / aim:
        worst = int(np.argmax(left))
        out.append((at[worst], 1.0 / float(left[worst])))
        left[np.linalg.norm(at - at[worst], axis=1) < NEAR_MM] = 0.0
    return out


def _tried(solid, places, done, log):
    """(`solid` with the hollow edge by each of `places` rounded, the rows of those rounds): an edge by no place, or one no round closes, is left; `done`
    the places that have been tried."""
    import numpy as np
    from tools.render import rooted
    rows = []
    for place in places:
        edges = rooted.hollow(solid)
        near = [(float(np.linalg.norm(along - place, axis=1).min()), k) for k, (_edge, along) in enumerate(edges)]
        near = sorted(one for one in near if one[0] <= NEAR_MM)
        for _off, k in near:
            edge, along = edges[k]
            middle = tuple(round(float(v), 1) for v in along[len(along) // 2])
            if middle in done:
                continue
            done.add(middle)
            r, got = next(((r, got) for r in ROUNDS for got in (rooted.round_at(solid, edge, r),) if got is not None), (0.0, None))
            log('  hollow at (%.1f, %.1f, %.1f), %.1f mm long: %s' % (*middle, edge.Length(), 'r %.0f' % r if got else 'the kernel closes no round'))
            if got is not None:
                solid, rows = got, rows + [[*middle, r]]
                break
    return solid, rows


def found(name, aim, log):
    """([[x, y, z, r]], its margin before, its margin after) of the print `name`."""
    from tools.render import cad, case_read, cut_cells, filled, softened
    solid = softened.whole(name)
    laid = filled.cases(name, filled.VOXEL_MM, filled.CELLS)[1][0]

    def read(shape):
        got = case_read.opened(cut_cells.laid(laid, cad.told(shape)))
        share = case_read.borne(got)
        return got, share, case_read.margin(got, share)
    got, share, margin = read(solid)
    first, roots, done = margin, [], set()
    log('%s: x%.2f' % (name, first))
    for _reading in range(READINGS):
        if margin >= aim:
            break
        shape, rows = _tried(solid, [place for place, _bears in spots(got, share, aim)], done, log)
        if not rows:
            break
        now = read(shape)
        log('  %d rounds: x%.2f, %+.1f cm3' % (len(rows), now[2], 1e-3 * (shape.Volume() - solid.Volume())))
        if now[2] >= WORSE * margin:
            solid, roots, (got, share, margin) = shape, roots + rows, now
    for place, bears in spots(got, share, aim)[:TOLD]:
        log('  left: x%.2f at (%.0f, %.0f, %.0f)' % (bears, *place))
    return roots, first, margin


def main(argv=None):
    from machine.body import mechatronics
    from tools.render import filled, windowed, windows_found
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('names', nargs='+', help="prints (`prints`')")
    parser.add_argument('--aim', type=float, default=filled.ENOUGH, help='how many times over its loads each is to bear')
    parser.add_argument('--write', action='store_true', help="keep them as the build's own")
    args = parser.parse_args(argv)
    for name in args.names:
        roots, first, margin = found(name, args.aim, print)
        print('%s: x%.2f -> x%.2f, %d rounds' % (name, first, margin, len(roots)), flush=True)
        if args.write and roots:
            row = windowed.build(mechatronics.ROBOT).get(name, windowed.BARE)
            windowed.keep(name, dict(row, roots=row.get('roots', []) + roots), mechatronics.ROBOT, windows_found.told)
    return 0


if __name__ == '__main__':
    sys.exit(main())
