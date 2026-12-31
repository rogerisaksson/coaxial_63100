"""Where a print's material bears nothing, drawn as smooth windows through its layers.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/windows_found.py 'thigh arm' [--write]
    got = windows_found.drawn(gone, stays, room, h)      # {'rim', 'rings'}: the outline and the windows of a mask of the layers' plane, mm

The print is read as `filled` reads it, its drives clamped in it, and worn down by its stress as a prism up its bed (`worn_out`), everything round
a bore, a socket or a screw kept. What goes is opened where a window of WINDOW_MM fits, the ribs left between two being RIB_MM or more, and each
outline is told as a smooth closed curve (`windowed`). The solid so cut is read again (`drawn_back`).
"""
import argparse
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import knee_loads as kl  # noqa: E402

#: The least radius a window turns at, and the rim where it goes in, mm; the least rib between two and rim round one, mm; the least window worth
#: its walls, mm2; how deep into a print the rim goes at the least where it goes in at all, mm.
WINDOW_MM, RIM_MM, RIB_MM, LEAST_MM2, BITE_MM = 5.0, 14.0, kl.BEARING, 60.0, 6.0
#: How much finer than the voxels an outline is laid; its smoothing, mm.
FINE, SMOOTH_MM = 4, 3.0
#: How far apart a curve's points stand, mm, how many it has at the least, and to how many decimals of a mm they are told.
STEP_MM, LEAST, TOLD = 13.0, 8, 2
#: How far out of the print's own outline the rim's curve goes where nothing is taken, mm: it cuts nothing there but the sharpest corners.
PAST_MM = 1.5
#: How many times what is drawn is read and drawn again.
TRIES = 8
#: How much air is laid round a print's plane, in the rim's radii.
AIR = 2.5


def _disc(mask, r, *, grown):
    """`mask` grown by a disc `r` cells round, or worn by it."""
    from scipy import ndimage
    off: Any = ndimage.distance_transform_edt
    return off(~mask) <= r if grown else off(mask) > r


def _open(mask, r):
    """What of `mask` a disc `r` cells round reaches from inside it."""
    return _disc(_disc(mask, r, grown=False), r, grown=True) & mask


def cleared(gone, stays, room, cell):
    """What is taken of the layers' plane, bool, and the free air beside it with it: `gone` where a window fits, `stays` and the ribs left whole.
    All (across, deep) of cells `cell` mm a side."""
    import numpy as np
    from scipy import ndimage
    window, rib = WINDOW_MM / cell, 0.5 * RIB_MM / cell
    air = ~room
    let = gone & ~stays
    free = _open(let, window) | _open(let | air, RIM_MM / cell)
    left = _open(~free & room, rib) | stays              # a rib thinner than its lines goes with the windows
    taken = _open(~left, window)
    label: Any = ndimage.label
    bites, count = label(taken & room)
    if count:                                            # a nibble at the rim is worth no curve, and leaves a round knobbly
        deep = np.asarray(ndimage.maximum(ndimage.distance_transform_edt(room), bites, np.arange(count + 1)))
        taken &= ~(room & (bites > 0) & (deep < BITE_MM / cell)[bites])
    many = label(room & ~taken)[0]
    return taken | (room & ~np.isin(many, np.unique(many[stays & ~taken])))    # an island the windows leave holds nothing up


def drawn(gone, stays, room, h) -> dict[str, Any]:
    """{'rim': (k, 2) mm (across, deep), the outline the print is kept within, or None where it keeps its own; 'rings': [(k, 2)], the windows in
    it}: of a mask, cells `h` mm a side, closed smooth curves, each worth LEAST_MM2 or more of the print."""
    import numpy as np
    from scipy import ndimage
    pad, cell = int(np.ceil(AIR * RIM_MM / h)), h / FINE
    fine = lambda m: np.kron(np.pad(m, pad), np.ones((FINE, FINE), bool))
    room, stays = fine(room), fine(stays)
    taken = cleared(fine(gone) & room, stays & room, room, cell)
    at = [(np.arange(n) + 0.5) * cell - pad * h for n in room.shape]
    label: Any = ndimage.label
    many, count = label(taken | ~room)
    worth = np.bincount(many.ravel(), (taken & room).ravel(), count + 1) * cell ** 2 >= LEAST_MM2
    rim = None
    if worth[many[0, 0]]:                                # what is taken from outside in: the print's own outline a little out, the new one as it is
        off = (many == many[0, 0]) & room
        rim = _curve(_disc(many != many[0, 0], PAST_MM / cell, grown=True) & ~off, at, cell)
    beside = room | _disc(taken & room, 0.5 * WINDOW_MM / cell, grown=True)          # past a bore's edge only as far as clears it
    holes = [_curve((many == k) & beside, at, cell) for k in range(1, count + 1) if worth[k] and k != many[0, 0]]
    return {'rim': rim, 'rings': [ring for ring in holes if ring is not None]}


def _curve(mask, at, cell):
    """The longest outline of `mask`, its cells' middles `at`, as a smooth closed curve's points (`_even`); None where it is
    too slight for one."""
    import contourpy
    import numpy as np
    from scipy import ndimage
    off: Any = ndimage.distance_transform_edt
    far = off(mask) - off(~mask)
    lines = contourpy.contour_generator(x=at[1], y=at[0], z=ndimage.gaussian_filter(far, SMOOTH_MM / cell)).lines(0.0)
    return _even(np.asarray(max(lines, key=len), float)[:, ::-1]) if lines else None


def _even(line):
    """A closed line (k, 2) mm told by points STEP_MM apart or nearer, LEAST at the least."""
    import numpy as np
    line = line[:-1] if np.allclose(line[0], line[-1]) else line
    along = np.r_[0.0, np.cumsum(np.hypot(*(np.roll(line, -1, axis=0) - line).T))]
    n = max(LEAST, int(np.ceil(along[-1] / STEP_MM)))
    at = np.linspace(0.0, along[-1], n + 1)[:-1]
    shut = np.r_[line, line[:1]]
    return np.round(np.c_[np.interp(at, along, shut[:, 0]), np.interp(at, along, shut[:, 1])], TOLD)


def case(name):
    """The print `name`'s case for `topo`, a prism up its bed: its first, what grips a drive kept a wall round it."""
    import numpy as np
    from scipy import ndimage
    from tools.render import fe_prints, filled
    got = dict(filled.cases(name, filled.VOXEL_MM, filled.CELLS)[1][0])
    kept = got['kept'].copy()
    if 'mounted' in got and name not in fe_prints.CASES and name != 'trunk yoke':                 # those tell what stays themselves
        kept |= ndimage.binary_dilation(got['mounted'] > 0.0, iterations=int(np.ceil(RIB_MM / got['h'])))
    return dict(got, kept=kept & got['room'], extruded=True)


def worn(c, aim, log=None) -> dict[str, Any]:
    """`worn_out.down` of the case `c`, kept by what it is told of."""
    import inspect
    import json
    import numpy as np
    from tools.render import roomed, topo, worn_out
    sources = [inspect.getsource(worn_out), inspect.getsource(cleared), WINDOW_MM, RIM_MM, RIB_MM, BITE_MM]

    def make():
        got = worn_out.down(c, aim, log)
        return {'gone': got.pop('gone'), 'told': np.array(json.dumps(got))}
    got = roomed.kept('worn', roomed.digest(topo.digest(c), aim, *sources), make, folder='topo')
    return dict(json.loads(str(got['told'])), gone=got['gone'])


def found(c, gone) -> dict[str, Any]:
    """{'axis', 'rim', 'rings'}: the rim and the windows of the case `c` where its columns are `gone` (`worn`), mm, in its drawing's frame
    (`windowed`)."""
    import numpy as np
    turn, corner = c['stands']
    axis = int(np.argmax(np.abs(turn[1])))
    lay = lambda ring: np.round(np.delete((np.c_[ring[:, 0], np.zeros(len(ring)), ring[:, 1]] + corner) @ turn, axis, axis=1), TOLD).tolist()
    flat = drawn(gone, c['kept'].any(axis=1), c['room'].any(axis=1), c['h'])
    return {'axis': axis, 'rim': [] if flat['rim'] is None else lay(flat['rim']), 'rings': [lay(ring) for ring in flat['rings']]}


def drawn_back(name, c, got, goal, log=None) -> tuple[dict[str, Any] | None, float, float]:
    """(the row, its margin, g): the windows the wear `got` (`worn`) of the print `name`'s case `c` leaves as they are cut from its solid, that solid
    read again on the same voxels: a curve is no staircase, and takes a little more here and less there. Where it bears less than `goal`, what
    went within ROUND_MM of its weakest place stays, and it is drawn again, TRIES times at the most; (None, ...) where none of it holds."""
    import numpy as np
    from tools.render import bodied, cad, knee_topo as kt, softened, topo, windowed, worn_out
    gone, (whole, _combs) = got['gone'].copy(), softened.whole(name)
    turn, corner = c['stands']
    for _try in range(TRIES):
        row = found(c, gone)
        if not row['rim'] and not row['rings']:
            break
        cut = windowed.through(whole, *windowed.laid(row), name)
        faces = 1e-3 * bodied.welded(1e3 * cad.told(cut))
        room = c['room'] & topo.standing([(tri, None) for tri in faces], turn, corner, c['h'], c['room'].shape)
        stands = room | (c['mounted'] > 0.0) if 'mounted' in c else room         # what is mounted in it may be what holds it
        margin, spot, _score = worn_out.reader(dict(c, room=room, kept=c['kept'] & room, held=c['held'] & stands))(np.zeros(gone.shape, bool))
        grams = cut.Volume() * 1e-6 * kt.DENSITY
        if log:
            log('  drawn: %.0f g, x%.2f' % (grams, margin))
        if margin >= goal:
            return row, margin, grams
        near = worn_out.near(spot, worn_out.ROUND_MM, gone.shape, c['h'])
        if not (gone & near).any():                      # it is weak there from afar: a tenth of what went, by its rim, comes back all round
            from scipy import ndimage
            gone = np.asarray(ndimage.binary_erosion(gone), bool)
        gone &= ~near
    return None, got['first'][0], got['first'][1]


def told(rows):
    """The windows as the build's file holds them."""
    head = ('# The windows of each print of the build: written by host/tools/render/windows_found.py, not by hand.\n'
            '# The axis each goes along, what the print weighed and how many times over it bore its loads before and after, all solid, the rim it is\n'
            '# kept within - none: its own - and each window, closed smooth curves through their points, mm.\n')
    ring = lambda pts: '[%s]' % ', '.join('[%s, %s]' % tuple(p) for p in pts)
    return head + ''.join('\n["%s"]\naxis = %d\ngrams = [%.0f, %.0f]\nmargin = [%.2f, %.2f]\nrim = %s\nrings = [\n%s]\n' % (
        name, row['axis'], *row['grams'], *row['margin'], ring(row['rim']), ''.join('    %s,\n' % ring(r) for r in row['rings']))
        for name, row in sorted(rows.items()))


def main(argv=None):
    from machine.body import mechatronics
    from tools.render import filled, windowed, worn_out
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('names', nargs='+', help="prints (`prints`')")
    parser.add_argument('--aim', type=float, default=filled.ENOUGH, help='how many times over its loads each is left to bear')
    parser.add_argument('--write', action='store_true', help="keep them as the build's own")
    args = parser.parse_args(argv)
    windowed.SHUT.update(args.names)                     # found on the print as it is drawn whole
    for name in args.names:
        c = case(name)
        got = worn(c, args.aim, print)
        first, was = got['first']
        row, margin, grams = drawn_back(name, c, got, min(args.aim, worn_out.WEAKER * first), print)
        print('%s: %.0f g x%.2f -> %.0f g x%.2f, %s' % (name, was, first, grams, margin, 'whole' if row is None else '%d windows%s' % (
            len(row['rings']), ', a new rim' if row['rim'] else '')), flush=True)
        if args.write:
            windowed.keep(name, row and dict(row, grams=[was, grams], margin=[first, margin]), mechatronics.ROBOT, told)
    return 0


if __name__ == '__main__':
    sys.exit(main())
