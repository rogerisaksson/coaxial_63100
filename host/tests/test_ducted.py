"""The air through a duct on the card: a square duct's known flow, fins' drag, its bounds."""
import math
import sys

from tools.dev.focus import chosen
from views_kit import Report

#: A square duct: how many cells wide, how long with its two ends; its air's own size, Reynolds' number: so thick that it settles in two widths.
WIDE, LONG, THICK = 24, 110, 10.0
#: What a square duct's air runs at its middle over its mean, once settled (Shah and London, 1978).
MIDDLE = 2.096


def _duct():
    """The kinds of a square duct's cells, shut round it, the wind ahead of it."""
    import numpy as np
    from tools.render import ducted_wgsl as card
    kinds = np.full((WIDE + 2, WIDE + 2, LONG), card.SOLID, np.uint32)
    kinds[1:-1, 1:-1] = card.AIR
    kinds[1:-1, 1:-1, -1], kinds[1:-1, 1:-1, 0] = card.WIND, card.OPEN
    return kinds


def _run(kinds, **told):
    """The air along the duct, in the wind's speeds; None where no card answers."""
    from tools.render import ducted
    tends = 0.5 + 3.0 * ducted.SPEED * WIDE / THICK
    air = ducted.blown(kinds, (0.0, 0.0, -1.0), steps=6000, tends=tends, eddies=0.0, **told)
    return None if air is None else -air[1:-1, 1:-1, :, 2]


def test_a_square_ducts_air_runs_as_it_is_known_to(report):
    """Settled, its middle runs 2.096 times its mean; as much goes out as came in, but for what the air thins on its way; fins along half its length hold it back,
    fins with no drag do not."""
    from tools.render import ducted_wgsl as card
    free = _run(_duct())
    if free is None:
        report.skip('a square duct\'s air on the card 4', 'no card answers here')
        return
    mean = [float(free[..., k].mean()) for k in (100, 55, 8)]
    far = float(free[..., 20].max() / free[..., 20].mean())
    report.check('its middle runs %.3f times its mean once settled, to a hundredth' % MIDDLE, abs(far / MIDDLE - 1.0) < 0.01, '%.3f' % far)
    report.check('as much goes out as came in, its air thinned by a tenth at the most', 1.0 <= mean[2] / mean[0] < 1.1 and mean[0] <= mean[1] <= mean[2], str([round(q, 3) for q in mean]))
    finned = _duct()
    finned[1:-1, 1:-1, 30:80] = card.FINS
    same = _run(finned, fins=(0.0, 0.0, 0.0))
    slowed = _run(finned, fins=(1e3, 2e-2, 2e-2))                          # as much along its fins as the bare duct's walls take in all
    report.check('fins with no drag told are air', abs(float(same[..., 55].mean()) / mean[1] - 1.0) < 1e-3, '%.4f of %.4f' % (float(same[..., 55].mean()), mean[1]))
    report.check('fins that take as much as the walls do hold it back by a third to two thirds', 0.33 * mean[1] < float(slowed[..., 55].mean()) < 0.67 * mean[1], '%.3f of %.3f' % (float(slowed[..., 55].mean()), mean[1]))


def _box(low, high):
    """The twelve triangles of a box, its outside out."""
    import numpy as np
    low, high = np.array(low, float), np.array(high, float)
    corners = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)]) * (high - low) + low
    sides = ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3))
    return corners[[(a, b, c) for a, b, c, _d in sides] + [(a, c, d) for a, _b, c, d in sides]]


def test_what_is_solid_is_told_by_its_faces(report):
    """The cells whose middles lie in a box, and not those in a box within it whose faces look the other way; the same laid out a few triangles at a time."""
    import numpy as np
    from tools.render import ducted
    lo, shape, h = np.zeros(3), (30, 24, 40), 0.5
    outer, inner = _box((2.2, 3.1, 4.4), (12.7, 9.6, 18.3)), _box((5.1, 5.2, 7.7), (9.9, 7.4, 11.2))
    hollow = np.concatenate([outer, inner[:, ::-1]])
    at = [(np.arange(n) + 0.5) * h for n in shape]
    inside = lambda low, high: np.logical_and.reduce(np.meshgrid(*((a > p) & (a < q) for a, p, q in zip(at, low, high)), indexing='ij'))   # noqa: E731
    asked = inside((2.2, 3.1, 4.4), (12.7, 9.6, 18.3)) & ~inside((5.1, 5.2, 7.7), (9.9, 7.4, 11.2))
    got = ducted.filled(hollow, lo, shape, h)
    report.check('a hollow box fills by its walls, its room left', bool((got == asked).all()), '%d of %d cells' % (got.sum(), asked.sum()))
    was, ducted.AT_A_TIME = ducted.AT_A_TIME, 300
    try:
        again = ducted.filled(hollow, lo, shape, h)
    finally:
        ducted.AT_A_TIME = was
    report.check('laid out a few at a time it is the same', bool((again == got).all()))
    report.check('nothing fills nothing', not ducted.filled(np.zeros((0, 3, 3)), lo, shape, h).any())


def test_more_cells_than_it_may_have_are_refused(report):
    """A grid over MOST_CELLS is refused before any memory is asked for it."""
    import numpy as np
    from machine.errors import MachineError
    from tools.render import ducted
    many = np.broadcast_to(np.uint32(0), (1000, 1000, 1000))
    try:
        said = 'taken: %s' % (ducted.blown(many, (0.0, 0.0, -1.0)),)
    except MachineError as refused:
        said = str(refused)
    report.check('a thousand million cells are refused, and told', said.startswith('refused: 1000 x 1000 x 1000 cells'), said)


def _refused(run):
    """What a call is refused with; '' where it is not."""
    from machine.errors import MachineError
    try:
        run()
    except MachineError as e:
        return str(e)
    return ''


def test_a_broken_mesh_is_refused_before_a_cell_is_laid(report):
    """A mesh open to the grid's columns, a corner that is no number, a grid out of all proportion: refused by name, the last with no memory asked for."""
    import numpy as np
    from tools.render import ducted
    lo, shape, h = np.zeros(3), (20, 20, 20), 1.0
    tris = _box((3.2, 3.2, 3.2), (15.7, 15.7, 15.7))
    level = np.flatnonzero(np.ptp(tris[:, :, 2], axis=1) < 1e-9)
    said = _refused(lambda: ducted.filled(np.delete(tris, level[0], 0), lo, shape, h))
    report.check('a mesh with a face lost is refused, and its open columns counted', 'open' in said and 'columns' in said, said)
    lost = tris.copy()
    lost[2, 1, 0] = np.nan
    report.check('a corner that is no number is refused', 'no number' in _refused(lambda: ducted.filled(lost, lo, shape, h)))
    said = _refused(lambda: ducted.filled(tris, lo, (100_000, 100_000, 100_000), h))
    report.check('10^15 cells are refused where the mesh is filled in, not only where its air is stepped', said.startswith('refused: 100000 x 100000 x 100000 cells'), said)


def test_the_fins_drag_is_two_plates(report):
    """What a step takes between plates 2 mm apart at 10 m/s, off what is known of settled air between two plates: twelve times its thickness by the gap squared."""
    from tools.render import ducted
    got = ducted.finned(2e-3, 1.0, 10.0, 1e-3)
    asked = 12.0 * 1.5e-5 / 2e-3 ** 2 * ducted.SPEED * 1e-3 / 10.0
    report.check('a gap\'s drag a step', math.isclose(got, asked, rel_tol=1e-9), '%.3g of %.3g' % (got, asked))
    report.check('half the way open doubles it, the wind twice as fast halves it', math.isclose(ducted.finned(2e-3, 0.5, 20.0, 1e-3), got, rel_tol=1e-9))


ROSTER = (test_a_square_ducts_air_runs_as_it_is_known_to, test_what_is_solid_is_told_by_its_faces, test_more_cells_than_it_may_have_are_refused, test_the_fins_drag_is_two_plates,
          test_a_broken_mesh_is_refused_before_a_cell_is_laid)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
