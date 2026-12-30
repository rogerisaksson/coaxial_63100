"""The robot in its clothes as it moves: nothing out through them, none of them caught between limbs."""
import sys

from tools.dev.focus import chosen
from views_kit import Report

#: The moves the robot is seen in, as the clothes' own suite has them (`test_views_cloth`), and which of their frames.
MOVES, EACH = ('stride', 'swing', 'stand', 'sit', 'stand', 'bow', 'stand', 'raise', 'reach', 'stand'), 24
#: How much of the robot may stand out through its clothes, cm2 a view, and the largest patch of it, cm2.
VIEW_CM2, LARGEST_CM2 = 0.5, 8.0
#: How much of the clothes may be caught between two limbs, a share of their corners.
CAUGHT = 0.0015


def test_nothing_comes_out_through_the_clothes_and_none_is_caught(report):
    """Walking, sitting, bowing, its arms raised, the robot is looked at from six sides (`clipped_kit`): where a part of it stands ahead of the
    cloth that goes on round it, it has come through. And no more of the cloth than CAUGHT stands in two limbs' shells at once."""
    import collections
    import numpy as np
    from scipy.spatial import ConvexHull
    import clipped_kit
    from coaxial.graphics import cloth_worn, gynoid
    from test_views_cloth import _body, _moves
    body, bare = _body(), gynoid.body(False, None, None, True, own_head=True, built=True)
    worn = cloth_worn.Worn(body)
    seen, rows, caught, read = clipped_kit.Seen(worn, bare), [], collections.Counter(), 0
    faces = {seg: [ConvexHull(shell).equations for shell in shells] for seg, shells in body.sewn.shells.items()}
    ends = [len(_moves(MOVES[:k + 1])) for k in range(len(MOVES))]
    for n, (angles, root, t, travel) in enumerate(_moves(MOVES)):
        frames = body.frames_at(angles, root)
        worn.moved(angles, root, frames, t, travel)
        if n % EACH:
            continue
        laid = worn.laid(tuple(np.array(each) for each in body.pose(angles, root=root)), frames[worn.index['pelvis']][1])
        rows.append((MOVES[int(np.searchsorted(ends, n, side='right'))], seen.through(laid, bare.pose(angles, root=root))))
        between, corners = clipped_kit.caught(worn, laid, frames, faces)
        caught, read = caught + between, read + corners
    told = clipped_kit.told(rows, len(rows) * len(clipped_kit.SIDES))
    report.check('no more than %.1f cm2 a view of the robot stands out through its clothes' % VIEW_CM2, len(rows) > 20 and told.view < VIEW_CM2,
                 '%.2f cm2 in %d views, by move %s' % (told.view, len(rows) * len(clipped_kit.SIDES), told.moves))
    report.check('and no hole of it is large', told.largest < LARGEST_CM2, 'the largest %.1f cm2, the furthest %.0f mm out as it is seen'
                 % (told.largest, 1e3 * told.furthest))
    report.check('and none of the clothes is caught between two limbs', read > 100000 and sum(caught.values()) < CAUGHT * read,
                 '%d corners of %d, most %s' % (sum(caught.values()), read, caught.most_common(2)))


#: The suite, in this order.
ROSTER = [test_nothing_comes_out_through_the_clothes_and_none_is_caught]


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
