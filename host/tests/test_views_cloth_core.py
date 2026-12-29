"""The robot's clothes' C as its numpy twin, their tone in every raster, the robot seen through them."""
import math
import sys
from typing import Any

from tools.dev.focus import chosen
from views_kit import Report


def test_the_clothes_c_and_its_numpy_twin_are_one(report):
    """A host with no C compiler draws the same clothes: each entry of `raster_cloth` answers as its numpy twin on the same limbs and
    corners, to 1e-12."""
    import numpy as np
    from tools.cores import raster_cloth
    rng, built, off = np.random.default_rng(1), raster_cloth.library, {}
    if built() is None:
        return report.skip('the clothes in C and in numpy', 'no C compiler')
    turns, at, four = np.linalg.qr(rng.normal(size=(40, 3, 3)))[0], rng.normal(size=(300, 3)), rng.integers(0, 300, (300, 4), np.int32)
    turns *= np.linalg.det(turns)[:, None, None]
    limb, corner, starts = (np.asarray(each, np.int32) for each in (rng.integers(0, 40, 300), range(300), range(0, 301, 10)))
    quats, places, share = raster_cloth.quaternions(turns), 0.1 * rng.normal(size=(40, 3)), rng.random(300)
    of = tuple(np.asarray(each, np.int32) for each in (range(0, 1201, 4), rng.integers(0, 300, 1200)))
    # Each entry, which of its arguments it writes, and those.
    calls: list[tuple[Any, ...]] = [
        ('quaternions', (), turns), ('held', (4,), corner, at, places[0], quats[0], at),
        ('framed', (3, 4), (places, quats), (places[::-1].copy(), quats[::-1].copy()), 0.3, places, quats),
        ('drawn_back', (3,), (corner, limb, share, share), (places, quats), at, at),
        ('borne', (4,), limb, at, (places, quats), (places[::-1].copy(), quats[::-1].copy()), at[::-1].copy()),
        ('rounds', (), (starts, corner, limb[:30].copy()), (places, quats), at), ('torn', (), share, share[::-1].copy()),
        ('woven', (), (*of, rng.random(1200)), at), ('faced', (), four, at), ('strained', (), four, rng.normal(size=(300, 4)), at),
        ('folded', (4,), (rng.random((4, 3)), rng.normal(size=(300, 4))), 0.4 * rng.random((300, 3)), np.array((0.03, 0.1)), at[::-1].copy(), at),
        ('drawn', (4, 5), (four, rng.random((300, 4))), share, (at, at[::-1].copy(), rng.normal(size=(300, 3))), places[0], at, at)]
    for name, inside, *given in calls:
        got = []
        for library in (built, lambda: None):
            raster_cloth.library = library
            own = [each.copy() if k in inside else each for k, each in enumerate(given)]
            try:
                got.append([np.asarray(each) for each in (getattr(raster_cloth, name)(*own), *(own[k] for k in inside)) if each is not None])
            finally:
                raster_cloth.library = built
        off[name] = max(float(np.abs(a - b).max()) for a, b in zip(*got))
    report.check('the clothes in C and in numpy are one', max(off.values()) < 1e-12 and len(off) == len(raster_cloth.ENTRIES),
                 '%s the furthest, %.0e off' % max(off.items(), key=lambda row: row[1]))


def test_a_cloth_lies_inside_every_layer_of_the_one_over_it(report):
    """A cloth strewn about another that hangs in folds, each over the next as a meander turns 100 degrees (`raster_under`): three rounds,
    what it is moved shared between them, are in C as in numpy to 1e-12; asked as often as the robot's jeans are, no corner under it stands
    out of the one nearest it, where asked once some that lie inside a fold's outer layer stand out under it."""
    import numpy as np
    from scipy.spatial import KDTree
    from coaxial.graphics import cloth_tucked
    from machine import sown
    from tools.cores import raster_under
    rng, built = np.random.default_rng(2), raster_under.library
    if built() is None:
        return report.skip('a cloth inside the one over it, in C and in numpy', 'no C compiler')
    along, up = np.arange(0.0, 0.8, 0.004), np.linspace(0.0, 0.6, 76)
    turn = math.radians(100.0) * np.sin(2.0 * math.pi * along / 0.1)
    line = np.cumsum(np.stack([np.cos(turn), 0.0 * turn, np.sin(turn)], 1), axis=0) * 0.004
    over = (line[None] + up[:, None, None] * np.array((0.0, 1.0, 0.0))).reshape(-1, 3)
    way = np.tile(np.stack([-np.sin(turn), 0.0 * turn, np.cos(turn)], 1), (len(up), 1))
    tree, places = KDTree(over), over[rng.integers(0, len(over), 2000)] + sown.uniform(rng, -0.04, 0.04, (2000, 3))
    corner, beside, gap = np.arange(0, 2000, 2, np.int32), rng.integers(0, 2000, (2000, 4), np.int32), np.full(1000, 0.002)

    def asked(rounds, shared=False):
        near, off, cells = np.zeros(1000, np.int32), np.zeros_like(places), raster_under.cells(over)
        for k in range(rounds):
            off = raster_under.spread(beside, off) if k and shared else off
            raster_under.held((corner, gap), (0.025, 0.15), cells, (over, way), places, (near, off))
        return off

    def out(off):
        own = (places + off)[corner]
        near = np.asarray(tree.query(own)[1])
        ways = own - over[near]
        far = np.einsum('nk,nk->n', ways, way[near])
        return int(((far > 1e-9) & (np.einsum('nk,nk->n', ways, ways) - far * far < 0.012 ** 2)).sum())     # none past its edge
    ours = asked(3, True)
    raster_under.library = lambda: None
    try:
        twins = asked(3, True)
    finally:
        raster_under.library = built
    apart = float(np.abs(ours - twins).max())
    report.check('a cloth is laid inside the one over it in C as in numpy', apart < 1e-12, '%.0e m apart at the most' % apart)
    seen = [out(np.zeros_like(places)), out(asked(1)), out(asked(len(cloth_tucked.ROUNDS)))]
    report.check('and inside every layer of it', seen[0] > 300 and seen[2] == 0 < seen[1], '%d of 1000 corners out, %d asked once, %d asked %d times'
                 % (*seen, len(cloth_tucked.ROUNDS)))


def _strewn(rng):
    """(pairs, shells, frames, cloth, weave) of `raster_under.outside`: 1500 corners in and about two balls of 40 corners, each turned its own way."""
    import numpy as np
    from scipy.spatial import ConvexHull
    from machine import sown
    from tools.cores import raster_cloth
    way, faced = rng.normal(size=(2, 40, 3)), rng.normal(size=(1500, 3))
    faces = [ConvexHull(0.1 * each / np.linalg.norm(each, axis=1)[:, None]).equations for each in way]
    turns = np.linalg.qr(rng.normal(size=(2, 3, 3)))[0]
    frames = np.array(((0.0, 0.0, 0.0), (0.3, 0.0, 0.0))), raster_cloth.quaternions(turns * np.linalg.det(turns)[:, None, None])
    places, beside = sown.uniform(rng, -0.12, 0.12, (1500, 3)) * (2.25, 1.0, 1.0) + (0.15, 0.0, 0.0), rng.integers(0, 1500, (1500, 4), np.int32)
    every, clear = np.arange(1500, dtype=np.int32), sown.uniform(rng, 0.002, 0.010, 3000)
    whose = np.repeat(np.arange(2, dtype=np.int32), [len(each) for each in faces])
    shells = np.cumsum([0, *(len(each) for each in faces)]).astype(np.int32), whose, np.concatenate(faces)
    alone = np.arange(1501, dtype=np.int32), every, np.ones(1500)               # no two of its corners in one place
    pairs = np.concatenate([every, every]), np.repeat(np.arange(2, dtype=np.int32), 1500), clear
    return pairs, shells, frames, (places, faced), (beside, alone, 2, 1)


def test_a_cloth_stands_clear_of_the_shells_it_hangs_on(report):
    """A cloth strewn in and about two convex shells that stand apart (`raster_under.outside`), two rounds, what it is moved shared between
    them: in C as its numpy twin to 1e-12, and every corner then as far off either as it is asked."""
    import numpy as np
    from tools.cores import raster_under
    built = raster_under.library
    if built() is None:
        return report.skip('a cloth off its shells, in C and in numpy', 'no C compiler')
    pairs, shells, frames, cloth, weave = _strewn(np.random.default_rng(5))
    moved = []
    for library in (built, lambda: None):
        raster_under.library = library
        try:
            moved.append(raster_under.outside(pairs, shells, frames, cloth, weave, np.zeros(3000, np.int32), lift=2.0))
        finally:
            raster_under.library = built
    apart = float(np.abs(moved[0] - moved[1]).max())
    report.check('a cloth is laid off its shells in C as in numpy', apart < 1e-12, '%.0e m apart at the most' % apart)
    stand = [((at @ each[:, :3].T + each[:, 3]).max(axis=1)) for at in (cloth[0], moved[0])
             for each in np.split(raster_under.turned(shells[2], shells[1], *frames), shells[0][1:2])]
    before, off = np.concatenate(stand[:2]), np.concatenate(stand[2:])
    report.check('and as far off them as it is asked', (before < pairs[2]).sum() > 200 and (off > pairs[2] - 1e-12).all(),
                 '%d corners nearer, then %d' % ((before < pairs[2]).sum(), (off < pairs[2] - 1e-12).sum()))


def test_a_cloth_goes_over_an_edge_whole_and_lies_midway_where_there_is_no_room(report):
    """A strip of cloth drawn 5 mm into a box over its edge, its corners 8 mm apart, is lifted the way it faces and stays whole: each corner
    out through its nearest face, those either side of the edge parted and it cut them off - over a shoulder's drum 24 mm. Between two
    boxes that lie 10 mm in each other it ends as deep in the one as in the other."""
    import numpy as np
    from tools.cores import raster_under
    box = np.array([(*(sign * np.eye(3)[axis]), -0.05) for axis in range(3) for sign in (1.0, -1.0)])         # 0.1 m a side
    on, upright = np.linspace(-0.040, 0.040, 11), np.array(((1.0, 0.0, 0.0, 0.0),) * 2)
    turn = np.clip(0.5 + on / 0.032, 0.0, 1.0) * 0.5 * math.pi                                                     # flat on, round, down
    strip = np.stack([0.045 + np.minimum(on, 0.0), 0.045 - np.maximum(on, 0.0), 0.0 * on], 1)
    faced, every = np.stack([np.sin(turn), np.cos(turn), 0.0 * on], 1), np.arange(11, dtype=np.int32)
    beside, alone = np.repeat(every[:, None], 4, axis=1), (np.arange(12, dtype=np.int32), every, np.ones(11))
    one, longest = (np.array((0, 6), np.int32), np.zeros(6, np.int32), box), []
    for lift in (2.0, 1e-9):                                                                                       # lifted; out through the nearest
        laid = raster_under.outside((every, 0 * every, np.full(11, 0.003)), one, (np.zeros((2, 3)), upright), (strip, faced), (beside, alone, 2, 0),
                                    np.zeros(11, np.int32), lift=lift)
        longest.append(1e3 * float(np.linalg.norm(np.diff(laid, axis=0), axis=1).max()))
    report.check('lifted over an edge the cloth stays whole', longest[0] < 13.0 < longest[1], '%.0f mm between two corners, %.0f through the nearest face' % tuple(longest))
    two, sides = (np.array((0, 6, 12), np.int32), np.repeat(np.arange(2, dtype=np.int32), 6), np.concatenate([box, box])), np.array(((0.0, 0.0, 0.0), (0.09, 0.0, 0.0)))
    middle, face = np.array(((0.042, 0.0, 0.0),)), np.zeros(2, np.int32)
    both = np.zeros(2, np.int32), np.arange(2, dtype=np.int32), np.full(2, 0.003)
    laid = raster_under.outside(both, two, (sides, upright), (middle, np.array(((1.0, 0.0, 0.0),))), (np.zeros((1, 4), np.int32), (np.arange(2, dtype=np.int32), np.zeros(1, np.int32), np.ones(1)), 2, 0),
                                face, lift=2.0)
    deep = 1e3 * (0.05 - laid[0, 0]), 1e3 * (laid[0, 0] - 0.04)
    report.check('and between two shells with no room it lies midway', abs(deep[0] - deep[1]) < 0.5 and laid[0, 1:].tolist() == [0.0, 0.0], '%.1f mm in the one, %.1f in the other' % deep)


def test_the_robot_is_seen_through_its_clothes(report):
    """Where a garment lies over the robot (`raster_under.seen`) the robot is seen through it, by the screen its own dots have; what stands
    out through it, a nearer depth, stays whole; cloth with nothing behind it is faint, through its own. Of two the farther is covered by
    the nearer, whichever is told first; in C as in numpy."""
    import numpy as np
    from tools.cores import raster_under
    grey, red, blue, share, built = (100, 100, 100, 7), (200, 0, 0, 255), (0, 0, 200, 255), 0.25, raster_under.library
    # Four dots: the robot under both garments, before them, nowhere, and alone.
    bare = np.array([[0.30, 0.50, 0.00, 0.30]]), np.array([[grey] * 4], np.uint8)
    tee, jeans = ((np.array([depths]), np.array([[ink] * 4], np.uint8)) for depths, ink in (((0.40, 0.40, 0.40, 0.0), red), ((0.35, 0.35, 0.0, 0.0), blue)))
    # Under its jeans 75, 75, 125, and that under its tee.
    want = [[106, 56, 94, 7], list(grey), [50, 0, 0, 255], list(grey)]
    for name, library in (('C', built), ('numpy', lambda: None)):
        raster_under.library = library
        try:
            told = [raster_under.seen(share, bare, worn) for worn in ([tee, jeans], [jeans, tee])]
        finally:
            raster_under.library = built
        report.check('the robot is seen through its tee and its jeans, what stands out of them whole, in ' + name,
                     all(ink[0].tolist() == want and np.allclose(depth, [[0.40, 0.50, 0.40, 0.30]]) for depth, ink in told), str(told[0][1][0].tolist()))


def test_a_worn_cloths_tone_is_one_in_every_raster(report):
    """A worn cloth (`lit.WORN`) is as pale or as dark as its uv's second tells, smooth between its corners, in the dots' C and in the
    triangles' as in numpy."""
    import numpy as np
    from coaxial.graphics import fsaa, lit
    from tools.cores import raster, raster_draw
    side = 9
    x, y = (each.ravel() for each in np.meshgrid(np.linspace(-0.5, 0.5, side), np.linspace(-0.5, 0.5, side)))
    places, facing = np.stack([x, y, 0.1 * x * y], 1), np.stack([0.3 * x, 0.2 * y, np.ones(side * side)], 1)
    uv = np.stack([0.0 * x, 0.8 * x], 1)
    inks = np.full(side * side, lit.paint((60, 90, 130), True) | lit.WORN, np.uint32)
    a = (np.arange(side - 1) + side * np.arange(side - 1)[:, None]).ravel()
    index = np.stack([a, a + 1, a + side + 1, a, a + side + 1, a + side], 1).reshape(-1, 3).astype(np.uint32)
    cam = {'width': 48, 'height': 40, 'distance': 3.0, 'scale': 110.0, 'cx': 24.0, 'cy': 20.0, 'aspect': 1.0}
    if raster_draw.splat_lit((places, facing, inks, uv), np.eye(3), cam, np.zeros(3), lit.UNDER, lit.LAYER_M) is None:
        return report.skip('a worn cloth in C and in numpy', 'no C compiler')
    dots = [lit.splat((places, facing, inks, uv), np.eye(3), cam, np.zeros(3))[1]]
    kept = raster_draw.splat_lit, raster.splat_bins
    raster_draw.splat_lit = raster.splat_bins = lambda *_given: None
    try:
        dots.append(lit.splat((places, facing, inks, uv), np.eye(3), cam, np.zeros(3))[1])
    finally:
        raster_draw.splat_lit, raster.splat_bins = kept
    drawn = [call(places, facing, uv, inks, index, np.eye(3), cam, centre=np.zeros(3))[1] for call in (fsaa.raster_mesh, fsaa.raster_mesh_py)]
    for name, (one, other) in (('dots', dots), ('triangles', drawn)):
        lit_, off = np.asarray(one)[..., :3].astype(int), np.abs(np.asarray(one)[..., :3].astype(int) - np.asarray(other)[..., :3])
        row = lit_[lit_.shape[0] // 2, :, 0]
        row = row[row > 0]
        report.check('a worn cloth\'s %s in C are numpy\'s' % name, off.max() <= 1 and len(row) > 8 and int(row[-2]) - int(row[1]) > 60,
                     '%d of 255 off at the most, from %d to %d across it' % (off.max(), row[1], row[-2]))


#: The suite, in this order.
ROSTER = [test_the_clothes_c_and_its_numpy_twin_are_one, test_a_cloth_lies_inside_every_layer_of_the_one_over_it, test_a_cloth_stands_clear_of_the_shells_it_hangs_on,
          test_a_cloth_goes_over_an_edge_whole_and_lies_midway_where_there_is_no_room,
          test_a_worn_cloths_tone_is_one_in_every_raster, test_the_robot_is_seen_through_its_clothes]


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
