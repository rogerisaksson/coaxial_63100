"""The robot's clothes' C: each entry as its numpy twin, a worn cloth's tone one in every raster."""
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
        ('drawn', (4, 5), (four, rng.random((300, 4))), share, (at, at[::-1].copy(), rng.normal(size=(300, 3))), places[0], at, at),
        ('under', (5,), (corner, corner[::-1].copy()), 0.1 * share, 2.0, at, at / np.linalg.norm(at, axis=1)[:, None], at)]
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
ROSTER = [test_the_clothes_c_and_its_numpy_twin_are_one, test_a_worn_cloths_tone_is_one_in_every_raster]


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
