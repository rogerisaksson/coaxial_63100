"""What lays the robot's dock right: its disparities, a step's smear, a chair's back, its own arrival."""
import math

import numpy as np

from machine import sown

#: The drawn pictures' seed, and the samples a pixel of their texture is laid at.
SEED, FINE = 63103, 8
#: The disparity a drawn wall runs through, px, across the picture: every fraction of a pixel many times over.
RUN_PX = (8.0, 15.0)


def _pair(rng, disparity):
    """(left, right) (H, W, 3) uint8 of a wall of drawn texture, each pixel the light over its own width, the left's told
    `disparity` (H, W) px off the right's."""
    H, W = disparity.shape
    fine = rng.random((H, (W + 4) * FINE))
    for axis, wide in ((0, 3), (1, 2 * FINE)):
        fine = np.mean([np.roll(fine, k, axis) for k in range(wide)], axis=0)
    fine = np.clip(128.0 + (fine - fine.mean()) * 40.0 / fine.std(), 0.0, 255.0)
    light = np.concatenate([np.zeros((H, 1)), np.cumsum(fine, axis=1)], axis=1) / FINE

    def seen(at):
        u = np.clip(at, 0.0, W + 3.0) * FINE
        i = np.minimum(u.astype(int), light.shape[1] - 2)
        r = np.arange(H)[:, None]
        return light[r, i] + (u - i) * (light[r, i + 1] - light[r, i])
    x = np.arange(W, dtype=float)[None, :].repeat(H, axis=0)
    return tuple(np.rint(seen(at + 1.0) - seen(at)).astype(np.uint8)[..., None].repeat(3, axis=2) for at in (x - disparity, x))


def test_a_disparity_is_placed_by_the_form_of_its_costs(report):
    """A wall drawn aslant, its disparity told: absolute costs are a V either side of it, and placed by one its error keeps
    no part of the disparity's own fraction - a parabola through them told a sawtooth of a tenth of a pixel -, in C as in
    numpy to the bit."""
    from machine.eyes import stereo
    H, W = stereo.H, stereo.W
    true = np.linspace(*RUN_PX, W)[None, :].repeat(H, axis=0)
    left, right = _pair(np.random.default_rng(SEED), true)
    (disp, kept), (twin, twin_kept) = stereo.cpu_disparity(left, right), stereo.cpu_disparity_twin(left, right)
    off, part = (disp - true)[kept], np.floor(10.0 * (true[kept] % 1.0)).astype(int)
    saw = np.array([np.median(off[part == k]) for k in range(10)])
    report.check("a disparity's error keeps no part of its fraction: within 0.06 px at every tenth of one",
                 kept.mean() > 0.5 and float(np.abs(saw - np.median(off)).max()) < 0.06,
                 'kept %.0f %%, by its tenths %s px' % (100.0 * kept.mean(), np.round(saw, 3).tolist()))
    report.check('placed in C as in numpy, bit for bit', np.array_equal(kept, twin_kept) and np.array_equal(disp[kept], twin[kept]),
                 '%d of %d apart' % (int((disp != twin)[kept & twin_kept].sum()), int(kept.sum())))


def test_a_steps_smear_lays_no_point(report):
    """A wall a pixel and more before another, its edge smeared into a ramp as a window smears it, beside a wall aslant:
    no neighbour's step tells the ramp, its points are of no one surface, and all but a few of both walls' are; the same
    points in C as in numpy, scatter and all, on pictures drawn at random."""
    from machine.eyes import stereo, surfaces, voxels
    from tools.cores import vision_plane
    rng = np.random.default_rng(SEED)
    H, W = stereo.H, stereo.W
    x = np.arange(W, dtype=float)
    half = 0.5 * stereo.WINDOW
    ramp = np.clip((x - 0.5 * W + half) / (2.0 * half), 0.0, 1.0)
    disp = (13.0 - 1.3 * ramp + 0.05 * np.maximum(x - 0.75 * W, 0.0))[None, :].repeat(H, axis=0) + rng.normal(0.0, 0.04, (H, W))
    kept = rng.random((H, W)) < 0.9
    rows, cols = (at * 4 for at in np.nonzero(kept[::4, ::4]))
    one = surfaces.kept(disp, kept, 4)[rows, cols]
    on_ramp, off_it = np.abs(cols - 0.5 * W) <= half, np.abs(cols - 0.5 * W) > half + surfaces.REACH[1]
    step = float(np.abs(np.diff(ramp)).max()) * 1.3
    report.check("a step's smear lays no point, its walls theirs, one aslant too, where no neighbour tells it",
                 step < stereo._EDGE_PX and not one[on_ramp].any() and one[off_it].mean() > 0.97,
                 'of %d on the ramp %d laid, of the walls %.1f %%; the ramp %.2f px a pixel' % (
                     int(on_ramp.sum()), int(one[on_ramp].sum()), 100.0 * one[off_it].mean(), step))
    apart = told = 0
    for _ in range(4):
        drawn = np.clip(20.0 + rng.normal(0.0, 0.03) * x + rng.normal(0.0, 0.2, (H, W)), 0.0, stereo.DISPARITIES - 1.0)
        drawn[rng.integers(0, H - 90):, rng.integers(0, W - 90):] -= sown.uniform(rng, 0.5, 6.0)
        held = rng.random((H, W)) < sown.uniform(rng, 0.05, 0.95)
        got = vision_plane.kept(held, drawn, surfaces.REACH + (4,), surfaces.GRAIN, voxels.SIGMA)
        twin = surfaces.kept_twin(drawn, held, 4)
        apart, told = apart + (twin.size if got is None else int((got != twin).sum())), told + int((held & ~twin).sum())
    report.check('the points of one surface kept in C as in numpy', apart == 0 and told > 0, '%d apart, %d let go' % (apart, told))


def test_a_chairs_back_in_pieces_tells_its_front(report):
    """A chair's back as a look told it, in halves and slips, the half nearest its edge at a corner: its front is across
    from the side its pieces hold the most of between them, not the one that half's middle leans to."""
    from machine.way import affordance
    ident = np.eye(3)
    seat = ('chair', (1.47, 0.438, 0.787), (0.282, 0.05, 0.211), ident, 1, 1.0, 0.0)
    pieces = [('chair', c, h, ident, k + 2, 1.0, 0.0) for k, (c, h) in enumerate((
        ((1.350, 0.885, 0.997), (0.150, 0.05, 0.011)), ((1.652, 0.877, 0.992), (0.048, 0.05, 0.008)),
        ((1.684, 0.630, 0.945), (0.078, 0.15, 0.061)), ((1.344, 0.680, 0.965), (0.154, 0.20, 0.065)),
        ((1.659, 0.786, 0.994), (0.041, 0.05, 0.005))))]
    walled = [('chair', (0.4, 0.9, 1.01), (1.9, 0.6, 0.02), ident, 9, 1.0, 0.0)]
    whole = [('chair', (1.47, 0.72, 1.02), (0.282, 0.25, 0.02), ident, 9, 1.0, 0.0)]
    told = {name: affordance.faced(seat, [seat] + among) for name, among in (
        ('in pieces', pieces), ('whole', whole), ('one with its wall', walled), ('none', []))}
    off = {name: None if f is None else abs(math.remainder(f - math.pi, math.tau)) for name, f in told.items()}
    report.check("a chair's front is across from its back, told whole, in pieces or one with a wall; none without one",
                 off['none'] is None and all(v is not None and v < 1e-9 for k, v in off.items() if k != 'none'), off)


def test_a_dock_is_laid_for_the_robots_own_arrival(report):
    """A chair with a block moved in beside it: past where the robot's turns from every arrival clear, its dock is laid for
    the arrival it comes by, on the stage its way's own arrival clears, and none where its way comes at it head on."""
    from machine.way import dock, route
    ident, at, seen = np.eye(3), (0.0, 0.11), []
    chair = ('chair', (1.46, 0.235, 0.8), (0.29, 0.235, 0.21), ident, 3, 1.0, 0.0)
    back = ('chair', (1.46, 0.72, 1.02), (0.29, 0.25, 0.02), ident, 5, 1.0, 0.0)
    for cm in range(202, 180, -1):
        things = [chair, back, ('wood', (0.01 * cm + 0.5, 0.375, 0.75), (0.5, 0.375, 0.75), ident, 4, 1.0, 0.0)]
        laid = dock.docked(at, things, 0.0, 'sit_chair', chair, 0.10)
        if laid is None:
            break
        cells = route.blocked(dock._dock_obstructions(things, 0.0, chair), 0.0)
        side, ahead = (dock.staged(dict(laid), prev, 0.0, things, 0.0, cells, ('sit_chair', chair, 0.10))
                       for prev in (at, tuple(np.subtract(laid['stage'], (0.0, 1.5)))))
        seen.append((cm, laid['own'], side is not None, ahead is not None))
    own = [s for s in seen if s[1]]
    report.check('its dock laid for its own arrival where no stage clears every one, and none laid it head on there',
                 not seen[0][1] and len(own) > 0 and all(side and not ahead for _cm, _own, side, ahead in own)
                 and all(ahead for _cm, mine, _side, ahead in seen if not mine), '(cm, own, by its way, head on) %s' % seen[-3:])


ROSTER = (test_a_disparity_is_placed_by_the_form_of_its_costs, test_a_steps_smear_lays_no_point,
          test_a_chairs_back_in_pieces_tells_its_front, test_a_dock_is_laid_for_the_robots_own_arrival)
