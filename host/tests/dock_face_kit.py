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


ROSTER = (test_a_disparity_is_placed_by_the_form_of_its_costs, test_a_steps_smear_lays_no_point)
