#!/usr/bin/env python3
"""What the robot's things afford it, told anew in C as a look moves them, beside its numpy twins. The C is
`tools.cores.afford` (wbc_afford.c), the twins `furniture_boxes.near_twin` and `affordance.covers`: looks drawn with
rows crept, turned, renamed or left, each row's nearness bit for bit; boxes' tops drawn under things of every height
and turn, each top's clear area bit for bit, its list's too; the robot's lodge's own things, every box's top on either slab and each thing crept in
turn; a look's time beside numpy's. The robot's squint's tiles matched and followed (`vision_squint.c`) beside
`squint`'s twins, bit for bit; a look's kept pixels gathered off its lattice (`vision_voxel.c`) beside `sight`'s twin; a map's tops
(`vision_tops.c`) beside `tops`' twin."""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from tools.dev.focus import chosen
from gynoid_kit import Report
from machine import sown

#: The draws and their seed; the kinds they are of; the surfaces drawn and the floor they lie on, cells.
DRAWS, SEED = 1500, 23
SURFACES, FLOOR = 300, (28, 28)
#: The pictures a squint's tiles are drawn on, their tiles each, and the times each kernel is run for its pace.
PICTURES, TILES, RUNS = 12, 160, 5
KINDS = ('chair', 'table', 'bed', 'box', 'wall', 'door')


def _turn(rng):
    """A turn about the floor's normal, or a whole rotation drawn for a fifth of the things."""
    if rng.random() < 0.2:
        q, _r = np.linalg.qr(rng.standard_normal((3, 3)))
        return q * np.sign(np.linalg.det(q))
    a = sown.uniform(rng, -math.pi, math.pi)
    return np.array([[math.cos(a), 0.0, math.sin(a)], [0.0, 1.0, 0.0], [-math.sin(a), 0.0, math.cos(a)]])


def _boxes(rng, n):
    """`affordance.Boxes` of n things drawn about a lodge's floor, their arrays beside them."""
    from machine.way import affordance
    centre = sown.uniform(rng, -3, 3, (n, 3)) * (1.0, 0.25, 1.0) + (0.0, 0.5, 0.0)
    half, R = sown.uniform(rng, 0.02, 1.2, (n, 3)), np.array([_turn(rng) for _ in range(n)])
    boxes = affordance.Boxes([(KINDS[k % len(KINDS)], centre[k], half[k], R[k], k, float(rng.integers(2)))
                              for k in range(n)])
    boxes.arrays = (centre, half, R)
    return boxes


def _rows(arrays):
    n = len(arrays[0])
    return [a.reshape(n, -1) for a in arrays]


def test_a_looks_rows_told_anew_in_c_as_in_numpy(report, _c):
    """Rows of a look drawn and the next look's crept by a hair, moved a cell, renamed or left: whether each is told
    anew, C's and the twin's alike."""
    from machine.eyes.voxels import CELL_M
    from machine.way import affordance, furniture_boxes
    from tools.cores import afford
    rng = np.random.default_rng(SEED)
    apart, rows, moved_draws = 0, 0, 0
    for draw in range(DRAWS):
        n = int(rng.integers(1, 90))
        was = _rows(_boxes(rng, n).arrays)
        now = [a.copy() for a in was]
        for k in rng.choice(n, int(rng.integers(0, min(n, 4) + 1)), replace=False):
            step = (1e-12, 1e-4, 0.3)[draw % 3]
            now[0][k] += rng.normal(0.0, step, 3)
            if draw % 7 == 0:
                now[2][k] = _turn(rng).ravel()
        told = rng.random(n) < (0.05 if draw % 5 == 0 else 0.0)
        got, twin = (afford.near(now, was, told, CELL_M, affordance.ROOT2),
                     furniture_boxes.near_twin(now, was, told, CELL_M, affordance.ROOT2))
        apart += got.shape != twin.shape or bool((got != twin).any())
        rows, moved_draws = rows + n, moved_draws + bool(twin.any())
    report.check('%d looks of %d rows, %d of them moving: each row told anew in C as in numpy' % (DRAWS, rows, moved_draws),
                 not apart and moved_draws > DRAWS // 2, '%d looks apart' % apart)


def _cleared(box, things, slab):
    """(C's, the twin's) clear of `box`'s top under `things` (`Boxes`) on `slab`, as `affordance.clear` lays them."""
    from machine.way import affordance
    from tools.cores import afford
    fb = affordance.footprint(box)
    h = fb[2]
    lo, hi, reach = affordance.top(box) + slab[0], affordance.top(box) + slab[1], math.hypot(h[0], h[1])
    other = np.array([t is not box for t in things], bool)
    return (afford.clear(things.arrays, other, fb, lo, hi, reach, affordance.ROOT2),
            float(4.0 * h[0] * h[1]) - sum(affordance.covers(box, things, fb, (lo, hi), reach).tolist()))


def test_a_tops_clear_area_in_c_as_in_numpy(report, _c):
    """Boxes' tops drawn under things of every height and turn, on the seat's and the bed's slabs and on slabs drawn:
    each top's clear area C's and numpy's to the bit, and the list's (`affordance.covered` a thing at a time)."""
    from machine.way import affordance
    rng = np.random.default_rng(SEED + 1)
    apart, listed, tops, covered = 0, 0, 0, 0
    for draw in range(DRAWS):
        things = _boxes(rng, int(rng.integers(1, 70)))
        box = things[int(rng.integers(len(things)))] if draw % 4 else _boxes(rng, 1)[0]
        lo = float(sown.uniform(rng, -0.6, 0.2))
        for slab in (affordance.SEAT_CLEAR, affordance.BED_CLEAR, (lo, lo + float(sown.uniform(rng, 0.0, 1.5)))):
            got, twin = _cleared(box, things, slab)
            apart += np.float64(got).tobytes() != np.float64(twin).tobytes()
            listed += np.float64(got).tobytes() != np.float64(affordance.clear(box, list(things), slab)).tobytes()
            tops, covered = tops + 1, covered + (twin < 4.0 * float(box[2][0]) * float(box[2][2]))
    report.check('%d tops, %d of them covered: each clear area C\'s as numpy\'s, and as the list\'s' % (tops, covered),
                 not apart and not listed and covered > tops // 8, '%d apart, %d from the list' % (apart, listed))


def test_the_lodges_things_told_in_c_as_in_numpy(report, _c):
    """The robot's lodge's own things as its session lays them: every box's top on either slab clear in C as in
    numpy, each thing crept in turn told anew alike; a look's re-telling in C beside numpy's."""
    from machine.eyes.voxels import CELL_M
    from machine.process import worker
    from machine.world import physics
    from machine.way import affordance, furniture_boxes
    from tools.cores import afford
    was = physics.ROOM, physics.SIGHT
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    try:
        s = worker.session()
        g = s['g']
        while g['t'] < 0.1:
            worker.stepped(s)
        boxes = furniture_boxes.boxes_at(g['things'], range(len(g['things'])))
    finally:
        physics.ROOM, physics.SIGHT = was
    apart = sum(np.float64(a).tobytes() != np.float64(b).tobytes()
                for box in boxes for slab in (affordance.SEAT_CLEAR, affordance.BED_CLEAR)
                for a, b in [_cleared(box, boxes, slab)])
    rows = _rows(boxes.arrays)
    told, crept = np.zeros(len(boxes), bool), 0
    for k in range(len(boxes)):
        now = [a.copy() for a in rows]
        now[0][k] += (1e-4, 0.0, -1e-4)
        got, twin = (afford.near(now, rows, told, CELL_M, affordance.ROOT2),
                     furniture_boxes.near_twin(now, rows, told, CELL_M, affordance.ROOT2))
        crept += bool((got != twin).any())
    pace = []
    for fn in (afford.near, furniture_boxes.near_twin):
        t0 = time.perf_counter()
        for _ in range(200):
            fn(now, rows, told, CELL_M, affordance.ROOT2)
        pace.append(1e6 * (time.perf_counter() - t0) / 200)
    report.check("the lodge's %d things: every top's clear and each crept thing's telling in C as in numpy "
                 '(%.1f us a telling, numpy %.1f)' % (len(boxes), pace[0], pace[1]),
                 len(boxes) > 10 and not apart and not crept, '%d tops apart, %d tellings apart' % (apart, crept))


def test_a_bridged_surface_split_in_c_as_in_numpy(report, _c):
    """Surfaces drawn of one to three floor rectangles, cells dropped here and there, under free space seen and told
    drawn: the pieces `footprints.surface_pieces` splits them in (`vision_voxel.c`) its numpy twin's, cell for cell and
    in their order; bridged ones among them split, whole rectangles kept whole."""
    from machine.eyes import footprints
    rng = np.random.default_rng(SEED + 2)
    apart, split, whole = 0, 0, 0
    for draw in range(SURFACES):
        on = np.zeros(FLOOR, bool)
        for _part in range(1 + draw % 3):
            (i_lo, k_lo), (i_n, k_n) = rng.integers(1, 16, 2), rng.integers(1, 11, 2)
            on[i_lo:i_lo + i_n, k_lo:k_lo + k_n] = True
        on &= rng.random(FLOOR) < 0.97
        i_at, k_at = np.nonzero(on)
        at = (i_at, rng.integers(3, 5, len(i_at)), k_at)
        free, told = (rng.integers(0, 3, (FLOOR[0], 8, FLOOR[1])).astype(np.int32) for _ in range(2))
        got, twin = footprints.surface_pieces(at, free, told), footprints.surface_pieces_twin(at, free, told)
        apart += len(got) != len(twin) or any(not np.array_equal(u, v) for a, b in zip(got, twin) for u, v in zip(a, b))
        split, whole = split + (len(twin) > 1), whole + (len(twin) == 1)
    clear = np.zeros((FLOOR[0], 8, FLOOR[1]), np.int32)
    i_at, k_at = (a.ravel() for a in np.mgrid[4:12, 5:20])
    kept = footprints.surface_pieces((i_at, np.full(len(i_at), 3), k_at), clear + 1, clear)
    round_, both = (i_at + k_at > 10) & (i_at + k_at < 29), (i_at < 7) | (k_at < 8)
    bed, bent = ([fn((i_at[on], np.full(on.sum(), 3), k_at[on]), clear + 1, clear)
                  for fn in (footprints.surface_pieces, footprints.surface_pieces_twin)] for on in (round_, both))
    report.check('a bed whose rounded corners are free is whole, an angle of two arms parted, in C and in numpy',
                 [len(p) for p in bed] == [1, 1] and min(len(p) for p in bent) > 1, 'a bed in %s, an angle in %s' % (
                     [len(p) for p in bed], [len(p) for p in bent]))
    report.check('%d surfaces, %d of them split: each piece C\'s as numpy\'s, a whole rectangle in free space kept whole'
                 % (SURFACES, split), not apart and split > SURFACES // 8 and whole > SURFACES // 8 and len(kept) == 1,
                 '%d apart, %d whole, the rectangle in %d' % (apart, whole, len(kept)))


def test_a_looks_lattice_gathered_in_c_as_in_numpy(report, _c):
    """Pictures drawn kept here and there, of sizes a stride divides and does not: the kept pixels on every stride's
    rows and columns (`vision_regions.lattice`, `vision_voxel.c`) `sight_eyes._lattice_twin`'s - rows, columns, disparities and
    colours, bit for bit -, all kept and none kept among them."""
    from machine.eyes import sight_eyes
    from tools.cores import vision_regions
    rng = np.random.default_rng(SEED + 4)
    apart, told = 0, 0
    for draw in range(SURFACES):
        shape, every = tuple(int(v) for v in rng.integers(1, 70, 2)), int(rng.integers(1, 6))
        kept = rng.random(shape) < (0.0, 0.5, 1.0)[draw % 3]
        disp, rgb = rng.random(shape) * 70.0, rng.integers(0, 256, shape + (3,)).astype(np.uint8)
        got, twin = vision_regions.lattice(kept, disp, rgb, every), sight_eyes._lattice_twin(kept, disp, rgb, every)
        apart += got is None or not _same(got, twin)
        told += len(twin[0])
    report.check('%d pictures: each kept pixel of the lattice C\'s as numpy\'s, %d of them' % (SURFACES, told),
                 not apart and told > SURFACES, '%d pictures apart' % apart)


def test_a_maps_tops_told_in_c_as_in_numpy(report, _c):
    """Maps drawn - voxels occupied in stacks and slabs, points in some and none in others, level and scattered,
    seen through above here and there -, small ones and one the room's size: the tops `vision_regions.topped`
    (`vision_tops.c`) tells `tops.topped_twin`'s, voxel for voxel; tops grown through level neighbours in
    some of them (more tops than with no spread counted level); the room's map's time beside numpy's."""
    from machine.eyes import tops, voxels
    from tools.cores import vision_regions
    rng = np.random.default_rng(SEED + 5)
    apart, told, grew, pace = 0, 0, 0, (0.0, 0.0)
    for draw in range(SURFACES):
        room = draw == 0
        shape = (70, 23, 70) if room else tuple(int(v) for v in rng.integers(1, 12, 3))
        occ = rng.random(shape) < (0.15, 0.5, 0.9)[draw % 3]
        occ[:, : shape[1] // 2] |= rng.random((shape[0], 1, shape[2])) < 0.3
        moments = np.zeros(shape + (7,))
        count = rng.integers(0, 4, shape) * (rng.random(shape) < 0.7)
        mean, sd = rng.random(shape) * 2.0, rng.random(shape) * (0.0, 0.02, 0.06)[draw % 3]
        moments[..., 0], moments[..., 5], moments[..., 6] = count, count * mean, count * (mean * mean + sd * sd)
        free = (rng.integers(0, 3, shape) * (rng.random(shape) < 0.8)).astype(np.int32)
        lim = (0.5 * voxels.CELL_M, voxels.CELL_M / math.sqrt(12.0))
        t_c, got = _paced(lambda: vision_regions.topped(occ, moments, free, lim))
        t_n, twin = _paced(lambda: tops.topped_twin(occ, moments, free, voxels.CELL_M))
        apart += got is None or got.dtype != twin.dtype or not np.array_equal(got, twin)
        bare = vision_regions.topped(occ, moments, free, (lim[0], 0.0))
        told, grew = told + int(twin.sum()), grew + int(bare is not None and int(bare.sum()) < int(twin.sum()))
        pace = (t_c, t_n) if room else pace
    report.check('%d maps: each top C\'s as numpy\'s, %d tops among them, grown through level neighbours in %d maps '
                 '(the room\'s map %.2f ms, numpy %.2f)' % ((SURFACES, told, grew) + pace),
                 not apart and told > SURFACES and grew > SURFACES // 8, '%d maps apart' % apart)


def _pictures(rng):
    """(left, right, rows, columns, right columns): a textured picture, the same moved 5 to 20 px across and a part
    of a pixel down with a grain on it and a patch laid flat, and TILES tiles' places on both."""
    from machine.eyes import squint, stereo
    reach = stereo.WINDOW // 2 + squint.REACH + 1
    gl = squint._smoothed(rng.random((stereo.H, stereo.W)) * 255.0)
    move = int(rng.integers(5, 21))
    gr = np.roll(gl, -move, axis=1)
    gr = gr + rng.random() * (np.roll(gr, 1, axis=0) - gr) + rng.standard_normal(gr.shape)
    gr[100:140, 200:260] = 7.0
    pr = rng.integers(reach, stereo.H - reach - 1, TILES)
    pc = rng.integers(reach + move, stereo.W - reach - 1, TILES)
    return gl, gr, pr, pc, pc - move


def _same(got, twin):
    """Whether each array of `got` is its `twin`'s, bit for bit."""
    return all(u.tobytes() == v.tobytes() and u.dtype == v.dtype for u, v in zip(got, twin))


def _paced(fn):
    """(fn's least time of RUNS, ms, what it returned)."""
    took = []
    for _ in range(RUNS):
        t0 = time.perf_counter()
        got = fn()
        took.append(1e3 * (time.perf_counter() - t0))
    return min(took), got


def test_the_squints_tiles_matched_and_followed_in_c_as_in_numpy(report, _c):
    """Pictures drawn textured, their right ones moved across and down under a grain, a flat patch in each: every
    tile's window and best place (`vision_squint.matched`) and every window followed from about its place - along
    a slope drawn, some from a picture's edge, some on the flat patch - (`vision_squint.followed`) `squint`'s numpy
    twins', bit for bit; windows held and windows let go among them; each kernel's time beside its twin's."""
    from machine.eyes import epipolar, squint, stereo
    from tools.cores import vision_squint
    rng = np.random.default_rng(SEED + 3)
    apart, held, let, pace = 0, 0, 0, np.zeros(4)
    for _draw in range(PICTURES):
        gl, gr, pr, pc, rc = _pictures(rng)
        reach, lim = (stereo.WINDOW, squint.REACH, squint.SIDE), (squint.BORDER_PAD_PX, 1.0 / (1 << epipolar.BITS))
        t_c, got = _paced(lambda: vision_squint.matched(gl, gr, (pr, pc, rc), reach))
        t_n, twin = _paced(lambda: squint._matched_twin(gl, gr, pr, pc, rc))
        y, x = pr + sown.uniform(rng, -0.6, 0.6, TILES), rc + sown.uniform(rng, -0.6, 0.6, TILES)
        y[:8], x[8:16] = sown.uniform(rng, 0.0, 5.0, 8), stereo.W - sown.uniform(rng, 1.0, 5.0, 8)
        y[16:24], x[16:24] = 120.0, sown.uniform(rng, 215.0, 245.0, 8)
        slope = sown.uniform(rng, -0.3, 0.3, (TILES, 2)) * (rng.random((TILES, 1)) < 0.7)
        t_cf, on = _paced(lambda: vision_squint.followed(gr, twin[0], (y, x), slope, lim))
        t_nf, on_twin = _paced(lambda: squint._followed_twin(gr, twin[0], y, x, slope))
        apart += got is None or on is None or not _same(got, twin) or not _same(on, on_twin)
        held, let, pace = held + int(on_twin[2].sum()), let + int((~on_twin[2]).sum()), pace + (t_c, t_n, t_cf, t_nf)
    report.check('%d pictures of %d tiles: each window, its best place and where it is followed to C\'s as numpy\'s, '
                 'windows held and let go among them (matched %.2f ms, numpy %.2f; followed %.2f ms, numpy %.2f)'
                 % ((PICTURES, TILES) + tuple(pace / PICTURES)), not apart and held > TILES and let > PICTURES * 16,
                 '%d pictures apart, %d held, %d let go' % (apart, held, let))


ROSTER = (test_a_looks_rows_told_anew_in_c_as_in_numpy, test_a_tops_clear_area_in_c_as_in_numpy,
          test_the_lodges_things_told_in_c_as_in_numpy, test_a_bridged_surface_split_in_c_as_in_numpy,
          test_the_squints_tiles_matched_and_followed_in_c_as_in_numpy,
          test_a_looks_lattice_gathered_in_c_as_in_numpy, test_a_maps_tops_told_in_c_as_in_numpy)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    from tools.cores.build import find_cc
    if find_cc() is None:
        print('  SKIP  no host C compiler; setup.ps1 installs one')
        print('\n0 passed, 0 failed')
        return 0
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report, None)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
