#!/usr/bin/env python3
"""C11 `wbc_registry.c`, `vision.c`, and `way.c` kernels held bit-for-bit against their NumPy twins."""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from tools.dev.focus import chosen
from gynoid_kit import Report
from registry_merge_kit import test_a_thing_told_anew_under_another_id_stays_one_slot
from registry_noise_kit import test_a_looks_depth_noise_told_on_its_tops, test_covers_joined_and_reached_in_c_as_in_numpy
from machine import sown

#: The draws' looks and their seed; the kinds they are of; the robot's door errand's seconds.
LOOKS, SEED, DOOR_S = 600, 17, 16.0
KINDS = ('chair', 'table', 'lamp', 'bed', 'glass', 'box', 'wall', 'door')


def _same(c, twin):
    """The fields of the C's slots and the twin's apart, bit for bit, and whether their classes match: (names, ok)."""
    a, b = c['rows'], twin['rows']
    apart = [name for name in a if a[name].tobytes() != b[name].tobytes()]
    return apart, c['kinds'] == twin['kinds']


def _turn(rng):
    q, _r = np.linalg.qr(rng.standard_normal((3, 3)))
    return q * np.sign(np.linalg.det(q))


def _head(rng):
    yaw, pitch = sown.uniform(rng, -math.pi, math.pi), sown.uniform(rng, -0.3, 0.3)
    w, x, y, z = (math.cos(pitch / 2) * math.cos(yaw / 2), math.sin(pitch / 2) * math.cos(yaw / 2),
                  math.cos(pitch / 2) * math.sin(yaw / 2), -math.sin(pitch / 2) * math.sin(yaw / 2))
    return {'pos': np.array([sown.uniform(rng, -2, 2), 1.5, sown.uniform(rng, -2, 2)]), 'quat': np.array([w, x, y, z])}


def _thing(rng, k):
    """A thing drawn: its kind, centre, half sizes, rotation, its id (none for a third) and whether over it is clear."""
    return [KINDS[k % len(KINDS)], sown.uniform(rng, -4, 4, 3) * (1.0, 0.3, 1.0) + (0.0, 0.6, 0.0), sown.uniform(rng, 0.03, 0.8, 3),
            _turn(rng), int(k + 1) if k % 3 else 0, float(rng.integers(2))]


def _drawn(rng, things, t):
    """The things as a look sees them `t` on: some moved a little, a few a lot, some unseen, some new; a twin of one
    beside it at times (the loop's path)."""
    for th in things:
        th[1] = th[1] + rng.normal(0.0, 0.004, 3) + (rng.normal(0.0, 0.3, 3) if rng.random() < 0.02 else 0.0)
        th[2] = np.abs(th[2] + rng.normal(0.0, 0.002, 3)) + 0.01
    if rng.random() < 0.3:
        things.append(_thing(rng, len(things) + int(1e3 * t)))
    look = [tuple(th) for th in things if rng.random() > 0.15]
    if look and rng.random() < 0.2:
        kind, at, half, R, _i, clear = look[int(rng.integers(len(look)))]
        look.append((kind, at + rng.normal(0.0, 0.01, 3), half, R, 0, clear))
    return look


def test_the_robots_map_looks_in_c_as_in_numpy(report, c):
    """Drawn looks through both, passed and seen in turn: every field and class bit for bit after each - the loop's,
    a full registry's eviction and the frustum's paths all taken."""
    from machine.eyes import registry
    rng = np.random.default_rng(SEED)
    got, twin = registry.laid(), registry.laid(twin=True)
    things, t, worst, paths = [_thing(rng, k) for k in range(40)], 0.0, [], {'full': 0, 'moving': 0, 'pruned': 0}
    for k in range(LOOKS):
        dt = float(rng.choice((0.009, 0.05, 0.4)))
        t += dt
        head, everywhere = _head(rng), bool(k % 3 == 0)
        if k == LOOKS // 2:
            things = [_thing(rng, 5000 + j) for j in range(registry.SLOTS)]
        look = _drawn(rng, things, t)[:registry.SLOTS]
        for slots in (got, twin):
            registry.passed(slots, head, dt)
            registry.seen(slots, look, head, t, everywhere=everywhere)
        apart, alike = _same(got, twin)
        if apart or not alike:
            worst.append((k, apart, alike))
        r = twin['rows']
        paths['full'] += int(r['on'].sum()) == registry.SLOTS
        paths['moving'] += int((r['moving'] > 0).sum() > 0)
        paths['pruned'] += int(((r['on'] == 0) & (r['salience'] != 0)).sum() > 0)
    report.check('its map looks in C as in numpy, every field and class bit for bit after each of %d looks' % LOOKS,
                 not worst and all(paths.values()), 'apart %s; looks full %d, a thing moving %d, pruned %d'
                 % (worst[:3], paths['full'], paths['moving'], paths['pruned']))


def test_the_robots_lodge_looks_in_c_as_in_numpy(report, c):
    """The robot's lodge's looks as it walks out of its door (`told`), the robot's registry's C and a numpy
    twin fed each, and a third fed as its vision apart is (`vision.main`: the rows not the same objects as the
    last look's, kept and restacked alone): every field and class bit for bit after each look; a look's time beside
    numpy's."""
    from machine.eyes import registry, vision
    from machine.world import room
    from tools.sim import told
    twins, spent, worst = {}, ([], []), []
    start = vision.Here.start
    changer = vision.Apart.__new__(vision.Apart)
    changer._looks = []

    def beside(self, g, looks, head, dt, everywhere, at=None):
        twin, apart_ = twins.get(id(g['registry']), (None, None))
        if twin is None:
            twin, apart_ = twins[id(g['registry'])] = registry.laid(twin=True), (registry.laid(), {'looks': []})
        t = g['t'] if at is None else at
        t0 = time.perf_counter()
        start(self, g, looks, head, dt, everywhere, at)
        t1 = time.perf_counter()
        registry.passed(twin, head, dt)
        registry.seen(twin, looks, head, t, everywhere=everywhere)
        t2 = time.perf_counter()
        changed, (slots, kept) = changer._changed(looks), apart_
        kept['looks'] = kept['looks'] if len(kept['looks']) == len(looks) else [None] * len(looks)
        for k, look in changed.items():
            kept['looks'][k] = look
        registry.passed(slots, head, dt)
        registry.seen(slots, kept['looks'], head, t, everywhere=everywhere, kept=kept, changed=changed)
        spent[0].append(t1 - t0)
        spent[1].append(t2 - t1)
        apart, alike = _same(g['registry'], twin)
        restacked, kinds = _same(slots, twin)
        if apart or not alike or restacked or not kinds:
            worst.append((round(g['t'], 3), apart, alike, restacked, kinds))
    vision.Here.start = beside
    try:
        r = told.Run(room=True)
        r.tell(say='exit_door')
        r.go(DOOR_S, lambda q: float(q.s['g']['world'].data.qpos[2]) > room.TO)
    finally:
        vision.Here.start = start
    report.check("the robot's lodge's looks in C as in numpy walking out of its door, passed whole and restacked as the robot's vision "
                 "apart's, every field and class bit for bit",
                 len(spent[0]) > 400 and not worst, '%d looks, apart %s' % (len(spent[0]), worst[:3]))
    us = [1e6 * float(np.median(each)) for each in spent]
    report.check("a look of the robot's lodge in C on this host", us[0] < us[1], '%.0f us a look, numpy %.0f' % tuple(us))


def _bits(things):
    """Every number of `things` (`things.things`' laid) as bytes, row by row and in its arrays, with its kinds and
    slots: two the same to the bit, a zero's sign too."""
    rows = [(t[0], t[4], np.array([*t[1], *t[2], *np.ravel(t[3]), t[5], t[6]], float).tobytes()) for t in things]
    return rows, tuple(a.tobytes() for a in things.arrays), [type(x) for t in things for x in t[1]]


def test_a_looks_rows_patched_as_laid_whole(report, c):
    """The robot's vision apart says a look's rows that moved alone (`vision.ROWS`): `registry.moved` finds every row
    whose numbers are not the last look's to the bit - a zero's sign flipped among them - and `things.patched` lays
    the robot's things from them as `things.things` lays the look whole, every number and type to the bit, the other
    rows the same tuples; a look of other things or slots told whole (None)."""
    from machine.eyes import registry, things
    rng, worst, told = np.random.default_rng(SEED), [], 0
    for _ in range(200):
        n = int(rng.integers(1, 90))
        was = (['k%d' % int(k) for k in rng.integers(0, 6, n)], rng.normal(size=(n, 3)), sown.uniform(rng, 0.01, 1, (n, 3)),
               rng.normal(size=(n, 3, 3)), list(range(n)), rng.integers(0, 2, n).astype(float).tolist(),
               sown.uniform(rng, 0, 0.1, n).tolist())
        now = [list(was[0]), was[1].copy(), was[2].copy(), was[3].copy(), list(was[4]), list(was[5]), list(was[6])]
        rows = sorted(set(rng.integers(0, n, int(rng.integers(0, 4))).tolist()))
        for k in rows:
            field = int(rng.integers(0, 5))
            if field == 0:
                now[1][k, int(rng.integers(3))] += 1e-12
            elif field == 1:
                now[2][k] *= 1.0 + 1e-15
            elif field == 2:
                now[3][k, 1, 2] = -now[3][k, 1, 2] if now[3][k, 1, 2] else -0.0
            else:
                now[5 + field - 3][k] = -0.0 if not now[5 + field - 3][k] else now[5 + field - 3][k] * 2.0
        now[3][rows[:1], 0, 0] = 0.0
        was[3][rows[:1], 0, 0] = -0.0
        found = registry.moved(was, now)
        assert found is not None, 'the same things and slots told whole'
        laid = things.patched(things.things(was), found, (now[1][found], now[2][found], now[3][found],
                                                              [now[5][k] for k in found], [now[6][k] for k in found]))
        whole = things.things(now)
        told += len(found)
        if found.tolist() != rows or _bits(laid) != _bits(whole):
            worst.append((n, rows, found.tolist()))
    others = (registry.moved((['other'] * len(now[0]), *was[1:]), now),
              registry.moved((*was[:4], [k + 1 for k in was[4]], *was[5:]), now))
    report.check("a look's rows that moved found to the bit and patched as the look laid whole (%d rows over 200 looks), "
                 "a look of other things or slots told whole" % told, not worst and others == (None, None),
                 '%d apart: %s; %s' % (len(worst), worst[:2], others))


def test_c11_vision_and_way_bit_exact_parity(report, _c):
    """C11 `vision.c` epipolar warp, stereo SGM disparity, 3D voxel raycast/scatter, and `way.c` 8-way A* match twins."""
    from machine.eyes import epipolar, gimbal, grids, stereo, voxels
    from tools.cores import vision as vision_core, way as way_core
    rng = np.random.default_rng(77)
    fine_l = rng.integers(0, 256, (epipolar.FINE * stereo.H, epipolar.FINE * stereo.W, 3), dtype=np.uint8)
    fine_r = np.roll(fine_l, -28, axis=1)
    laid = epipolar.Laid(gimbal.eye('left', (0.12, -0.08)), gimbal.eye('right', (0.10, -0.08)), xp=np)
    a_c, b_c = laid.warped_on(fine_l, 0, in_c=True), laid.warped_on(fine_r, 1, in_c=True)
    a_py, b_py = laid.warped_on(fine_l, 0, in_c=False), laid.warped_on(fine_r, 1, in_c=False)
    warp_same = np.array_equal(a_c, a_py) and np.array_equal(b_c, b_py)
    got_d, got_k = stereo.cpu_disparity(a_c, b_c)
    twin_d, twin_k = stereo.cpu_disparity_twin(a_py, b_py)
    disp_same = np.array_equal(got_d.view(np.uint64), twin_d.view(np.uint64)) and np.array_equal(got_k, twin_k)

    pal = {'wood': (180, 140, 90), 'wall': (210, 210, 210)}
    m_c, m_py = voxels.Map(pal), voxels.Map(pal)
    vox_same = True
    for _ in range(4):
        xyz = sown.uniform(rng, np.array([-2.5, 0.05, -1.5]), np.array([2.5, 2.2, 4.0]), (6000, 3))
        rgb = rng.integers(0, 256, (6000, 3), dtype=np.uint8)
        eye = sown.uniform(rng, np.array([-0.5, 1.3, -0.5]), np.array([0.5, 1.6, 0.5]), 3)
        f_c, f_py = m_c.add(xyz, rgb, eye), m_py.add_twin(xyz, rgb, eye)
        vox_same = (vox_same and np.array_equal(f_c, f_py)
                    and np.array_equal(m_c.hits, m_py.hits)
                    and np.array_equal(m_c.told, m_py.told)
                    and np.array_equal(m_c.free, m_py.free)
                    and np.array_equal(m_c.top.view(np.uint64), m_py.top.view(np.uint64))
                    and np.array_equal(m_c.moments.view(np.uint64), m_py.moments.view(np.uint64))
                    and np.array_equal(m_c.colour.view(np.uint32), m_py.colour.view(np.uint32)))
    bad_xyz = np.array([[np.nan, 1.0, 1.0], [1.0, np.inf, 1.0], [1.0, 1.0, -np.inf]])
    bad_rgb = np.zeros((3, 3), dtype=np.uint8)
    hits_before = m_c.hits.copy()
    bad_flat = m_c.add(bad_xyz, bad_rgb, np.array([0.0, 1.4, 0.0]))
    vox_same = vox_same and np.array_equal(bad_flat, np.full(3, -1)) and np.array_equal(m_c.hits, hits_before)
    astar_off = 0
    for _ in range(40):
        grid = sown.uniform(rng, 1.0, 5.0, (32, 32))
        grid[rng.random((32, 32)) < 0.25] = np.inf
        s_pt, g_pt = (int(rng.integers(0, 32)), int(rng.integers(0, 32))), (int(rng.integers(0, 32)), int(rng.integers(0, 32)))
        grid[s_pt], grid[g_pt] = 1.0, 1.0
        astar_off += grids.astar(grid, s_pt, g_pt) != grids.astar_twin(grid, s_pt, g_pt)
    report.check('C11 vision.c warp, SGM, voxel raycast/scatter, and way.c A* match twins bit-for-bit',
                 vision_core.ensure() is not None and way_core.ensure() is not None
                 and warp_same and disp_same and vox_same and astar_off == 0,
                 'warp=%s disp=%s vox=%s astar_off=%d' % (warp_same, disp_same, vox_same, astar_off))
    from machine.way import obstacles, route
    pts_s = np.array([[0.0, 0.0], [1.0, 1.0], [2.0, 2.0], [3.0, 3.0]])
    up_r = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    th_s = [('chair', (10.0, 0.5, 10.0), (0.3, 0.5, 0.3), up_r, 0, 1.0)]
    c_scalar = obstacles.costed(pts_s, th_s, 0.0, seen=1.0)
    c_vec = obstacles.costed(pts_s, th_s, 0.0, seen=np.ones(len(pts_s)))
    c_nan = way_core.costed(
        np.array([[0.0, 0.0]]), np.array([[2.0, 0.0], [0.0, 10.0]]),
        np.array([[[1.0, 0.0], [0.0, 1.0]], [[1.0, 0.0], [0.0, 1.0]]]),
        np.array([[0.5, 0.5], [np.nan, 0.5]]), np.array([0.5, 0.5]),
        None, (True, 1.0, 0.5), unk_cfg=(False, 0.0), seen=np.array([1.0]), clear_first=True,
    )
    route.grid()
    report.check('way.costed broadcasts scalar seen, preserves NaN half-extents, and route.grid_held is a tuple',
                 np.array_equal(c_scalar, c_vec) and c_nan is not None and bool(np.isnan(c_nan[0]))
                 and isinstance(route.grid_held, tuple),
                 'scalar_eq=%s nan=%s grid=%s' % (np.array_equal(c_scalar, c_vec), c_nan, type(route.grid_held).__name__))
    from machine.way import steer, words
    mover = [('chair', (0.0, 0.5, 1.0), (0.20, 0.4, 0.20), up_r, 8, 1.0, 0.0, (0.8, 0.0))]
    c_mov = route.costs(mover, 0.0)
    ia, ja = route.cell(0.65, 1.0)
    ib, jb = route.cell(-0.65, 1.0)
    sw_r = steer.swirl({'things': [('chair', (0.0, 0.5, 0.42), (0.12, 0.4, 0.12), up_r, 8, 1.0, 0.0, (-0.35, 0.0))]}, (0.0, 0.0), 0.0, 99)
    sw_l = steer.swirl({'things': [('chair', (0.0, 0.5, 0.42), (0.12, 0.4, 0.12), up_r, 8, 1.0, 0.0, (0.35, 0.0))]}, (0.0, 0.0), 0.0, 99)
    vm = voxels.Map(pal)
    vm.hits[10:20, 1, 10:20] = 3
    vm.looks = 2
    sg = words.seen_grid({'eyes': 1, 'keep': type('K', (), {'map': vm})()})
    c_seen = route.costs([], 0.0, seen=sg)
    report.check('mover velocity wake penalizes bow cells, stern swirl biases behind movers, and stereo seen grid weights unseen cells',
                 float(c_mov[ia, ja]) > float(c_mov[ib, jb]) + 1.0 and sw_r > 0.02 and sw_l < -0.02
                 and sg is not None and float(c_seen[40, 40]) > float(c_seen[15, 15]) + 0.4,
                 (round(float(c_mov[ia, ja]), 3), round(float(c_mov[ib, jb]), 3), round(sw_r, 4), round(sw_l, 4)))
    bad_d = np.full((4, 4, 3), -1.0, dtype=np.float64)
    bad_d[0, 0, 0], bad_d[0, 1, 1], bad_d[0, 2, 0] = np.nan, np.inf, -np.inf
    epi_got = vision_core.epi_from_d(bad_d, 4, 4, 100.0, 5, 2)
    assert epi_got is not None
    (ev, eu), eon, _ = epi_got
    kept_c = laid.kept(got_d)
    inner = laid._inner
    assert inner is not None
    rows_e, cols_e = stereo.indices(np)
    kept_py = inner[0] & inner[1][rows_e, np.clip(np.rint(cols_e - got_d).astype(np.int64), 0, stereo.W - 1)]
    ro_ok = (not laid.planes.flags.writeable and not laid.on[0].flags.writeable
             and not laid.at[0][0].flags.writeable and not inner[0].flags.writeable)
    report.check('epi_from_d rejects non-finite rays cleanly, epi_kept matches numpy, and Laid cache is read-only',
                 not bool(eon[0, 0]) and not bool(eon[0, 1]) and not bool(eon[0, 2])
                 and int(ev[0, 0]) == 0 and int(eu[0, 0]) == 0
                 and np.array_equal(kept_c, kept_py) and ro_ok,
                 'on=%s kept_eq=%s ro=%s' % (eon[0, :3].tolist(), np.array_equal(kept_c, kept_py), ro_ok))
    mixed_pts = [(0, 0), (2.5, 0.0), (2.5, 2.5), (0.0, 2.5), (1.0, 1.0), (1.2, 1.3), (0.5, 0.5), (1.5, 1.5)]
    h_mixed = grids.convex(mixed_pts)
    h_set = grids.convex({(i, i * i) for i in range(10)})
    h_gen = grids.convex((i, i * i) for i in range(10))
    big_x = (1 << 55) + 1
    h_big = grids.convex([(0.0, 0.0), (big_x, 0), (big_x, 1), (0, 10), (1, 1), (2, 2), (3, 3), (4, 4)])
    bad_shape = vision_core.convex_f64(np.zeros((5, 3)))
    report.check('grids.convex handles iterables, mixed int/float, large ints, and invalid shapes safely',
                 h_mixed == [(0, 0), (2.5, 0.0), (2.5, 2.5), (0.0, 2.5)] and h_set == h_gen and len(h_set) == 10
                 and (big_x, 0) in h_big and bad_shape is None,
                 'mixed=%s set_gen=%s big=%s bad=%s' % (h_mixed, h_set == h_gen, (big_x, 0) in h_big, bad_shape))


def test_a_slot_taken_on_a_full_map_is_met_as_its_new_thing(report, _c):
    """With every slot live (256), a thing evicting the least salient slot is met by later things in the same look
    by its new kind, place, variance, and id (not the evicted slot's), and is not decayed by `_missed`; C matches
    numpy bit for bit."""
    from machine.eyes import registry
    eye = np.eye(3)
    head = {'pos': np.array([0.0, 1.5, 0.0]), 'quat': np.array([1.0, 0.0, 0.0, 0.0])}
    base = [('chair', np.array([10.0 * (k % 16) + 20.0, 0.5, 10.0 * (k // 16) + 20.0]),
             np.array([0.2, 0.2, 0.2]), eye, 1000 + k, 1.0) for k in range(registry.SLOTS)]

    def filled(twin):
        slots = registry.laid(twin=twin)
        registry.seen(slots, base, head, 0.0, everywhere=True)
        r = slots['rows']
        r['salience'][:] = 5.0
        r['salience'][0], r['salience'][1], r['salience'][2] = -2.0, -1.5, -1.0
        r['var'][0] = 1.0
        r['vel'][0] = np.array([4.0, 0.0, 0.0])
        return slots

    got, twin = filled(False), filled(True)
    # 1) table evicts slot 0; 2) old chair at slot 0's old ahead must NOT match slot 0 (evicts slot 1);
    # 3) old id 1000 must NOT match slot 0 (evicts slot 2); 4) duplicate table near new slot 0 matches slot 0!
    old_ahead = np.array([24.0, 0.5, 20.0])
    new_at = np.array([-50.0, 0.5, -50.0])
    look = [
        ('table', new_at, np.array([0.5, 0.4, 0.5]), eye, 9001, 1.0),
        ('chair', old_ahead, np.array([0.5, 0.4, 0.5]), eye, 0, 1.0),
        ('chair', np.array([-80.0, 0.5, -80.0]), np.array([0.2, 0.2, 0.2]), eye, 1000, 1.0),
        ('table', new_at + np.array([0.01, 0.0, 0.0]), np.array([0.5, 0.4, 0.5]), eye, 0, 1.0),
    ]
    for slots in (got, twin):
        registry.seen(slots, look, head, 1.0, everywhere=True)
    apart, alike = _same(got, twin)
    r = got['rows']
    ok = (not apart and alike
          and got['kinds'][0] == 'table' and int(r['id'][0]) == 9001
          and abs(float(r['salience'][0]) - 2.0 * registry.HIT) < 1e-12
          and abs(float(r['centre'][0, 0]) - (new_at[0] + 0.005)) < 1e-9
          and got['kinds'][1] == 'chair' and abs(float(r['salience'][1]) - registry.HIT) < 1e-12
          and got['kinds'][2] == 'chair' and int(r['id'][2]) == 1000
          and abs(float(r['salience'][2]) - registry.HIT) < 1e-12)
    report.check('an evicted slot on a full map is met strictly as its new thing, bit for bit in C and numpy',
                 ok, 'apart=%s alike=%s kinds=%s sal=%s ids=%s'
                 % (apart, alike, got['kinds'][:3], r['salience'][:3].tolist(), r['id'][:3].tolist()))


def test_c11_shaped_ditch_and_slope_parity(report, _c):
    """C11 `wy_shaped` matches `shaped_twin` bit-for-bit, cross-slope camber outweighs longitudinal grade, and
    stereo ditches block `route.costs` and `cocoon.blocked`."""
    from machine.eyes import sight
    from machine.process import worker
    from machine.way import cocoon, obstacles, route, words
    from machine.world import physics
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    up_r = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    tilt_r = ((1.0, 0.0, 0.0), (0.0, math.cos(-0.1745), -math.sin(-0.1745)), (0.0, math.sin(-0.1745), math.cos(-0.1745)))
    at_g, shp = route.grid()
    mix = [('wall', (-1.0, 1.0, 0.5), (0.12, 1.0, 1.2), up_r, 1, 1.0, 0.0),
           ('wall', (1.0, 1.0, 0.5), (0.12, 1.0, 1.2), up_r, 2, 1.0, 0.0),
           ('chair', (0.0, 0.5, 1.2), (0.20, 0.4, 0.20), up_r, 3, 1.0, 0.0, (0.5, -0.3)),
           ('step', (0.2, 0.05, 0.2), (0.18, 0.05, 0.10), up_r, 4, 1.0, 0.0),
           ('slope', (0.0, 0.1, 2.0), (0.6, 0.05, 0.6), tilt_r, 5, 1.0, 0.0)]
    base = obstacles.costed(at_g, mix, 0.0, np.ones(len(at_g))).reshape(shp)
    dm = np.zeros(shp, dtype=bool)
    dm[5, 5] = True
    crd = ((0.1, 0.4, 0.85),)
    c_sh = obstacles.shaped(base, at_g, mix, 0.0, crd, dm)
    py_sh = obstacles.shaped_twin(base, at_g, mix, 0.0, crd, dm)
    report.check('C11 wy_shaped matches numpy shaped_twin bit-for-bit across thalweg, movers, steps, slopes, crowd, and ditches',
                 np.array_equal(c_sh.view(np.uint64), py_sh.view(np.uint64)) and bool(np.isinf(c_sh[5, 5])),
                 'max_ulp=%d' % int(np.max(np.abs(c_sh.view(np.int64) - py_sh.view(np.int64)))))
    c_slp = route.costs([('slope', (0.0, 0.1, 0.0), (1.2, 0.05, 1.2), tilt_r, 9, 1.0, 0.0)], 0.0)
    cells_s, pad_s = np.isinf(c_slp), route.padded(np.isinf(c_slp))
    lc_up, _ = route.line_cost(c_slp, cells_s, pad_s, (0.0, -0.5), (0.0, 0.5), True, True)
    lc_cam, _ = route.line_cost(c_slp, cells_s, pad_s, (-0.5, 0.0), (0.5, 0.0), True, True)
    s = worker.session()
    g = s['g']
    for _ in range(15):
        worker.stepped(s)
    kp = sight.Keep()
    kp.map.looks = 3
    qx, qz = float(g['inekf']['p'][0]), float(g['inekf']['p'][2])
    ci_h, cj_h = route.cell(qx, qz + 0.8)
    kp.low_n[ci_h, cj_h], kp.low_y[ci_h, cj_h] = 10, -1.2
    g_ditch: dict = dict(g, eyes=1, vision=None, keep=kp, things=[], asked=(1.0, 0.0, 0.0), heading=0.0,
                         est=dict(g['est'], vel=np.array([0.0, 0.0, 1.1])))
    dg = words.ditch_grid(g_ditch)
    c_dt = route.costs([], 0.0, ditch=dg)
    report.check('cross-slope camber outweighs longitudinal grade and stereo ditches block route.costs and cocoon',
                 lc_cam > lc_up + 0.02 and dg is not None and bool(np.isinf(c_dt[ci_h, cj_h])) and cocoon.blocked(g_ditch),
                 (round(lc_up, 4), round(lc_cam, 4), dg is not None))


ROSTER = (test_c11_vision_and_way_bit_exact_parity, test_c11_shaped_ditch_and_slope_parity,
          test_the_robots_map_looks_in_c_as_in_numpy,
          test_the_robots_lodge_looks_in_c_as_in_numpy, test_a_looks_rows_patched_as_laid_whole,
          test_a_slot_taken_on_a_full_map_is_met_as_its_new_thing,
          test_a_thing_told_anew_under_another_id_stays_one_slot)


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
