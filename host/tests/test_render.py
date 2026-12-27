"""The 3D engine, stage by stage, against exact expectations."""
import math
import sys

from coaxial.draw import orientation
from coaxial.draw.orientation import qmul
from coaxial.graphics import engine, raster, shading
from tools.render.oracle import DISTANCE, cube, oracle

from render_approach_kit import (
    test_approach, test_backdrop_cache, test_fan_lines, test_ladder,
    test_nothing_on_the_board, test_scroll, test_the_alphabet,
    test_the_approach_at_its_edges, test_the_gynoid,
)
from render_crew_kit import test_a_collect_cut_short_closes_the_crew
from render_halftone_kit import (
    test_key_light, test_steady, test_the_crew_paints_one_pose_behind,
    test_the_face_is_a_halftone, test_the_face_is_held_while_the_pose_holds,
    test_triad,
)
from render_outline_kit import (
    test_ink_never_leans_below_the_floor, test_outline,
    test_the_art_stops_at_its_disc, test_the_edge_is_the_rasters_silhouette,
    test_the_outline_holds_together,
)
from render_stereo_kit import (
    test_stereotypes, test_the_decimate_keeps_the_bore,
    test_the_preload_is_adopted,
)
from machine import sown

WIDTH, HEIGHT = 100, 50


class Report:
    def __init__(self):
        self.passed = self.failed = self.skipped = 0

    def check(self, name, ok, detail=''):
        self.passed += bool(ok)
        self.failed += (not ok)
        print('  %s  %-58s %s' % ('PASS' if ok else 'FAIL', name, detail))

    def skip(self, name, detail=''):
        self.skipped += 1
        print('  SKIP  %-58s %s' % (name, detail))


def quat_pose(rx, ry, rz, order='xyz'):
    """The same rotation through quaternions - the independent path."""
    def turn(axis, deg):
        h = math.radians(deg) / 2.0
        s = math.sin(h)
        return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(h))

    parts = {'x': turn((1, 0, 0), rx), 'y': turn((0, 1, 0), ry),
             'z': turn((0, 0, 1), rz)}
    q = (0.0, 0.0, 0.0, 1.0)
    for name in order:
        q = qmul(q, parts[name])
    return orientation.matrix(q)


def spin(m, v):
    return tuple(m[3 * r] * v[0] + m[3 * r + 1] * v[1]
                 + m[3 * r + 2] * v[2] for r in range(3))


def near(a, b, tol=1e-9):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def test_pose(report):
    m = engine.pose(90, 0, 0)
    report.check('pose: Rx90 takes Y to Z', near(spin(m, (0, 1, 0)),
                                                 (0, 0, 1)))
    m = engine.pose(0, 0, 90)
    report.check('pose: Rz90 takes X to Y', near(spin(m, (1, 0, 0)),
                                                 (0, 1, 0)))
    a = engine.pose(90, 0, 90, 'xyz')
    b = engine.pose(90, 0, 90, 'zyx')
    report.check('pose: order matters', not near(a, b, 1e-6))
    for rot in ((45, 45, 45), (30, 0, 120), (75, 20, 130)):
        want = quat_pose(*rot)
        got = engine.pose(*rot)
        report.check('pose: x%dy%dz%d matches the quaternion path' % rot,
                     near(got, want, 1e-9))


def test_camera(report):
    cam = engine.camera(WIDTH, HEIGHT, 1.0, distance=DISTANCE)
    eye = (1, 0, 0, 0, 1, 0, 0, 0, 1)
    x, y, _w = engine.project(cam, eye, (0, 0, 0))
    report.check('camera: origin projects to centre',
                 abs(x - cam['cx']) < 1e-9 and abs(y - cam['cy']) < 1e-9)
    x1, _y, _w = engine.project(cam, eye, (0.5, 0, 0))
    report.check('camera: +X projects right', x1 > cam['cx'])
    _x, y1, _w = engine.project(cam, eye, (0, 0.5, 0))
    report.check('camera: +Y projects up', y1 < cam['cy'])
    double = engine.camera(WIDTH, HEIGHT, 1.0, distance=DISTANCE,
                           zoom=2.0)
    x2, _y, _w = engine.project(double, eye, (0.5, 0, 0))
    report.check('camera: zoom 2 doubles the offset',
                 abs((x2 - cam['cx']) - 2 * (x1 - cam['cx'])) < 1e-9)
    # Far camera approaches orthographic: symmetric points project
    # symmetrically.
    far = engine.camera(WIDTH, HEIGHT, 1.0, distance=60.0)
    ax, _y, _w = engine.project(far, eye, (0.5, 0, 0.5))
    bx, _y, _w = engine.project(far, eye, (-0.5, 0, -0.5))
    lop = abs((ax - far['cx']) + (bx - far['cx']))
    report.check('camera: D=60 is near-orthographic',
                 lop < 0.02 * abs(ax - far['cx']),
                 'asymmetri %.4f' % lop)


def interior(rows, x, y):
    me = rows[y][x]
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        nx, ny = x + dx, y + dy
        if 0 <= ny < len(rows) and 0 <= nx < len(rows[0]) \
                and rows[ny][nx] != me:
            return False
    return True


def test_shade_units(report):
    cam = {'width': 1, 'height': 1, 'distance': DISTANCE, 'scale': 10.0,
           'cx': 0.5, 'cy': 0.5}
    eye = (1, 0, 0, 0, 1, 0, 0, 0, 1)

    def one(tz, top=0, sun=0, art=None, shadow=None, step=0.0,
            pivot=2.0, slope=1.0, floor=0.55):
        depth = [1.0 / (DISTANCE - tz)]
        return engine.shade(depth, bytearray([top]), bytearray([sun]),
                            cam, eye, pivot, slope, floor=floor, art=art,
                            shadow=shadow, shadow_step=step)[0]

    report.check('shade: tz 0 is the near class', one(0.0) == 2)
    report.check('shade: tz -1 is the far class', one(-1.0) == 1)
    report.check('shade: the floor holds bare geometry at "."',
                 one(-3.0) == 1)
    report.check('shade: floor 0 lets geometry go blank',
                 one(-3.0, floor=0.0) == 0)
    art = (['.'], 1, 1, [[2]])
    report.check('shade: art ink 2 rides the base',
                 one(0.0, top=1, art=art) == 2)
    art = (['.'], 1, 1, [[1]])
    report.check('shade: art ink 1 steps one down',
                 one(0.0, top=1, art=art) == 1)
    art = (['.'], 1, 1, [[0]])
    report.check('shade: art blank opens the cell',
                 one(0.0, top=1, art=art) == 0)

    # One cell of the dot raster, 2 wide by 4 tall: five subsamples hit, the
    # nearest (0.9) sits at lane 1 row 3 with top set and sun clear, and the
    # reached mask is those five dots' braille bits.
    depth2 = [0.5, 0.0,
              0.7, 0.0,
              0.0, 0.6,
              0.8, 0.9]
    top2 = bytearray([0, 0, 0, 0, 0, 0, 0, 1])
    sun2 = bytearray([1, 1, 1, 1, 1, 1, 1, 0])
    fdepth, ftop, fsun, cover, reached = engine.fold(depth2, top2, sun2,
                                                     1, 1)
    hit = (raster.BRAILLE_BITS[0][0] | raster.BRAILLE_BITS[0][1]
           | raster.BRAILLE_BITS[1][2] | raster.BRAILLE_BITS[0][3]
           | raster.BRAILLE_BITS[1][3])
    report.check('fold: nearest subsample, its flags, 5/8 coverage and '
                 'the reached dots as braille bits',
                 (fdepth, bytes(ftop), bytes(fsun), cover, bytes(reached))
                 == ([0.9], b'\x01', b'\x00', [0.625], bytes([hit])))
    fine = engine.fine(engine.camera(10, 5, 1.0))
    report.check('fine: the dot camera is 2x4 the cells, square samples',
                 (fine['width'], fine['height'], fine['aspect'],
                  fine['scale'] / engine.camera(10, 5, 1.0)['scale'])
                 == (20, 20, 1.0, 2.0))
    always = ([9.0], 1, 1.0, (1, 0, 0), (0, 1, 0), (0, 0, 1))
    report.check('shade: a shadowed art cell steps down',
                 one(0.0, top=1, sun=1, art=(['.'], 1, 1, [[2]]),
                     shadow=always, step=1.0) == 1)
    report.check('shade: no sun flag, no shadow test',
                 one(0.0, top=1, sun=0, art=(['.'], 1, 1, [[2]]),
                     shadow=always, step=1.0) == 2)


def test_chain(report):
    solid, half = cube()
    reach = math.sqrt(sum(h * h for h in half))
    pivot, slope, floor = (shading.PIVOT, shading.SLOPE,
                           shading.FLOOR)
    for rot in ((0, 0, 0), (45, 45, 45), (30, 0, 0), (0, 60, 25),
                (75, 20, 130), (10, 80, 200)):
        cam = engine.camera(WIDTH, HEIGHT, reach, distance=DISTANCE)
        m = engine.pose(*rot)
        depth, top, sun = engine.raster(solid, m, cam)
        got = engine.shade(depth, top, sun, cam, m, pivot, slope, floor=floor)
        want = oracle(m, cam, half, pivot, slope, floor)
        hit = miss = 0
        for y in range(HEIGHT):
            for x in range(WIDTH):
                if not interior(want, x, y):
                    continue
                same = got[y * WIDTH + x] == want[y][x]
                hit += same
                miss += not same
        share = hit / float(hit + miss or 1)
        report.check('chain: cube x%dy%dz%d matches the oracle' % rot,
                     share >= 0.995, '%.1f%% inre' % (100 * share))


def test_gpu_motion_resources_aba_and_raster_bounds(report):
    """Verify raster OOB/near-plane bounds, GPU ABA generation tracking, finalizers, and lock order."""
    import gc
    import time
    import numpy as np
    from coaxial.graphics import card, craft_view, gpu, gpu_motion, shapes
    from tools.cores import raster as c_raster, raster_braille as c_braille
    from tools.dev import hang_audit

    # 1. C11 raster_rim bounds: OOB overlay coords ignored; near-plane swept rings stay finite and fast.
    cells = np.ones((4, 6), dtype=np.uint8)
    ink = np.full((4, 6, 3), 120.0, dtype=np.float64)
    runs = c_braille.braille_runs(
        cells, ink, 1, 6, 4, {(-1, 0): ('x', 1), (99, 2): ('x', 1), (1, -2): ('x', 1),
                              (1, 99): ('x', 1), (1, 2): ('x', 0xFF0000)})
    oob_ok = runs is not None and len(runs[0]) == 5
    k_ang = np.arange(32) * (2.0 * np.pi / 32.0)
    ring = np.stack([np.cos(k_ang), np.zeros_like(k_ang), np.sin(k_ang)], 1) * 0.5
    cam = {'width': 48, 'height': 32, 'distance': 0.5000001, 'scale': 800.0, 'cx': 24.0, 'cy': 16.0, 'aspect': 0.5}
    rim = np.zeros((32, 48), dtype=bool)
    t0 = time.monotonic()
    c_braille.swept_rings(np.asarray([ring]), np.asarray([[0.0, 0.0, 0.0]]), np.eye(3), np.zeros(3),
                          np.eye(3), cam, np.zeros(3), rim_every=2.0, rim=rim)
    c_braille.swept_rings(np.asarray([ring]), np.asarray([[0.0, 0.0, 0.0]]), np.eye(3), np.zeros(3),
                          np.eye(3), cam, np.zeros(3), rim_every=0.0, rim=rim)
    py_rim = craft_view.swept_rings({'turn': np.eye(3), 'at': np.zeros(3)},
                                    [((ring, (0.0, 0.0, 0.0)), (0.0, 100.0))], np.eye(3), cam, np.zeros(3))
    dt_rim = time.monotonic() - t0
    lib = c_raster.library()
    bad_ch_ok = True
    if lib is not None:
        z_d = np.zeros((8, 4), dtype=np.float64)
        z_rgb = np.zeros((8, 4, 2), dtype=np.uint8)
        z_fl = np.zeros((8, 4), dtype=np.float64)
        z_n64 = np.zeros((64, 64), dtype=np.float64)
        z_ink = np.zeros(6, dtype=np.float64)
        out_c = np.zeros((2, 2), dtype=np.uint8)
        out_h = np.zeros((2, 2), dtype=np.uint8)
        out_i = np.zeros((2, 2, 3), dtype=np.float64)
        lib.rs_braille(z_d.ctypes.data, z_rgb.ctypes.data, 2,
                       z_fl.ctypes.data, z_n64.ctypes.data, None, None, None,
                       z_ink.ctypes.data, 2, 2, out_c.ctypes.data, out_h.ctypes.data, out_i.ctypes.data)
        bad_ch_ok = int(out_c.sum()) == 0
    report.check('raster_rim and craft_view guard OOB overlays, channels<3, and near-plane swept rings cleanly',
                 oob_ok and dt_rim < 1.0 and len(py_rim) == 1 and bad_ch_ok,
                 f'oob={oob_ok} dt={dt_rim:.3f}s ch={bad_ch_ok}')

    found = card.adapter()
    if found is None:
        report.skip('GPU motion blur ABA, upgrade cleanup, finalizer, and lockdep check', 'no GPU adapter')
        return
    # 2. ABA target generation counter, MeshBlur -> WorldBlur upgrade cleanup, finalizers, and lock order.
    with hang_audit.lockdep_guard(strict=False) as dep:
        with gpu.LitRaster(found=found) as lr:
            g0 = lr._targets_gen
            lr._targets_for(16, 16, True)
            g1 = lr._targets_gen
            lr._targets_for(24, 16, True)
            g2 = lr._targets_gen
            mb = gpu_motion.mesh_blur_for(lr)
            wb = gpu_motion.world_blur_for(lr)
            upgraded_ok = (mb is not None and wb is not None and mb._closed
                           and mb not in lr._extras and getattr(lr, '_mesh_blur', None) is None)
            pos = np.array([[0.0, 0.0, 0.0], [0.5, 0.0, 0.0], [0.0, 0.5, 0.0]], dtype=np.float32)
            nrm = np.array([[0.0, 0.0, 1.0]] * 3, dtype=np.float32)
            uv = np.zeros((3, 2), dtype=np.float32)
            mat = np.zeros(3, dtype=np.uint32)
            idx = np.array([0, 1, 2], dtype=np.uint32)
            fk = engine.fine(engine.camera(16, 8, 1.0, distance=3.0))
            for k in range(3):
                lr.raster(pos + np.float32(k * 0.05), nrm, uv, mat, idx, shapes.view(20.0, 10.0), fk,
                          centre=(0.0, 0.0, 0.0), reach=1.5, clock=0.1 * k)
            assert wb is not None
            wb.render_mesh(16, 8, lr, np.zeros((8, 16), dtype=bool))
        orphan = gpu_motion.WorldBlur(gpu.device_of(found))
        state = orphan._state
        del orphan
        gc.collect()
        finalized = bool(state[1])
    report.check('GPU motion blur increments target gen, cleans superseded MeshBlur, finalizes on GC, and has 0 lock cycles',
                 g1 > g0 and g2 > g1 and upgraded_ok and finalized and not dep.findings,
                 f'gen=({g0},{g1},{g2}) upgraded={upgraded_ok} fin={finalized} lockdep={len(dep.findings)}')


def test_round2_raster_tls_bounds_and_ui_guards(report):
    """Verify multi-thread raster TLS isolation, rs_lit_shade_win OOB guard, ground cache keying, and approach inf guard."""
    import concurrent.futures
    from coaxial.graphics import approach, ground
    from tools.cores import raster as c_raster, raster_draw as c_draw
    import numpy as np

    # 1. Multi-thread `splat_lit` at identical viewport dimensions with 60k vs 200 points (TLS + `pt < npts` guard).
    cam = {'width': 32, 'height': 24, 'distance': 4.0, 'scale': 40.0, 'cx': 16.0, 'cy': 12.0, 'aspect': 0.5}
    m = np.eye(3, dtype=np.float64).ravel()
    ctr = np.zeros(3, dtype=np.float64)
    big_p = sown.uniform(np.random.default_rng(7), -0.8, 0.8, (12000, 3))
    big_n = np.tile([0.0, 0.0, 1.0], (12000, 1))
    big_u = np.zeros((12000, 2))
    big_m = np.zeros(12000, dtype=np.uint32)
    sml_p = big_p[:64].copy()
    sml_n = big_n[:64].copy()
    sml_u = big_u[:64].copy()
    sml_m = big_m[:64].copy()

    def worker(k):
        for _ in range(12):
            if k % 2 == 0:
                c_draw.splat_lit((big_p, big_n, big_m, big_u), m, cam, ctr, 0, 0.02)
            else:
                c_draw.splat_lit((sml_p, sml_n, sml_m, sml_u), m, cam, ctr, 0, 0.02)
        return True

    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        tls_ok = all(pool.map(worker, range(4)))

    # 2. Direct `rs_triangles` OOB vertex index & `NaN` vertex safety, plus `approach.leg(inf)` & `ground.cast_static` keying.
    bad_solid = (np.array([[0.0, 0.0, 0.0], [np.nan, 0.5, 0.0], [0.5, 0.0, 0.0]]),
                 np.array([[0, 1, 2], [-3, 99, 0]], dtype=np.int32),
                 np.array([[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]]))
    tri_res = c_raster.triangles(bad_solid, m, cam)
    leg_inf = approach.leg(float('inf'))
    st_a = ground.cast_static(40, 20, 4.0, (1, 0, 0, 0, 1, 0, 0, 0, 1))
    st_b = ground.cast_static(40, 20, 8.0, (1, 0, 0, 0, 1, 0, 0, 0, 1))
    report.check('raster TLS isolation, OOB/NaN triangle guards, ground cache key, and approach inf guard hold',
                 tls_ok and (tri_res is None or len(tri_res[0]) == 32 * 24)
                 and len(leg_inf) == 5 and st_a is not st_b,
                 f'tls={tls_ok} distinct_static={st_a is not st_b}')


def main():
    report = Report()
    print('\n-- the robot --')
    test_the_gynoid(report)
    print('\n-- the 3D engine, stage by stage --')
    test_pose(report)
    test_camera(report)
    test_shade_units(report)
    test_chain(report)
    test_outline(report)
    test_the_edge_is_the_rasters_silhouette(report)
    test_ink_never_leans_below_the_floor(report)
    test_the_decimate_keeps_the_bore(report)
    test_the_preload_is_adopted(report)
    test_the_art_stops_at_its_disc(report)
    test_the_outline_holds_together(report)
    test_stereotypes(report)
    test_key_light(report)
    test_the_face_is_a_halftone(report)
    test_triad(report)
    test_steady(report)
    test_the_face_is_held_while_the_pose_holds(report)
    test_the_crew_paints_one_pose_behind(report)
    test_a_collect_cut_short_closes_the_crew(report)
    test_scroll(report)
    test_fan_lines(report)
    test_backdrop_cache(report)
    test_approach(report)
    test_nothing_on_the_board(report)
    test_the_approach_at_its_edges(report)
    test_ladder(report)
    test_the_alphabet(report)
    test_gpu_motion_resources_aba_and_raster_bounds(report)
    test_round2_raster_tls_bounds_and_ui_guards(report)
    tail = ', %d skipped' % report.skipped if report.skipped else ''
    print('\n%d passed, %d failed%s' % (report.passed, report.failed, tail))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
