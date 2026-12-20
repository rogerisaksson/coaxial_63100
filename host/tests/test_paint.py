"""The face painted at once (coaxial.graphics.paint, strokes). Cell for cell, glyph and tone, what
the reference passes (`wireframe.paint_face`) paint one cell at a time; the shadow it casts, the meshes under it, the easel it is drawn on and kept for its page."""
import math
import sys

from coaxial.draw import orientation
from coaxial.graphics import engine, paint, wireframe
from structure_kit import Report
from tools.dev.focus import chosen


def _reference(cells, cam, m, colour, persist, foreign):
    """`wireframe.paint_face` on a blank grid, as the layer `paint.painted` hands over."""
    width, height = cam['width'], cam['height']
    grid = [[' '] * width for _ in range(height)]
    tone = [[None] * width for _ in range(height)]
    wireframe.paint_face(grid, tone, cells, cam, m, colour, persist, foreign=foreign)
    return [(r, c, grid[r][c], tone[r][c]) for r in range(height) for c in range(width)
            if grid[r][c] != ' ']


def _listed(layer, width):
    """`paint.painted`'s arrays as the reference's layer: (row, col, glyph, (r, g, b) or None)."""
    at, codes, inks = layer
    return [(a // width, a % width, chr(c), None if v < 0 else (v >> 16, (v >> 8) & 0xFF, v & 0xFF))
            for a, c, v in zip(at.tolist(), codes.tolist(), inks.tolist())]


def _turned(axis, degrees):
    """The quaternion (i, j, k, real) of `degrees` about `axis`."""
    n = math.sqrt(sum(a * a for a in axis))
    s = math.sin(math.radians(degrees) / 2.0)
    return tuple(a / n * s for a in axis) + (math.cos(math.radians(degrees) / 2.0),)


#: A tumble about a tilted axis, a frame's exposure following the last, then face down, edge
#: on and level.
POSES = tuple(_turned((0.3, 0.8, 0.52), d) for d in range(0, 360, 45)) + (
    _turned((1.0, 0.0, 0.0), 180.0), _turned((0.0, 1.0, 0.0), 89.0), (0.0, 0.0, 0.0, 1.0))


def _camera(width, height, zoom):
    """The solid a frame this size earns and the render's camera on it."""
    _edges, solid = wireframe.model(zoom, wireframe.earned(width, height, zoom))
    pts = solid[0]
    reach = max(math.sqrt(pts[3 * i] ** 2 + pts[3 * i + 1] ** 2 + pts[3 * i + 2] ** 2)
                for i in range(len(pts) // 3))
    return solid, engine.camera(width, height, reach, distance=3.2, zoom=zoom,
                                tip=wireframe.CAMERA_TIP, lift=orientation.LIFT)


def test_the_face_is_painted_at_once(report):
    """Over a turning board at two sizes, colour and mono, and the board as a foreign solid's
    face alone: the layer and the exposure it leaves equal the reference's."""
    for width, height, zoom in ((60, 20, 1.0), (72, 26, 1.3)):
        solid, cam = _camera(width, height, zoom)
        frames = []
        for q in POSES:
            m = engine.multiply(cam['view'], orientation.matrix(q))
            frames.append((m, wireframe.cell_stages(solid, m, cam, None, True, False)))
        for colour, foreign in ((True, False), (False, False), (True, True)):
            held_ref, held = {}, {}
            differ = []
            for k, (m, cells) in enumerate(frames):
                a = _reference(cells, cam, m, colour, held_ref, foreign)
                b = _listed(paint.painted(cells, cam, m, colour, held, foreign), width)
                if a != b or held_ref.get('exposure') != held.get('exposure'):
                    differ.append('pose %d: %d cells against %d' % (k, len(b), len(a)))
            report.check('the face painted at once is the reference\'s, %dx%d%s%s'
                         % (width, height, '' if colour else ' mono',
                            ' foreign' if foreign else ''), not differ, '; '.join(differ[:3]))


def _cast(solid, m, light, size, extent):
    """The shadow map triangle by triangle, as `shading.shadowmap` rastered it before
    `shadow.cast`: the reference."""
    m0, m1, m2, m3, m4, m5, m6, m7, m8 = m
    lx, ly, lz = light
    rn = math.sqrt(lz * lz + lx * lx)
    right = (lz / rn, 0.0, -lx / rn)
    up = (ly * right[2] - lz * right[1],
          lz * right[0] - lx * right[2],
          lx * right[1] - ly * right[0])
    pos, idx, _nrm = solid
    n = len(pos) // 3
    la, lb, lc = [0.0] * n, [0.0] * n, [0.0] * n
    half = (size - 1) / 2.0
    for i in range(n):
        x, y, z = pos[3 * i], pos[3 * i + 1], pos[3 * i + 2]
        tx = m0 * x + m1 * y + m2 * z
        ty = m3 * x + m4 * y + m5 * z
        tz = m6 * x + m7 * y + m8 * z
        la[i] = ((tx * right[0] + ty * right[1] + tz * right[2])
                 / extent + 1.0) * half
        lb[i] = ((tx * up[0] + ty * up[1] + tz * up[2])
                 / extent + 1.0) * half
        lc[i] = tx * lx + ty * ly + tz * lz

    sbuf = [-9.0] * (size * size)
    for t in range(len(idx) // 3):
        a, b, c = idx[3 * t], idx[3 * t + 1], idx[3 * t + 2]
        x0, y0, x1, y1, x2, y2 = la[a], lb[a], la[b], lb[b], la[c], lb[c]
        area = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0)
        if area == 0.0:
            continue
        da, db, dc = lc[a], lc[b], lc[c]
        if area < 0.0:
            x1, y1, x2, y2 = x2, y2, x1, y1
            db, dc = dc, db
            area = -area
        lo_x = max(0, int(min(x0, x1, x2)))
        hi_x = min(size - 1, int(max(x0, x1, x2)) + 1)
        lo_y = max(0, int(min(y0, y1, y2)))
        hi_y = min(size - 1, int(max(y0, y1, y2)) + 1)
        inv = 1.0 / area
        # The row terms hoisted as in engine.raster: the same floats, less work
        # per pixel.
        e0x, e0y = x2 - x1, y2 - y1
        e1x, e1y = x0 - x2, y0 - y2
        for py in range(lo_y, hi_y + 1):
            row = py * size
            r0 = e0x * (py - y1)
            r1 = e1x * (py - y2)
            for px in range(lo_x, hi_x + 1):
                w0 = (r0 - e0y * (px - x1)) * inv
                if w0 < 0.0:
                    continue
                w1 = (r1 - e1y * (px - x2)) * inv
                if w1 < 0.0:
                    continue
                w2 = 1.0 - w0 - w1
                if w2 < 0.0:
                    continue
                here = w0 * da + w1 * db + w2 * dc
                at = row + px
                if here > sbuf[at]:
                    sbuf[at] = here
    return sbuf


def test_the_shadow_is_cast_at_once(report):
    """`shadow.cast`, texel for texel, is the triangle-by-triangle raster: the casters at a
    tumble's poses and face down."""
    from coaxial.graphics import shading, shadow, solids
    casters = solids.casters()
    differ = []
    for k, q in enumerate(POSES):
        m = orientation.matrix(q)
        once = shadow.cast(casters, m, shading.LIGHT, 56, 1.3)[0].tolist()
        if once != _cast(casters, m, shading.LIGHT, 56, 1.3):
            differ.append(k)
    report.check('the shadow map cast at once is the reference\'s at %d poses' % len(POSES),
                 not differ, 'poses %s differ' % differ)


def test_the_crew_decimates_as_this_process_does(report):
    """A level of detail the crew's processes decimate - the preload missing or stale - is the
    one `solids.decimated` makes here, the bore kept: without it the bench saw two holes."""
    from coaxial.graphics import crew, solids
    grid = solids.LODS[0][1]
    _grid, crewed = crew.decimate_job((orientation.MODEL, grid, solids.bore_keep))
    report.check("the crew's decimate at grid %d is this process's" % grid,
                 crewed == solids.decimated(orientation.MODEL, grid), 'differs')


def _cold_warm(said):
    """`easel.warm` with no preload and none written, its fault or 'up' said."""
    from coaxial.graphics import preload
    preload.load = lambda *_args, **_kwargs: None
    preload.refusal = lambda *_args, **_kwargs: 'skipped: a test'
    try:
        from coaxial.draw import easel
        easel.warm()
        said.put('up')
    except Exception as exc:              # the fault is the finding
        said.put('%s: %s' % (type(exc).__name__, exc))


def test_the_easel_warms_from_a_cold_preload(report):
    """The drawing's process is a daemon and has no children: with no preload `easel.warm`
    decimates every level in it, one after another - a pool there stopped the bench's attitude
    page at its start."""
    import multiprocessing
    import queue
    context = multiprocessing.get_context('spawn')
    said = context.Queue()
    process = context.Process(target=_cold_warm, args=(said,), daemon=True)
    process.start()
    try:
        got = said.get(timeout=240.0)
    except queue.Empty:
        got = 'nothing in 240 s'
    process.join(5.0)
    report.check('the easel warms in a daemon process from a cold preload', got == 'up', got)


def test_a_drawing_is_kept_for_its_page(report):
    """The terminal starts a page's drawing as it opens (`ahead.keep`, one a drawing) and the page
    takes that one (`ahead.take`); a take with none kept starts one; the terminal's way out closes
    what is kept (`ahead.let_go`). On json.dumps: the mechanism, not the board's drawing."""
    from terminal.ui import ahead
    ahead.keep('json', 'dumps')
    first = ahead.KEPT.get(('json', 'dumps'))
    ahead.keep('json', 'dumps')
    again = ahead.KEPT.get(('json', 'dumps'))
    taken = ahead.take('json', 'dumps')
    said = taken.drawn([1, 2])
    fresh = ahead.take('json', 'dumps')
    ahead.keep('json', 'loads')
    kept = ahead.KEPT.get(('json', 'loads'))
    ahead.let_go()
    taken.close()
    fresh.close()
    report.check('a drawing kept for its page is the one it takes, and draws',
                 first is again is taken and fresh is not taken and said == '[1, 2]'
                 and not ahead.KEPT and kept is not None and not kept.alive(),
                 '%r, kept %d' % (said, len(ahead.KEPT)))


def test_a_named_page_s_drawing_starts_first(report):
    """`python -m terminal imu` starts the page's drawing (its AHEAD) before the loader's own
    imports; a page with none, a name no page has and a smoke run start nothing."""
    import importlib
    from terminal.ui import ahead
    entry = importlib.import_module('terminal.__main__')
    asked, real = [], ahead.keep
    ahead.keep = lambda *drawing: asked.append(drawing)
    try:
        for argv in (['imu', '--port', 'COM3'], ['desk'], ['COM3'], ['imu', '--frames', '2'], []):
            entry._drawing_first(argv)
    finally:
        ahead.keep = real
    report.check('a named page\'s drawing starts first, and nothing else does',
                 asked == [('coaxial.draw.easel', 'render')], str(asked))


def test_board_c_kernels_match_python(report):
    """`raster_board` C11 folded raster, shading, ground, and `ansi.run_row` match Python/NumPy."""
    import numpy as np
    from coaxial.graphics import ground
    from machine.rig import ansi
    from tools.cores import raster_board
    report.check('raster_board C11 library is built and loaded', raster_board.library() is not None)
    solid, cam = _camera(60, 20, 1.0)
    planes = wireframe.slab_planes(solid)
    face = wireframe.face_art()
    fold_ok = True
    for q in POSES[:4]:
        m = engine.multiply(cam['view'], orientation.matrix(q))
        smap = wireframe.shadowmap(m)
        c_fold = raster_board.raster_folded(solid, m, engine.fine(cam), 60, 20,
                                            wireframe.LIGHT, wireframe.SUN_MIN)
        assert c_fold is not None
        p_buf, p_top, p_sun, p_cov, p_reach = wireframe.raster(solid, m, cam, None)
        c_sh = raster_board.shade_arrays(c_fold[0], c_fold[1], c_fold[2], cam, m,
                                         wireframe.PIVOT, wireframe.SLOPE, floor_v=wireframe.FLOOR,
                                         art=face, shadow=smap, shadow_step=wireframe.SHADOW_DIM, bias=wireframe.BIAS,
                                         planes=planes, tone_depth=engine.TONE_DEPTH)
        assert c_sh is not None
        lv, br, sd = [0.0] * 1200, [0.0] * 1200, [0.0] * 1200
        p_cls = engine.shade(p_buf, p_top, p_sun, cam, m, wireframe.PIVOT, wireframe.SLOPE,
                             floor=wireframe.FLOOR, art=face, shadow=smap,
                             shadow_step=wireframe.SHADOW_DIM, bias=wireframe.BIAS,
                             levels=lv, bare=br, seed=sd, planes=planes)
        fold_ok = fold_ok and (
            np.array_equal(c_fold[0].view(np.uint64), np.asarray(p_buf, np.float64).view(np.uint64))
            and bytes(c_fold[1]) == bytes(p_top) and bytes(c_fold[2]) == bytes(p_sun)
            and np.array_equal(c_fold[3].view(np.uint64), np.asarray(p_cov, np.float64).view(np.uint64))
            and bytes(c_fold[4]) == bytes(p_reach) and bytes(c_sh[0]) == bytes(p_cls)
            and np.array_equal(c_sh[1].view(np.uint64), np.asarray(lv, np.float64).view(np.uint64))
            and np.array_equal(c_sh[2].view(np.uint64), np.asarray(br, np.float64).view(np.uint64))
            and np.array_equal(c_sh[3].view(np.uint64), np.asarray(sd, np.float64).view(np.uint64)))
    report.check('raster_folded and shade_arrays match Python 0-ULP across 4 poses', fold_ok)

    static = ground.cast_static(80, 28, 3.2, cam['view'])
    near_d = static['near_depth']
    reach = max(1e-9, static['far_depth'] - near_d)
    def roll(fx, fy):
        return fx * 0.96 - fy * 0.28 + 3.1, fx * 0.28 + fy * 0.96 - 1.4
    gnd_ok = True
    for step in (0, 7, 19):
        runs = ground.runs(static, 80, 28, step)
        for rl in (None, roll):
            c_g = raster_board.ground_runs_shaded(runs, None, 16, 80, 28, near_d, reach, roll=rl)
            laid = ground.runs_laid(runs, 80, 28, rl)
            assert laid is not None
            greys = ground.shaded(laid, static)
            gnd_ok = gnd_ok and c_g is not None and (
                c_g[0].tolist(), c_g[1].tolist(), c_g[2].tolist()
            ) == (laid[0].tolist(), laid[1].tolist(), greys.tolist())
    wide_runs = [('fan0', [(-200.0, 14.0, 5.0), (300.0, 14.0, 5.0)], 1.0),
                 ('fan1', [(40.0, -200.0, 4.0), (40.0, 300.0, 8.0)], 1.0)]
    wide_c = raster_board.ground_runs_shaded(wide_runs, None, 16, 80, 28, near_d, reach, roll=None)
    wide_p = ground.runs_laid(wide_runs, 80, 28, None)
    assert wide_p is not None
    wide_g = ground.shaded(wide_p, static)
    gnd_ok = gnd_ok and wide_c is not None and len(wide_c[0]) > 0 and (
        wide_c[0].tolist(), wide_c[1].tolist(), wide_c[2].tolist()
    ) == (wide_p[0].tolist(), wide_p[1].tolist(), wide_g.tolist())
    report.check('ground_runs_shaded matches _laid + _shaded unrolled, rolled, and wide off-screen', gnd_ok)

    chars = [' ', 'a', 'b', 'c', 'd', ' ']
    tones = [None, (12, 180, 220), (12, 180, 220), 214, None, 44]
    report.check('ansi.run_row matches ansi.run exactly',
                 ansi.run_row(chars, tones) == ansi.run(zip(chars, tones)))


ROSTER = (test_the_face_is_painted_at_once, test_the_shadow_is_cast_at_once,
          test_the_crew_decimates_as_this_process_does, test_the_easel_warms_from_a_cold_preload,
          test_a_drawing_is_kept_for_its_page, test_a_named_page_s_drawing_starts_first,
          test_board_c_kernels_match_python)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
