"""The terminal's beat and frames: atomic TTY pacing, 50->30 Hz blends, CRT shear, warm course entry.

Regression tests for atomic TTY beat pacing, 50->30 Hz blend/wrap continuity, CRT shear guards,
and zero-spike obstacle-course entry across all four aircraft."""
import sys

from tools.dev.focus import chosen
from sleepers_kit import BEAT_MS, Sleeper
from views_kit import Report


def test_atomic_tty_beat_and_diff_encoding(report):
    """`tty_out.encode_rows` strips redundant SGR resets, row-diffs static rows cleanly, and `run_view`
    delivers each `_Tube` frame in a single atomic write pinned tightly to `beat.drawn_at()`."""
    import io
    import re
    import statistics
    import time
    from rich.color import Color
    from rich.console import Console
    from rich.segment import Segment
    from rich.style import Style
    from rich.text import Text
    from terminal.ui import beat, screen, stage, tty_out

    con = Console(file=io.StringIO(), force_terminal=True, width=40, height=6,
                  color_system='truecolor', theme=stage.THEME, highlight=False, legacy_windows=False)
    s1 = Style(color=Color.from_rgb(80, 190, 210))
    s2 = Style(color=Color.from_rgb(240, 175, 50))
    s3 = Style(color=Color.from_rgb(20, 20, 20), bgcolor=Color.from_rgb(210, 60, 50), bold=True)
    row_a = [Segment('\u28ff' * 8, s1), Segment('\u283f' * 8, s2), Segment('  ALM ', s3), Segment(' ' * 18, None)]
    row_b = [Segment('STATIC ROW'.ljust(40), s1)]
    rows = [row_a, row_b, row_b, row_b, row_b, row_b]
    full, r_strs = tty_out.encode_rows(con, rows, prev_rows=None, diff=False)
    rich_full = '\x1b[H' + '\n'.join(con._render_buffer(r) for r in rows)
    strip_sgr = lambda txt: re.sub(r'\x1b\[[0-9;?]*[A-Za-z]', '', txt)
    same_cells = strip_sgr(full) == strip_sgr(rich_full)
    fewer_resets = full.count('\x1b[0m') < rich_full.count('\x1b[0m')
    idle_diff, _ = tty_out.encode_rows(con, rows, prev_rows=r_strs, diff=True)
    rows2 = list(rows)
    rows2[3] = [Segment('CHANGED'.ljust(40), s2)]
    part_diff, _ = tty_out.encode_rows(con, rows2, prev_rows=r_strs, diff=True)
    diff_ok = (idle_diff == '' and part_diff.startswith('\x1b[4;1H') and len(part_diff) < len(full) // 2)

    writes, slots = [], []

    class _Sink(io.StringIO):
        def write(self, s):
            if len(s) > 200:
                writes.append((time.perf_counter(), len(s)))
            return len(s)

        def isatty(self):
            return True

    con2 = Console(file=_Sink(), force_terminal=True, width=100, height=24,
                   color_system='truecolor', theme=stage.THEME, highlight=False, legacy_windows=False)

    def _draw():
        slots.append(beat.drawn_at())
        return Text('beat %.5f' % slots[-1])

    period = 1.0 / 30.0
    with Sleeper(period, 20 * period) as sleeper:
        screen.run_view(con2, False, period, 20, _draw, scroll_keys=False)
        host_ms = sleeper.spread(max(2, len(writes) - 6))
    errs_ms = [abs(writes[i][0] - slots[i]) * 1e3 for i in range(5, min(len(writes), len(slots)))]
    dts_ms = [(writes[i][0] - writes[i - 1][0]) * 1e3 for i in range(6, len(writes))]
    spread_ms, bound_ms = statistics.stdev(dts_ms), (BEAT_MS ** 2 + host_ms ** 2) ** 0.5
    name = 'atomic ANSI encoder skips redundant resets, row-diffs static lines, and pins frame beat'
    said = 'beat spread %.3f ms, a bare sleeper beside %.3f, bound %.3f' % (spread_ms, host_ms, bound_ms)
    encoded = same_cells and fewer_resets and diff_ok
    if encoded and host_ms >= BEAT_MS:
        report.skip(name, 'the host spreads a bare sleeper past the bound %.1f ms: %s' % (BEAT_MS, said))
        return
    beat_ok = (len(writes) == len(slots) == 20
               and statistics.median(errs_ms) < 0.8 and spread_ms < bound_ms
               and beat.LEAD_MARGIN_S >= 0.004)
    report.check(name, encoded and beat_ok,
                 (same_cells, fewer_resets, diff_ok, len(writes), round(statistics.median(errs_ms), 3), said))


def test_blend_continuity_and_crt_shear_guards(report):
    """50->30 Hz blending covers heading, gimbal aim, controls, antipodal quaternions, and geared
    ornithopter rotor phase; normal flight WEP/54 V never triggers horizontal Braille row shear;
    world motion blur ramps continuously without hard pops."""
    import math
    import random
    import numpy as np
    from rich.color import Color
    from rich.segment import Segment
    from rich.style import Style
    from coaxial.graphics import engine, gpu_motion_state, shapes
    from machine.aircraft import ornithopter
    from terminal.ui import chrome, crt_coil, crt_fx, crt_jolt, phosphor
    from terminal.views import playback, viewpoint
    from terminal.views.quad import blended
    from tools.cores import raster_retro as c_retro, stand

    eye3 = np.eye(3)
    z3 = np.zeros(3)
    mk = lambda t, ang, pan, ctrl, amp, r_ang: {
        't': t, 'epoch': 0, 'lined': True,
        'heading': (math.cos(ang), math.sin(ang)),
        'aim': (pan, -0.1 + 0.2 * t, 0.05 * t),
        'frame': {'h': 2.0, 'v': 0.0, 'a': 0.0, 'at': z3, 'vel': z3, 'spin': z3, 'acc': z3,
                  'turn': eye3, 'controls': ctrl},
        'rotors': [{'w': 360.0, 'angle': r_ang, 'amps': amp}],
    }
    sa = mk(0.0, 3.04, 3.05, (0.0, 0.0, 0.0, 0.0), 20.0, 6.20)
    sb = mk(0.02, -3.04, -3.05, (1.0, -0.5, 0.5, 0.2), 40.0, (6.20 + 360.0 * 0.02) % stand.ANGLE_WRAP)
    mid = blended.blend(sa, sb, 0.5)
    h_ang = math.atan2(mid['heading'][1], mid['heading'][0])
    aim_pan = mid['aim'][0]
    wrap_ok = (abs(abs(h_ang) - math.pi) < 0.05 and abs(abs(aim_pan) - math.pi) < 0.05
               and abs(mid['frame']['controls'][0] - 0.5) < 1e-9
               and abs(mid['rotors'][0]['amps'] - 30.0) < 1e-9
               and abs((mid['rotors'][0]['angle'] / ornithopter.GEAR_RATIO)
                       - ((6.20 + 360.0 * 0.01) / ornithopter.GEAR_RATIO)) < 1e-6)

    ha = {'where': (0.0, 0.9, 0.0), 'turn': (1.0, 0.0, 0.0, 0.0), 'angles': {'spine': 0.0},
          'velocity': (0.0, 0.5), 'speed': 0.5, 'heading': 3.05}
    hb = {'where': (0.0, 0.9, 0.1), 'turn': (-1.0, 0.0, 0.0, 0.0), 'angles': {'spine': 10.0},
          'velocity': (0.0, 0.5), 'speed': 0.5, 'heading': -3.05}
    hmid = playback.blended(ha, hb, 0.5)
    st_v = {**viewpoint.HOME, 'orbit': False}
    viewpoint.chased(st_v, 0.5, True, 100.0, dt=0.0)
    viewpoint.chased(st_v, 0.5, True, 100.001, dt=viewpoint.LAG_S)
    human_ok = (abs(abs(hmid['turn'][0]) - 1.0) < 1e-6 and abs(abs(hmid['heading']) - math.pi) < 0.05
                and abs((st_v['yaw'] - 180.0) / math.degrees(0.5) - (1.0 - math.exp(-1.0))) < 1e-6)

    phosphor.reset_transient()
    crt_coil.reset_coil()
    held = {}
    fl_ok = {'crashes': 0, 'stage': 'lap', 'cells': {'volts': 54.0, 'left': 0.65}}
    phosphor.track_flight(held, fl_ok, rotors=[{'board_c': 48.0}], over=True)
    br_norm = crt_coil.brownout_level()
    grids = [c_retro.crt_degauss_grid(24, 80, 0.0, 0.0, level, 1.0, 0.0) for level in (br_norm, 0.85)]
    sh_norm, sh_crit = (grid[0] if grid else [] for grid in grids)
    py_crit, _, _ = crt_coil.grid_py(24, 80, 0.0, 0.0, 0.85, 1.0, 0.0)
    sty = Style(color=Color.from_rgb(120, 220, 230))
    rows_j = [chrome.Row([Segment('\u2801\u2802\u2804\u2808\u2810\u2820' + ' ' * 24, sty)]) for _ in range(8)]
    free = bytearray(b'\x01' * (32 * 10))
    pal = phosphor.palette('spinner')
    crt_jolt.apply_jolt_bands(rows_j, 0.38, False, random.Random(1), lambda r, c: False, free, 32, pal=pal, prof='spinner')
    no_wep_shear = all(r.segs[0].text.startswith('\u2801\u2802\u2804\u2808\u2810\u2820') for r in rows_j)
    crt_ok = (all(x == 0 for x in sh_norm) and any(x != 0 for x in sh_crit)
              and list(sh_crit) == list(py_crit) and no_wep_shear)
    phosphor.reset_transient()
    crt_coil.reset_coil()

    gpu_motion_state.reset_motion()
    fine = engine.fine(engine.camera(72, 24, 2.0, distance=7.5, zoom=1.0))
    m0 = shapes.view(30.0, 12.0)
    p0 = {'at': (0.0, 2.0, 0.0), 'vel': (0.0, 0.0, 0.0), 'turn': ((1, 0, 0), (0, 1, 0), (0, 0, 1))}
    gpu_motion_state.step_motion(p0, fine, m0, (0.0, 2.0, 0.0), 30.0, 1.0, gate=1)
    _, (_, _, ws_edge) = gpu_motion_state.step_motion(p0, fine, m0, (0.10, 2.0, 0.0), 30.0, 1.033, gate=1)
    gpu_motion_state.reset_motion()
    shutter_ok = 0.0 <= ws_edge < 0.15

    report.check('50->30 Hz blend/wrap, antipodal quaternion, zero normal-flight CRT shear, and smooth blur ramp',
                 wrap_ok and human_ok and crt_ok and shutter_ok,
                 (wrap_ok, human_ok, crt_ok, round(ws_edge, 4)))


def test_course_start_warmth_and_vectorized_arcs(report):
    """Craft `warm()` pre-builds parked blade meshes and all course gate/track caches, vectorized
    ornithopter arcs and helicopter arrows emit crisp dots, and `trigger_sync(..., hsync=False)`
    skips horizontal shear on scene cuts."""
    import numpy as np
    from coaxial.graphics import (aerobat as aero_gfx, engine, gpu_motion_state, helicopter as heli_gfx,
                                  ornithopter as orni_gfx, quadcopter, scenery, shapes)
    from machine.aircraft import airfield, grounds
    from terminal.ui import crt_coil, crt_fx

    heli_gfx.HELI_MESH.clear()
    aero_gfx.AERO_MESH.clear()
    scenery.edges_cached.cache_clear()
    heli_gfx.warm(None)
    aero_gfx.warm(None)
    orni_gfx.warm(None)
    quadcopter.warm(None)
    meshes_warm = (('main', 'shell') in heli_gfx.HELI_MESH and ('tail', 'shell') in heli_gfx.HELI_MESH
                   and ('prop', 'shell') in aero_gfx.AERO_MESH
                   and gpu_motion_state.MAX_VB_CACHE >= 32
                   and scenery.edges_cached.cache_info().currsize >= len(grounds.GATES) + len(airfield.GATES))

    m = shapes.view(35.0, 18.0)
    cam = engine.fine(engine.camera(120, 36, 2.2, distance=2.2 * orni_gfx.SIGHT, zoom=1.0))
    pose = {'at': np.array([0.0, 2.0, 0.0]), 'turn': shapes.turn_about('z', 15.0), 'controls': (0.5, 0.0, 0.0, 0.0)}
    arcs = orni_gfx.stroke_arcs(pose, [(0.5, 360.0), (0.5, 360.0)], m, cam, (0.0, 2.0, 0.0))
    arrows = heli_gfx.force_arrows(pose, (28.0, -12.0), heli_gfx.ARROWS, m, cam, (0.0, 2.0, 0.0))
    vec_ok = bool(arcs) and int(arcs[0][0].sum()) > 10 and len(arrows) == 2 and all(int(a[0].sum()) > 4 for a in arrows)

    crt_fx.reset_fx()
    crt_fx.trigger_sync(now=50.0, burn=False, hsync=False)
    cut_ok = crt_fx.sync_roll_level(50.05) > 0.5 and crt_coil.hsync_level(50.05) == 0.0
    crt_fx.trigger_sync(now=60.0, burn=False, hsync=True)
    page_ok = crt_coil.hsync_level(60.05) > 0.5
    crt_fx.reset_fx()

    report.check('warm() pre-caches parked blades and all course gates, arcs/arrows vectorize, and scene cut skips hsync',
                 meshes_warm and vec_ok and cut_ok and page_ok,
                 (meshes_warm, vec_ok, cut_ok, page_ok, scenery.edges_cached.cache_info().currsize))


def test_rate_work_measurement_and_course_cache_key(report):
    """`Rate.tick(..., work_s, at)` measures true CPU+emit work rather than `sleep_until` beat hold
    so steady 30 FPS frames never flash yellow (`rate.warn`), and `_warm_tracks` populates the exact
    `course.track()` default-arg cache key with bit-exact `course.braked` speeds."""
    from machine.aircraft import course, course_line as _cl, quad
    from terminal.ui import rate
    from terminal.views.quad import flight as qflight, flying

    rt = rate.Rate()
    for k in range(12):
        at = 10.0 + k / 30.0
        rt.tick(at - 0.031, work_s=0.014, at=at)
    steady_ok = (rt.ms is not None and 13.5 <= rt.ms <= 14.5
                 and rt.fps is not None and 29.5 <= rt.fps <= 30.5
                 and rt.style_name() == 'rate')
    for k in range(12, 24):
        at = 10.0 + k / 30.0
        rt.tick(at - 0.033, work_s=0.031, at=at)
    warn_ok = rt.ms is not None and rt.ms >= rate.WARN_MS and rt.style_name() == 'rate.warn'

    course.track.cache_clear()
    course.braked.cache_clear()
    fl = qflight.fresh()
    flying.warm_tracks(qflight, fl)
    before_hits = course.track.cache_info().hits
    tr = course.track()
    key_hit = course.track.cache_info().hits > before_hits
    loc, alw, _gn = course.braked(tr['laid'], 35.0, course.BRAKE, course.swing())
    drag_k = 0.5 * quad.RHO * quad.BODY_CDA / quad.MASS_KG
    spot_ok = all(
        abs(loc[k] - min(_cl.fastest(tr['curve'][k], tr['way'][k][1], 35.0),
                         (2.0 * 35.0 / course.swing() / max(tr['swings'][k], 1e-300)) ** (2.0 / 3.0)
                         if tr['swings'][k] > 0.0 else float('inf'))) < 1e-9
        and alw[k] <= loc[k] + 1e-9 and drag_k > 0.0
        for k in (0, len(loc) // 3, (2 * len(loc)) // 3)
    )

    report.check('Rate ignores beat-hold sleep (no false yellow), and _warm_tracks hits course.track() exact key',
                 steady_ok and warn_ok and key_hit and spot_ok,
                 (steady_ok, warn_ok, key_hit, spot_ok, round(rt.ms or 0.0, 2)))


def test_kept_module_persistence_and_craft_warmth(report):
    """`kept` packs `types.ModuleType` constants (such as `Sky._np`) via `Pickler.persistent_id` so
    all aircraft `Sky._step` and `Sky._wing_step` programs persist to disk and bind C on tick 0
    without spawning live GCC builds during flight."""
    import io
    import os
    import pickle
    import tempfile
    import numpy as np
    from machine.aircraft import quad
    from tools.cores import kept
    from tools.sim import warmed

    buf = io.BytesIO()
    kept.Pickler(buf, protocol=pickle.HIGHEST_PROTOCOL).dump((np, [np, 1]))
    buf.seek(0)
    round_t = kept.Unpickler(buf).load()
    const_ok = round_t[0] is np and round_t[1][0] is np and round_t[1][1] == 1

    with tempfile.TemporaryDirectory() as tmp:
        pkl_path = os.path.join(tmp, 'quad_sky_step.pkl')
        sky = quad.Sky()
        sky._step.wait(sky, np.zeros(15))
        entry_prog, entry_info, _, entry_specs = sky._step.made
        kept.persist(pkl_path, sky._step.name, entry_prog, entry_info, entry_specs, sky._step._source, ())
        persisted = os.path.isfile(pkl_path)
        loaded = kept.kept(pkl_path)
        rebound_ok = bool(loaded) and loaded[0][0].consts.get('_np') is np
        from machine.aircraft import aerobat
        wing_copy = pickle.loads(pickle.dumps(aerobat.WING))
        wing_ok = kept.same(aerobat.WING, wing_copy) and kept.same({'a': 1.5}, {'a': 1.5})
    report.check('kept persists module constants (Sky._np), matches Wing/dict, and warmed exposes _hold_craft',
                 const_ok and persisted and rebound_ok and wing_ok and callable(getattr(warmed, '_hold_craft', None)),
                 (const_ok, persisted, rebound_ok, wing_ok))


def test_beat_emit_no_double_count_hover_handoff_and_body_cache(report):
    """`screen.run_view` avoids double-counting slow TTY `emit()` latency into `Beat.lead()`,
    `ahead.keep/take` preserves `laid` and updates `waits`/`grace_s`, `stand.release_lit` keeps board
    `crew` warm, and `gynoid_cache` round-trips a `Body` snapshot bit-exactly."""
    import io
    import statistics
    import tempfile
    import time
    import numpy as np
    from rich.console import Console
    from rich.text import Text
    from coaxial.graphics import gynoid, gynoid_cache, head_coax
    from terminal import loader, stand
    from terminal.ui import ahead, beat, refresh, screen, stage

    writes, slots = [], []

    class _SlowSink(io.StringIO):
        def write(self, s):
            if len(s) > 200:
                writes.append((time.perf_counter(), len(s)))
                time.sleep(0.008)
            return len(s)

        def isatty(self):
            return True

    con = Console(file=_SlowSink(), force_terminal=True, width=90, height=20,
                  color_system='truecolor', theme=stage.THEME, highlight=False, legacy_windows=False)

    def _draw():
        slots.append(beat.drawn_at())
        return Text('emit %.5f' % slots[-1])

    screen.run_view(con, False, 1.0 / 30.0, 18, _draw, scroll_keys=False)
    gaps_ms = [(writes[i][0] - writes[i - 1][0]) * 1e3 for i in range(6, len(writes))]
    beat_ok = len(writes) == 18 and 31.0 <= statistics.median(gaps_ms) <= 36.0

    ahead.keep('json', 'dumps', laid=False)
    first = ahead.KEPT.get(('json', 'dumps'))
    taken = ahead.take('json', 'dumps', waits=False, laid=False, grace_s=0.006)
    handoff_ok = (taken is first and taken.waits is False and abs(taken.grace_s - 0.006) < 1e-9
                  and loader.page_ahead(type('_P', (), {'NAME': 'quad'})()) == ('coaxial.graphics.quadcopter', 'render'))
    taken.close()

    with stand.LOCK:
        saved_stage = dict(stand.STAGE)
        closed_lit = []

        class _FakeRes:
            def close(self):
                closed_lit.append(True)

        stand.STAGE.update({'ready': True, 'acts_ready': True, 'crew': 'KEEP', 'lit': _FakeRes()})
    try:
        stand.release_lit()
        with stand.LOCK:
            lit_ok = (bool(closed_lit) and stand.STAGE.get('crew') == 'KEEP'
                      and stand.STAGE.get('ready') is True and stand.STAGE.get('lit') is None)
    finally:
        with stand.LOCK:
            stand.STAGE.clear()
            stand.STAGE.update(saved_stage)

    orig_dir = head_coax.CACHE_DIR
    with tempfile.TemporaryDirectory() as tmp:
        head_coax.CACHE_DIR = tmp
        try:
            body_a = gynoid.Body(dressed=False, see='mechanism', like=None, plates=False, own_head=False, built=False)
            key = ('test', False, 'mechanism', None, False, False, False)
            saved = gynoid_cache.save_body(body_a, key)
            body_b = gynoid_cache.load_body(gynoid.Body, key)
            cache_ok = (saved and body_b is not None
                        and np.array_equal(body_a.corners, body_b.corners)
                        and np.array_equal(body_a.normals, body_b.normals)
                        and np.array_equal(body_a.index, body_b.index))
        finally:
            head_coax.CACHE_DIR = orig_dir

    step = refresh.interval()
    report.check('Beat avoids emit double-count, Ahead hands off laid/grace_s, stand keeps crew, gynoid_cache bit-exact',
                 beat_ok and handoff_ok and lit_ok and cache_ok,
                 (round(statistics.median(gaps_ms), 2) if gaps_ms else None, handoff_ok, lit_ok, cache_ok,
                  'a refresh %s ms' % (round(step * 1e3, 3) if step else None)))


def test_a_changed_row_sends_its_changed_span(report):
    """A frame's payload against the frame before (`tty_out.encode_rows`, diff): each changed row's changed span
    alone, at its cells - the screen the payload leaves is the new frame's, cell for cell and colour for colour, in
    fewer characters than its changed rows whole."""
    import io
    import random
    import re
    from rich.console import Console
    from rich.color import Color
    from rich.segment import Segment
    from rich.style import Style
    from machine.rig import ansi
    from terminal.ui import tty_out
    rng, w, h = random.Random(7), 40, 12
    styles = [None] + [Style(color=Color.from_rgb(rng.randrange(256), rng.randrange(256), rng.randrange(256)),
                             bgcolor=(None, Color.from_rgb(9, 9, 9))[k % 3 == 0]) for k in range(9)]

    def frame(cells):
        rows = []
        for r in range(h):
            segs, k = [], 0
            while k < w:
                n, st = rng.randrange(1, 6), cells[r][k][1]
                run = ''.join(ch for ch, s_ in cells[r][k:k + n] if s_ is st)
                run = run or cells[r][k][0]
                segs.append(Segment(run, st))
                k += len(run)
            rows.append(segs)
        return rows
    con = Console(file=io.StringIO(), force_terminal=True, width=w, height=h, color_system='truecolor',
                  legacy_windows=False)
    cells = [[(chr(0x2800 + rng.randrange(256)), rng.choice(styles)) for _c in range(w)] for _r in range(h)]
    worst, kept = True, []
    _full, prev = tty_out.encode_rows(con, frame(cells))
    screen = ansi.parse('\n'.join(prev))
    for _ in range(25):
        for _k in range(rng.randrange(1, 30)):
            r, c = rng.randrange(h), rng.randrange(w)
            cells[r][c] = (chr(0x2800 + rng.randrange(256)), rng.choice(styles))
        payload, rows = tty_out.encode_rows(con, frame(cells), prev_rows=prev, diff=True)
        for m in re.finditer(r'\x1b\[(\d+);(\d+)H((?:(?!\x1b\[\d+;\d+H).)*)', payload, re.S):
            r, c, span = int(m.group(1)) - 1, int(m.group(2)) - 1, ansi.parse(m.group(3))
            got = span[0] if span else []
            screen[r][c:c + len(got)] = got
        worst = worst and screen == ansi.parse('\n'.join(rows))
        whole = sum(len(b) for a, b in zip(prev, rows) if a != b)
        kept.append((len(payload), whole))
        prev = rows
    report.check("each changed row's span leaves the new frame on the screen, cell and colour",
                 worst, None if worst else 'a cell differs')
    report.check('fewer characters than the changed rows whole',
                 sum(a for a, _b in kept) < sum(b for _a, b in kept), (sum(a for a, _b in kept), sum(b for _a, b in kept)))


def test_the_drawer_is_composed_as_rich_lays_it(report):
    """The CRT's compositor (`chrome.compose_fast`) lays a drawer `under` the viewport as rich's Layout does:
    the robot's page with its drawer open took rich's whole Layout every frame without it."""
    import io
    import types
    from rich.console import Console
    from rich.text import Text
    from terminal.ui import bindings, chrome, stage
    from terminal.ui.marquee import Marquee
    con_f = Console(file=io.StringIO(), force_terminal=True, width=110, height=28, color_system='truecolor',
                    legacy_windows=False, theme=stage.THEME, highlight=False)
    orig = types.SimpleNamespace(kind='sim', real=False, port='native://', label='Simulated')
    t_pin, opts = 100.0, con_f.options.update(height=28)
    txt = lambda row: ''.join(s.text for s in row.segments())
    from rich.panel import Panel
    lay_u = stage.frame_of(con_f, orig, 'HUMANOID', Marquee('\n'.join('⣿' * 60 for _ in range(18)), centred=True),
                           [stage.hud('TEST', [('k', 'v')])], bindings.BARE, under=Panel(Text('plan: to the door')),
                           under_rows=5, now=t_pin)
    fast_u = getattr(lay_u, '_crt_fast', None)
    f_u = chrome.compose_fast(con_f, opts, fast_u, now=t_pin) if fast_u is not None else None
    s_u = [chrome.Row(ln) for ln in con_f.render_lines(lay_u, opts, pad=True)]
    cells = lambda row: [(ch, seg.style) for seg in row.segments() for ch in seg.text]
    drawer = range(28 - 1 - 5 - 1, 28 - 1)       # the drawer's five rows, over the key bar
    report.check('the compositor lays the drawer under the viewport as Rich Layout does: text, the drawer cell-for-cell',
                 f_u is not None and len(f_u) == len(s_u) == 28 and all(txt(a) == txt(b) for a, b in zip(f_u, s_u))
                 and all(cells(f_u[k]) == cells(s_u[k]) for k in drawer),
                 None if f_u is None else [k for k in range(28) if txt(f_u[k]) != txt(s_u[k])])


ROSTER = (
    test_atomic_tty_beat_and_diff_encoding,
    test_the_drawer_is_composed_as_rich_lays_it,
    test_a_changed_row_sends_its_changed_span,
    test_blend_continuity_and_crt_shear_guards,
    test_course_start_warmth_and_vectorized_arcs,
    test_rate_work_measurement_and_course_cache_key,
    test_kept_module_persistence_and_craft_warmth,
    test_beat_emit_no_double_count_hover_handoff_and_body_cache,
)


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
