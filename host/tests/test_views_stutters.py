"""Regression tests for helicopter inverted-hover clearance, humanoid render fast paths,
and post-course / periodic aircraft micro-stutter guards."""
import sys

from tools.dev.focus import chosen
from views_kit import Report


def test_helicopter_live_driven_inverted_hover(report):
    """Live 63100-driven helicopter holds flip -> inverted -> piro-inv in gusty wind without floor strikes."""
    from coaxial import Coaxial63100
    from machine.aircraft import aerobatics, aerokin, helicopter, weather
    from machine.aircraft.helicopter import law as heli_law
    from machine.rig.modes import SIMULATED
    from terminal.views.helicopter import flight as flown

    card = (
        ('spool', aerobatics.PRESSED, 1.0, 1.0, ''),
        ('lift', aerobatics.HOVER, 1.8, 1.8, ''),
        ('flip', helicopter.FLIP_IN, 1.0, 0.0, ''),
        ('inverted', helicopter.INVERTED, 2.2, 0.0, ''),
        ('piro-inv', helicopter.STUNTS['inv_piro'], 1.5, 0.0, ''),
    )
    rotors = [flown.arm(Coaxial63100(execution_mode=SIMULATED).open(), slot=k)
              for k in range(len(flown.ROTORS))]
    try:
        sky, route = helicopter.Sky(), aerobatics.routine(card)
        law, flight, clock = aerokin.fresh(), flown.fresh(), 0.0
        flight['air'] = weather.air(seed=7, kind='gusty')
        inv_steps, min_inv_h = 0, 99.0
        while clock < 7.6 and sky.hit is None:
            for clock, frame in flown.passed(rotors, sky, route, law, flight, clock, 0.04):
                if frame['turn'][1][1] < -0.85:
                    inv_steps += 1
                    min_inv_h = min(min_inv_h, float(frame['h']))
        tan_lo_inv = heli_law._clear_tan(0.28, -0.5, 1.0)
        tan_hi_inv = heli_law._clear_tan(2.0, 0.0, 1.0)
        report.check('live-driven helicopter sustains inverted hover and piro-inv in gusts with floor clearance',
                     sky.hit is None and [r['fault'] for r in rotors] == [None, None]
                     and inv_steps >= 100 and min_inv_h >= 0.15 and tan_lo_inv < tan_hi_inv,
                     'hit=%r faults=%r inv_steps=%d min_inv_h=%.3f tan=%.3f<%.3f'
                     % (sky.hit, [r['fault'] for r in rotors], inv_steps, min_inv_h, tan_lo_inv, tan_hi_inv))
    finally:
        for rotor in rotors:
            rotor['rig'].board.drive.off()
            rotor['rig'].gates.off()
            rotor['rig'].close()


def test_post_course_stutter_guards(report):
    """Vectorized 1500-row traces parity, drifting `course.braked` cache hits, in-place `begun()` reset,
    `drawn_radius` caching, and `Keys._hold` console-mode drift guard."""
    import io
    import math
    import time
    from coaxial.graphics import aerobat as aero_gfx, helicopter as heli_gfx, ornithopter as orni_gfx, quadcopter
    from machine.aircraft import aerokin, course, helicopter
    from terminal.ui import console as ui_console
    from terminal.views import show_quad
    from terminal.views.helicopter import flight as hflight
    from terminal.views.quad import flight as qflight, traces

    tr = [(i * 0.02, 2.0 + 3.0 * math.sin(i * 0.05), 55.0 - 0.002 * i,
           600.0 + 400.0 * abs(math.sin(i * 0.1)), None if i % 73 == 0 else 42.0 + 0.005 * i)
          for i in range(1500)]
    now_t = tr[-1][0]
    saved_min = traces._VEC_MIN
    try:
        traces._VEC_MIN = 10 ** 9
        h_ref, b_ref = traces.heights(tr, now_t, 42), traces.buses(tr, now_t, 42)
        traces._VEC_MIN = saved_min
        h_vec, b_vec = traces.heights(tr, now_t, 42), traces.buses(tr, now_t, 42)
    finally:
        traces._VEC_MIN = saved_min

    course.braked.cache_clear()
    route = {'at': 0.0, 'seen': {'dt': 0.02, 'full': 40.0, 'pull': 22.0}}
    for k in range(100):
        route['seen']['pull'] = 22.0 - k * 0.002
        course.line(route, 0.02 * k)
    ci = course.braked.cache_info()

    qfl, qlaw = qflight.fresh(), aerokin.fresh()
    q_core = qfl['core']
    qflight.begun(qlaw, qfl)
    hfl, hlaw = hflight.fresh(helicopter), aerokin.fresh()
    h_core = hfl['core']
    hflight.begun(hlaw, hfl, helicopter)

    radii = [show_quad.drawn_radius(b) for b in (
        quadcopter.mesh, heli_gfx.heli_mesh, orni_gfx.orni_mesh, aero_gfx.aero_mesh)]

    buf, orig_set, orig_out = io.StringIO(), ui_console._set_console_mode, sys.__stdout__
    intact_mode = ui_console.console_mode(0, True)
    keys = ui_console.Keys(console=False, mouse=False)
    keys._reassert_at = time.monotonic()
    try:
        ui_console._set_console_mode = lambda restore=None, mouse=True: intact_mode
        sys.__stdout__ = buf
        keys._hold()
        quiet_len = len(buf.getvalue())
        ui_console._set_console_mode = lambda restore=None, mouse=True: 0
        keys._hold()
        drifted_len = len(buf.getvalue())
    finally:
        ui_console._set_console_mode = orig_set
        sys.__stdout__ = orig_out

    report.check('1500-row traces bit-exact, drifting braked >=90% cached, begun reuses Core, '
                 'drawn_radius positive, and _hold stays quiet when mode is intact',
                 h_vec == h_ref and b_vec == b_ref and ci.hits >= 90
                 and qfl['core'] is q_core and hfl['core'] is h_core
                 and all(r > 0.2 for r in radii) and quiet_len == 0 and drifted_len > 0,
                 (h_vec == h_ref, b_vec == b_ref, ci, qfl['core'] is q_core, hfl['core'] is h_core,
                  quiet_len, drifted_len))


def test_humanoid_render_fast_paths_parity(report):
    """Compiled arrow surface table, compact `arrow_state`, batched `props.lines`, content-keyed
    `inset.eyes` cache, idle `gym.ballooned`, and `run_view` GC threshold restoration."""
    import gc
    import io
    import numpy as np
    from rich.console import Console
    from rich.text import Text
    from coaxial.graphics import arrows, gynoid, inset, props as gfx_props
    from terminal.ui import screen, stage
    from terminal.views import gym

    ident = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    room = [
        ('wood', (1.2, 0.40, 0.8), (0.25, 0.04, 0.25), ident),
        ('slope', (0.0, 0.15, 1.0), (0.60, 0.05, 0.60), ident),
        ('chair', (-1.0, 0.20, 0.5), (0.25, 0.08, 0.25), ident),
        ('wall', (2.0, 1.0, 0.0), (0.10, 1.0, 1.0), ident),
    ]
    surf = arrows._compile_surfaces(room, include_furniture=True)
    pts_ok = all(arrows.surface_at(x, z, surf, True) == arrows.surface_at(x, z, room, True)
                 for x, z in ((0.0, 1.0), (-1.0, 0.5), (0.0, 0.0), (1.2, 0.8)))
    full_now = {'where': (0.0, 0.9, 0.0), 'angles': {}, 'turn': (1.0, 0.0, 0.0, 0.0), 'heading': 0.0,
                'doing': 'walk', 'velocity': (0.0, 0.5), 'props': room, 'vision': b'rgb' * 200,
                'torque': {'spine': 5.0}}
    lite_now = arrows.arrow_state(full_now)
    spec_full = arrows.describe(full_now)
    spec_lite = arrows.describe(lite_now, props=room)

    m, fine, ctr = gynoid._looked(80, 28, 30.0, 8.0, 1.0, (0.0, 0.0))
    batched = gfx_props.lines(room, m, fine, ctr, (0.0, 0.0), (), (False, True, False, False))

    thumb = np.full((12, 24, 3), 80, dtype=np.uint8)
    e1 = inset.eyes((thumb, ()), 80, 28)
    e2 = inset.eyes((thumb, ()), 80, 28)
    thumb2 = thumb.copy()
    thumb2[0, 0, 0] = 200
    e3 = inset.eyes((thumb2, ()), 80, 28)

    bal_empty = gym.ballooned({'now': full_now}, (), 80, 28, (0.0, 0.0), {})
    before_gc = gc.get_threshold()
    con = Console(file=io.StringIO(), width=80, height=20, theme=stage.THEME, force_terminal=True)
    screen.run_view(con, False, 0.01, 2, lambda: Text('ok'))
    after_gc = gc.get_threshold()

    report.check('arrow surface cache, arrow_state, batched props, inset.eyes cache, idle ballooned, and GC restore',
                 pts_ok and 'props' not in lite_now and 'vision' not in lite_now
                 and spec_full['frame_segments'] == spec_lite['frame_segments']
                 and len(batched) >= 2 and e1 == e2 and e1 != e3
                 and bal_empty == {} and after_gc == before_gc,
                 (pts_ok, len(batched), e1 == e2, e1 != e3, bal_empty == {}, after_gc == before_gc))


def test_craft_course_startup_after_stunts(report):
    """Inertia-scaled sensorless spool launches helicopter, ornithopter, and aerobat onto the
    obstacle course from dead-parked rotors on a depleted pack without pole-slip or overcurrent."""
    from machine.aircraft import aerobat, helicopter, ornithopter, pull
    from terminal.views.aerobat import flight as aflown
    from terminal.views.helicopter import flight as hflown
    from terminal.views.ornithopter import flight as oflown
    from terminal.views.quad import flight as qflown, flying

    s_quad = flying.start_s({'rotor': pull.ROTOR})
    s_main = flying.start_s({'rotor': helicopter.DRIVE_ROTORS[0]})
    s_tail = flying.start_s({'rotor': helicopter.DRIVE_ROTORS[1]})
    scale_ok = (abs(s_quad - qflown.START_S) < 1e-9 and s_main > 3.5 * s_quad and s_tail < s_main)

    outcomes = {}
    for name, craft, mod in (('helicopter', helicopter, hflown),
                             ('ornithopter', ornithopter, oflown),
                             ('aerobat', aerobat, aflown)):
        fl = flying.Flight(craft, mod, 2)
        try:
            lap_idx = next(i for i, r in enumerate(mod.CARD) if callable(r[1]) and r[0] == 'lap')
            cut_idx = lap_idx - 2
            fl.route.update(row=cut_idx, at=0.0, was=dict(mod.CARD[cut_idx][1]), holds=())
            fl.sky.stand(True)
            fl.sky.reset()
            mod.begun(fl.law, fl.flight)
            flying.park(fl.rotors)
            fl.flight['cells']['left'] = 0.85
            tail_restarted = False
            tail_done = False
            max_h, max_gate, saw_lap = 0.0, 0, False
            for _ in range(500):
                fl.step()
                if fl.flight['stage'] == 'spool' and fl.rotors[0]['cut']:
                    if not fl.rotors[1]['cut']:
                        tail_done = True
                    elif tail_done:
                        tail_restarted = True
                if fl.flight['stage'] == 'lap':
                    saw_lap = True
                    max_h = max(max_h, float(fl.frame['h']))
                    max_gate = max(max_gate, int((fl.flight.get('lap') or {}).get('gate', 0)))
                    if max_gate >= 2 and max_h >= 0.8:
                        break
            faults = [r['fault'] for r in fl.rotors]
            ws = [round(r['w'], 1) for r in fl.rotors]
            outcomes[name] = (saw_lap and faults == [None, None] and not tail_restarted
                              and fl.sky.hit is None and max_h >= 0.8 and max_gate >= 2
                              and all(w > 80.0 for w in ws),
                              (saw_lap, faults, tail_restarted, fl.sky.hit, round(max_h, 2), max_gate, ws))
        finally:
            fl.close()

    report.check('inertia-scaled start_step launches helicopter, ornithopter, and aerobat onto the course cleanly',
                 scale_ok and all(ok for ok, _d in outcomes.values()),
                 (round(s_quad, 2), round(s_main, 2), round(s_tail, 2),
                  {k: d for k, (_ok, d) in outcomes.items()}))


def test_render_ipc_and_playback_stutter_guards(report):
    """`marquee.laid_fast` matches `marquee.laid` segments, `phosphor`/`crt_fx` persistent caches hold
    bounded parity, `docked_vision` skips `scanner.seen` when `seen` exists, and `Playback.steady`
    smoothly paces under low headroom."""
    import numpy as np
    from rich.color import Color
    from rich.segment import Segment
    from rich.style import Style
    from terminal.ui import crt_fx, marquee, phosphor
    from terminal.views import playback, scanner_plates

    class _RawArt(list):
        pass

    rows = ['\u28ff\u280f  ', '\u2801\u28ff  ']
    raw = _RawArt(rows)
    raw._raw_runs = (rows, [0, 2, 4], [0, 2, 0, 2], [2, 4, 2, 4],
                     [(120 << 16) | (200 << 8) | 255, -1,
                      ((1 + ((10 << 16) | (20 << 8) | 30)) << 24) | (240 << 16) | (160 << 8) | 60, -1],
                     4, True)
    m_legacy = marquee.Marquee.of(marquee.laid(raw), centred=True)
    m_fast = marquee.Marquee.of(marquee.laid_fast(raw), centred=True)
    ipc_ok = (m_legacy.lines == m_fast.lines and m_legacy.widths == m_fast.widths
              and marquee.SGR_KEPT >= 8192)

    sty_a = Style(color=Color.from_rgb(120, 200, 255))
    sty_b = Style(color=Color.from_rgb(245, 225, 190))
    sample = [[Segment('\u28ff' * 6, sty_a), Segment('\u28ff' * 6, sty_b)]] * 4
    g1 = phosphor.grade_lines(sample, 4, 12, 'spinner', singles=[True] * 4)
    g2 = phosphor.grade_lines(sample, 4, 12, 'spinner', singles=[True] * 4)
    cache_ok = (g1 == g2 and phosphor.GRADE_CACHE_CAP >= 8192 and crt_fx.HOT_CACHE_CAP >= 8192)

    class _NoSeen:
        def __init__(self):
            self.calls = 0

        def seen(self, _now):
            self.calls += 1
            return []

    sc = _NoSeen()
    thumb = np.full((12, 24, 3), 40, dtype=np.uint8)
    dock = scanner_plates.docked_vision(sc, {'seen': (thumb, ())}, 80, 28, ())
    ap1 = scanner_plates.affordance_plate((('F1', 'sit_chair', 'sit', None, 'chair'),), 10, 2, 24)
    ap2 = scanner_plates.affordance_plate((('F1', 'sit_chair', 'sit', None, 'chair'),), 10, 2, 24)
    scan_ok = sc.calls == 0 and bool(dock) and ap1 == ap2 and ap1 is not ap2

    pb = playback.Playback.steady(lambda a, b, k: {})
    t_sim = 0.0
    pb.push([{'t': 0.0, 'headroom': 0.5}, {'t': 0.017, 'headroom': 0.5},
             {'t': 0.034, 'headroom': 0.5}, {'t': 0.051, 'headroom': 0.5},
             {'t': 0.068, 'headroom': 0.5}, {'t': 0.085, 'headroom': 0.5}])
    t_sim = 0.085
    dts = []
    prev_t = None
    for i in range(1, 30):
        t_sim += 0.017
        pb.push([{'t': t_sim, 'headroom': 0.5}])
        got = pb.at(i * (1.0 / 30.0))
        if prev_t is not None:
            dts.append(got['t'] - prev_t)
        prev_t = got['t']
    pb_ok = all(d > 0.005 for d in dts) and all(0.010 < d < 0.025 for d in dts[10:])

    report.check('laid_fast parity, persistent CRT/phosphor caches, docked_vision fast path, and steady low-headroom pacing',
                 ipc_ok and cache_ok and scan_ok and pb_ok,
                 (ipc_ok, cache_ok, scan_ok, pb_ok, round(min(dts), 4), round(max(dts), 4)))


def test_atomic_tty_beat_and_diff_encoding(report):
    """`tty_out.encode_rows` strips redundant SGR resets, row-diffs static rows cleanly, and `run_view`
    delivers each `_Tube` frame in a single atomic write pinned tightly to `screen.drawn_at()`."""
    import io
    import re
    import statistics
    import time
    from rich.color import Color
    from rich.console import Console
    from rich.segment import Segment
    from rich.style import Style
    from rich.text import Text
    from terminal.ui import screen, stage, tty_out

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
        slots.append(screen.drawn_at())
        return Text('beat %.5f' % slots[-1])

    screen.run_view(con2, False, 1.0 / 30.0, 20, _draw, scroll_keys=False)
    errs_ms = [abs(writes[i][0] - slots[i]) * 1e3 for i in range(5, min(len(writes), len(slots)))]
    dts_ms = [(writes[i][0] - writes[i - 1][0]) * 1e3 for i in range(6, len(writes))]
    beat_ok = (len(writes) == len(slots) == 20
               and statistics.median(errs_ms) < 0.8 and statistics.stdev(dts_ms) < 1.2)
    report.check('atomic ANSI encoder skips redundant resets, row-diffs static lines, and pins frame beat',
                 same_cells and fewer_resets and diff_ok and beat_ok,
                 (same_cells, fewer_resets, diff_ok, len(writes), round(statistics.median(errs_ms), 3),
                  round(statistics.stdev(dts_ms), 3)))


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
    from terminal.ui import chrome, crt_coil, crt_fx, phosphor
    from terminal.views import playback, viewpoint
    from terminal.views.quad import flying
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
    mid = flying.blend(sa, sb, 0.5)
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
    hmid = playback._blended(ha, hb, 0.5)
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
    sh_norm, _, _ = c_retro.crt_degauss_grid(24, 80, 0.0, 0.0, br_norm, 1.0, 0.0)
    sh_crit, _, _ = c_retro.crt_degauss_grid(24, 80, 0.0, 0.0, 0.85, 1.0, 0.0)
    py_crit, _, _ = crt_coil._grid_py(24, 80, 0.0, 0.0, 0.85, 1.0, 0.0)
    sty = Style(color=Color.from_rgb(120, 220, 230))
    rows_j = [chrome._Row([Segment('\u2801\u2802\u2804\u2808\u2810\u2820' + ' ' * 24, sty)]) for _ in range(8)]
    free = bytearray(b'\x01' * (32 * 10))
    pal = phosphor.palette('spinner')
    crt_fx.apply_jolt_bands(rows_j, 0.38, False, random.Random(1), lambda r, c: False, free, 32, pal, 'spinner')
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


ROSTER = (
    test_helicopter_live_driven_inverted_hover,
    test_post_course_stutter_guards,
    test_humanoid_render_fast_paths_parity,
    test_craft_course_startup_after_stunts,
    test_render_ipc_and_playback_stutter_guards,
    test_atomic_tty_beat_and_diff_encoding,
    test_blend_continuity_and_crt_shear_guards,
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
