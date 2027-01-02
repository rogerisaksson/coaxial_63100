"""Regression tests for the views' stutters. Helicopter inverted-hover clearance, humanoid render fast paths,
and post-course / periodic aircraft micro-stutter guards."""
import math
import sys

from tools.dev.focus import chosen
from views_kit import Report

#: A page's frames run for the collector's count: a third warm, a tenth the page's end.
FRAMES = 150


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
        tan_lo_inv = heli_law.clear_tan(0.28, -0.5, 1.0)
        tan_hi_inv = heli_law.clear_tan(2.0, 0.0, 1.0)
        report.check('live-driven helicopter sustains inverted hover and piro-inv in gusts with floor clearance',
                     sky.hit is None and [r['fault'] for r in rotors] == [None] * len(helicopter.DRIVES)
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
    saved_min = traces.VEC_MIN
    try:
        traces.VEC_MIN = 10 ** 9
        h_ref, b_ref = traces.heights(tr, now_t, 42), traces.buses(tr, now_t, 42)
        traces.VEC_MIN = saved_min
        h_vec, b_vec = traces.heights(tr, now_t, 42), traces.buses(tr, now_t, 42)
    finally:
        traces.VEC_MIN = saved_min

    course.braked.cache_clear()
    route = {'at': 0.0, 'seen': {'dt': 0.02, 'full': 40.0, 'pull': 22.0}}
    for k in range(100):
        route['seen']['pull'] = 22.0 - k * 0.001            # 3 m/s^2 a minute: a pack's sag moves no craft's sphere at all
        course.flown(route, course.track(course.HELI_WAYS), course.LAPS, 'lapped', helicopter.FLIER)
    ci = course.braked.cache_info()

    qfl, qlaw = qflight.fresh(), aerokin.fresh()
    q_core = qfl['core']
    qflight.begun(qlaw, qfl)
    hfl, hlaw = hflight.fresh(helicopter), aerokin.fresh()
    h_core = hfl['core']
    hflight.begun(hlaw, hfl, helicopter)

    radii = [show_quad.drawn_radius(b) for b in (
        quadcopter.mesh, heli_gfx.heli_mesh, orni_gfx.orni_mesh, aero_gfx.aero_mesh)]

    buf, orig_set, orig_out = io.StringIO(), ui_console.set_console_mode, sys.__stdout__
    intact_mode = ui_console.console_mode(0, True)
    keys = ui_console.Keys(console=False, mouse=False)
    keys._reassert_at = time.monotonic()
    try:
        ui_console.set_console_mode = lambda restore=None, mouse=True: intact_mode
        sys.__stdout__ = buf
        keys._hold()
        quiet_len = len(buf.getvalue())
        ui_console.set_console_mode = lambda restore=None, mouse=True: 0
        keys._hold()
        drifted_len = len(buf.getvalue())
    finally:
        ui_console.set_console_mode = orig_set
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
    surf = arrows.compile_surfaces(room, include_furniture=True)
    pts_ok = all(arrows.surface_at(x, z, surf, True) == arrows.surface_at(x, z, room, True)
                 for x, z in ((0.0, 1.0), (-1.0, 0.5), (0.0, 0.0), (1.2, 0.8)))
    full_now = {'where': (0.0, 0.9, 0.0), 'angles': {}, 'turn': (1.0, 0.0, 0.0, 0.0), 'heading': 0.0,
                'doing': 'walk', 'velocity': (0.0, 0.5), 'props': room, 'vision': b'rgb' * 200,
                'torque': {'spine': 5.0}}
    lite_now = arrows.arrow_state(full_now)
    spec_full = arrows.describe(full_now)
    spec_lite = arrows.describe(lite_now, props=room)

    m, fine, ctr = gynoid.looked(80, 28, 30.0, 8.0, 1.0, (0.0, 0.0))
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


#: How long a craft may take from its rotors at rest to past its second gate, s, beside what it runs them up softly in.
LAUNCHES_S = 10.0


def test_craft_course_startup_after_stunts(report):
    """Inertia-scaled sensorless spool launches helicopter, ornithopter, and aerobat onto the
    obstacle course from dead-parked rotors on a depleted pack without pole-slip or overcurrent."""
    from machine.aircraft import aerobat, helicopter, ornithopter, pull
    from terminal.views.aerobat import flight as aflown
    from terminal.views.helicopter import flight as hflown
    from terminal.views.ornithopter import flight as oflown
    from terminal.views.quad import drives, flight as qflown, flying

    s_quad = drives.start_s({'rotor': pull.ROTOR})
    s_main = drives.start_s({'rotor': helicopter.DRIVE_ROTORS[0]})       # its tail on the belt, one drive
    scale_ok = abs(s_quad - drives.EASY_S) < 1e-9 and s_main > 3.5 * drives.START_S and len(helicopter.DRIVES) == 1

    outcomes = {}
    for name, craft, mod in (('helicopter', helicopter, hflown),
                             ('ornithopter', ornithopter, oflown),
                             ('aerobat', aerobat, aflown)):
        fl = flying.Flight(craft, mod, len(mod.ROTORS))
        try:
            lap_idx = next(i for i, r in enumerate(mod.CARD) if callable(r[1]) and r[0] == 'lap')
            cut_idx = lap_idx - 2
            fl.route.update(row=cut_idx, at=0.0, was=dict(mod.CARD[cut_idx][1]), holds=())
            fl.sky.stand(True)
            fl.sky.reset()
            mod.begun(fl.law, fl.flight)
            qflown.rested(fl.rotors)
            fl.flight['cells']['left'] = 0.85
            tail_restarted = False
            tail_done = False
            max_h, max_gate, saw_lap = 0.0, 0, False
            runs_up_s = craft.RUN_UP.takes() if hasattr(craft, 'RUN_UP') else craft.BRAKED.takes() + craft.W_TOP / craft.RUNS_UP_RAD_S2
            for _ in range(round((LAUNCHES_S + runs_up_s) / qflown.STEP_S)):
                fl.step()
                spooling = fl.flight['stage'] == 'spool' and fl.rotors[0]['run'] != drives.DRIVEN and len(fl.rotors) > 1
                tail = spooling and fl.rotors[1]['run'] == drives.DRIVEN
                tail_restarted = tail_restarted or (spooling and tail_done and not tail)
                tail_done = tail_done or tail
                lapping = fl.flight['stage'] == 'lap'
                saw_lap = saw_lap or lapping
                if lapping:
                    max_h = max(max_h, float(fl.frame['h']))
                    max_gate = max(max_gate, int((fl.flight.get('lap') or {}).get('gate', 0)))
                if lapping and max_gate >= 2 and max_h >= 0.8:
                    break
            faults = [r['fault'] for r in fl.rotors]
            ws = [round(r['w'], 1) for r in fl.rotors]
            outcomes[name] = (saw_lap and faults == [None] * len(mod.ROTORS) and not tail_restarted
                              and fl.sky.hit is None and max_h >= 0.8 and max_gate >= 2
                              and all(w > 80.0 for w in ws),
                              (saw_lap, faults, tail_restarted, fl.sky.hit, round(max_h, 2), max_gate, ws))
        finally:
            fl.close()

    report.check('inertia-scaled start_step launches helicopter, ornithopter, and aerobat onto the course cleanly',
                 scale_ok and all(ok for ok, _d in outcomes.values()),
                 (round(s_quad, 2), round(s_main, 2),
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
        _raw_runs: tuple = ()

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
        if got is None:
            continue
        if prev_t is not None:
            dts.append(got['t'] - prev_t)
        prev_t = got['t']
    pb_ok = all(d > 0.005 for d in dts) and all(0.010 < d < 0.025 for d in dts[10:])

    report.check('laid_fast parity, persistent CRT/phosphor caches, docked_vision fast path, and steady low-headroom pacing',
                 ipc_ok and cache_ok and scan_ok and pb_ok,
                 (ipc_ok, cache_ok, scan_ok, pb_ok, round(min(dts), 4), round(max(dts), 4)))


class _Read(list):

    """A page's frames as drawn (`page.frame`'s `timed`), the garbage found read in its own loop: every tenth of FRAMES past
    the first third. Read from a thread at its 135th frame of 150, a runner whose writer was behind drew 131: read once
    the page had closed, its 150 objects of closing were a loop's cycles."""

    def __init__(self):
        super().__init__()
        self.found = []

    def append(self, row):
        import gc
        super().append(row)
        if len(self) >= FRAMES // 3 and len(self) % (FRAMES // 10) == 0:
            gc.collect()
            self.found.append(len(gc.garbage))


def test_the_live_loops_leave_no_cycle(report):
    """A live loop holds its collector (`collector.Held`): off inside and as it was after, no pass in the loop - its
    frames leave no cycle to collect. Between a page's warm frames and its last the collector finds no garbage
    (`gc.DEBUG_SAVEALL`): the robot's page, the front page and a grid page's rich layouts (`laid.Laid`), the DAQ's
    takes into one buffer (`stand`); the OS locale asked once, not a frame (a ctypes type a frame)."""
    import gc
    from machine.process import collector
    from machine.rig import hud_locale
    from tools.render import page

    was = gc.isenabled(), gc.get_threshold()
    with collector.Held():
        off = not gc.isenabled()
    restored = (gc.isenabled(), gc.get_threshold()) == was
    report.check('the automatic collector off in the loop, as it was after it', off and restored, (off, restored))
    left = {}
    for name, live in (('humanoid', True), ('menu', False), ('session', False), ('desk', False)):
        read = _Read()
        gc.set_debug(gc.DEBUG_SAVEALL)
        try:
            page.frame(name, 150, 44, frames=FRAMES, live=live, timed=read)
        finally:
            gc.set_debug(0)
        left[name] = (read.found[-1] - read.found[0] if len(read.found) > 1 else None, len(read))
        gc.garbage.clear()
    report.check("no garbage from a page's warm frames to its last", all(v[0] == 0 for v in left.values()), left)
    hud_locale.os_locale.cache_clear()
    for _ in range(5):
        hud_locale.pack()
    asked = hud_locale.os_locale.cache_info()
    report.check('the OS locale asked once for five frames', asked.misses <= 1, asked)


def test_the_crt_is_tuned_to_its_frame_budget(report):
    """`rate.Rate.tuned` holds a frame's work under BUDGET_SHARE of WARN_MS by the CRT's EFFECTS at each window size:
    over it a cheaper level, the richer tried again after a wait that doubles while the trial runs over, back to
    every effect where the work falls; each size its own level, a window resized back where it was."""
    from terminal.ui import rate
    budget = rate.BUDGET_SHARE * rate.WARN_MS
    big, small = (260, 70), (150, 44)
    r, clock, levels = rate.Rate(), [0.0], []

    def frames(n, cost, size):
        for _ in range(n):
            clock[0] += 1.0 / 30.0
            r.tick(clock[0], work_s=cost(r.level) / 1000.0, at=clock[0], size=size)
            levels.append(r.level)
    top = len(rate.EFFECTS) - 1
    heavy = lambda level: budget - 4.0 if level == top else budget + 6.0 - level
    frames(40 * rate.HOLD_FRAMES, heavy, big)
    settled, waited = levels[-1], r.wait
    share = levels[-20 * rate.HOLD_FRAMES:].count(len(rate.EFFECTS) - 1) / (20.0 * rate.HOLD_FRAMES)
    report.check('over its budget at every richer level: the cheapest held, each failed trial waits twice as long',
                 settled == len(rate.EFFECTS) - 1 and waited > 4 * rate.HOLD_FRAMES and share > 0.8,
                 (settled, waited, round(share, 2)))
    frames(3 * rate.HOLD_FRAMES, lambda _level: budget / 2.0, small)
    on_small = r.level
    frames(rate.HOLD_FRAMES, heavy, big)
    report.check('a window resized: its own level, the size met before from where it was',
                 on_small == 0 and r.level == len(rate.EFFECTS) - 1 and r.sizes[small][0] == 0, (on_small, r.level, r.sizes))
    while not r.trying:
        frames(1, heavy, big)
    waited = r.wait
    frames(1, heavy, small)
    frames(rate.HOLD_FRAMES + 1, heavy, big)
    report.check('a window resized amid a trial that runs over: the trial is still one, and the next waits longer',
                 not r.trying and r.wait == min(rate.PROBE_MOST, 2 * waited), (waited, r.wait))
    frames(int(2.5 * rate.PROBE_MOST), lambda _level: budget / 2.0, big)
    report.check('the work fallen, every effect back', r.level == 0 and 'crt' not in r.label(), (r.level, r.label()))


def test_the_stall_log_is_read_by_session(report):
    """`tools.render.stalls` reads the terminal's stall log: each stall under the run that wrote it, named by the
    page thread's innermost frames; the user's terminal's alone by default."""
    import time
    from tools.render import stalls
    at = time.strftime('%Y-%m-%d %H:%M:%S', time.gmtime(0))     # as the page's stall log stamps a run
    log = '\n'.join((
        at + ' C:\\repo\\host\\terminal\\__main__.py --port native://',
        'Timeout (0:00:03)!',
        'Thread 0x0001 (most recent call first):',
        '  File "C:\\repo\\host\\machine\\process\\apart.py", line 211 in latest',
        '  File "C:\\repo\\host\\terminal\\ui\\screen.py", line 380 in run_view',
        'Thread 0x0002 (most recent call first):',
        '  File "C:\\py\\Lib\\threading.py", line 369 in wait',
        at + ' tests\\test_native.py',
        'Timeout (0:00:03)!',
        'Thread 0x0003 (most recent call first):',
        '  File "C:\\py\\Lib\\threading.py", line 369 in wait',
    ))
    got = stalls.read(log)
    lines = stalls.told(got, frames=2)
    report.check('two stalls read, each under its run, the page thread found in the first',
                 len(got) == 2 and got[0][3][:2] == ['process/apart.py:211:latest', 'ui/screen.py:380:run_view']
                 and got[1][3] is None, got)
    report.check("the user's terminal's stall alone told by default",
                 lines[0].startswith('stalls 1 of 2') and 'process/apart.py:211:latest' in lines[-1], lines)


ROSTER = (
    test_the_live_loops_leave_no_cycle,
    test_the_crt_is_tuned_to_its_frame_budget,
    test_the_stall_log_is_read_by_session,
    test_helicopter_live_driven_inverted_hover,
    test_post_course_stutter_guards,
    test_humanoid_render_fast_paths_parity,
    test_craft_course_startup_after_stunts,
    test_render_ipc_and_playback_stutter_guards,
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
