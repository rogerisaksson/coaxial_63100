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


ROSTER = (
    test_helicopter_live_driven_inverted_hover,
    test_post_course_stutter_guards,
    test_humanoid_render_fast_paths_parity,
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
