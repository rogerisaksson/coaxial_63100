"""Wave-2 retrofuturism optics, tactical HUD, FOC/balance vector scopes, tape deck, and menu bus."""
import io
import math
import re
import sys

from tools.dev.focus import chosen
from views_kit import Report


def test_crt_collapse_tear_corner_convergence_and_menu_bus(report):
    """CRT power-off collapse blooms and cools; H-tear, corner convergence, and menu bus keep exact width."""
    from rich.cells import cell_len
    from rich.color import Color
    from rich.console import Console
    from rich.segment import Segment
    from rich.style import Style
    from rich.text import Text
    from terminal.ui import chrome, crt_retro, phosphor, stage, tube

    try:
        lines = ['\x1b[38;2;80;180;190m' + ('\u28ff' * 60) + '\x1b[0m' for _ in range(20)]
        off_fn = tube._off_frame(lines)
        f0 = off_fn(0.0, 60, 20)
        f_fold = off_fn(tube.FOLDED * 0.5, 60, 20)
        f_dot = off_fn(0.90, 60, 20)
        f_end = off_fn(1.0, 60, 20)
        report.check('CRT power-off collapse preserves u=0, blooms into line, glows dot, and cools black',
                     f0 == lines and '48;2;255;255;255m' in '\n'.join(f_fold)
                     and f_dot[10] != ' ' * 60 and '48;2;0;0;0m' in f_end[10],
                     f'mid_dot={len(f_dot[10])}')

        bad = []
        w, h = 76, 22
        for prof in phosphor.PROFILES:
            phosphor.reset_transient()
            phosphor.set_profile(prof)
            t0 = 120.0
            crt_retro.trigger_h_tear(0.9, alarm=True, now=t0)
            amp_now, al_now = crt_retro.h_tear_level(t0 + 0.02)
            amp_end, _ = crt_retro.h_tear_level(t0 + crt_retro.H_TEAR_S + 0.02)
            if not (amp_now > 0.2 and al_now and amp_end == 0.0):
                bad.append((prof, 'tear_env', amp_now, amp_end))
            was = chrome.time.monotonic
            chrome.time.monotonic = lambda: t0 + 0.02
            try:
                buf = io.StringIO()
                con = Console(file=buf, force_terminal=True, width=w, height=h,
                              color_system='truecolor', legacy_windows=False, theme=stage.THEME)
                hot = Style(color=Color.from_rgb(245, 220, 140))
                body = Text.assemble(('  \u28ff\u28ff\u28ff  ', hot), ('\n' * 10), ('  \u6f22\u5b57  ', hot))
                con.print(chrome.Crt(chrome.Chrome(body, 'COAXIAL 63100', lock=False, now=t0 + 0.02)), end='')
            finally:
                chrome.time.monotonic = was
            plain = re.sub(r'\x1b\[[0-9;]*m', '', buf.getvalue()).splitlines()
            if len(plain) != h or {cell_len(ln) for ln in plain} != {w}:
                bad.append((prof, len(plain), sorted({cell_len(ln) for ln in plain})))
        report.check('H-hold micro-tear, corner convergence, and menu bus keep exact width across profiles',
                     not bad, str(bad))

        # Corner chromatic misconvergence bleeds strictly inside outer corners, never mid-screen.
        hot = Style(color=Color.from_rgb(250, 230, 190))
        rows = [chrome._Row([Segment(' ' * 40)]) for _ in range(16)]
        rows[1] = chrome._Row([Segment('  ', None), Segment('XX', hot), Segment(' ' * 36, None)])
        rows[8] = chrome._Row([Segment(' ' * 18, None), Segment('XX', hot), Segment(' ' * 20, None)])
        stride = 42
        free = bytearray([1] * (stride * 18))
        for r, c in ((1, 2), (1, 3), (8, 18), (8, 19)):
            free[(r + 1) * stride + 1 + c] = 0
        placed = crt_retro.apply_corner_convergence(rows, free, stride, 'spinner')
        report.check('corner chromatic convergence bleeds strictly in outer corners and ignores screen center',
                     placed == 2 and bool(rows[1].put) and not rows[8].put,
                     f'placed={placed} r1={sorted(rows[1].put)} r8={sorted(rows[8].put)}')

        menu_rows = [chrome._Row([Segment(' ' * 48)]) for _ in range(14)]
        bus_n = crt_retro.apply_menu_bus(menu_rows, 2.3, chrome._put, 'spinner')
        report.check('main-menu vertical data-bus spine draws sparse travelling packets in column 0',
                     bus_n >= 4 and all(0 in r.put for r in menu_rows if r.put), f'bus_n={bus_n}')
    finally:
        phosphor.reset_transient()
        phosphor.set_profile('spinner')


def test_tactical_gate_pass_pitch_ladder_terrain_and_gimbal_osd(report):
    """Gate ETA/lock + PASS banner, H-toggled Braille pitch ladder, terrain warning, and gimbal ESPER chrome."""
    from coaxial.graphics import avionics_retro, shapes
    from terminal.views.quad import keys as craft_keys

    avionics_retro.reset_gate_pass()
    tag_lock, locked = avionics_retro.gate_lock_info(4, (0.0, 2.0, 0.0), (0.0, 0.0, 12.0), 0.0, 2.0, 18.0)
    tag_away, locked_a = avionics_retro.gate_lock_info(4, (0.0, 2.0, 0.0), (0.0, 0.0, -8.0), 0.0, 2.0, 18.0)
    report.check('gate_lock_info computes closing ETA + target lock when aligned and omits ETA flying away',
                 locked and 'G04 18M 1.5S' == tag_lock and not locked_a and tag_away == 'G04 18M',
                 f'lock={(tag_lock, locked)} away={(tag_away, locked_a)}')

    avionics_retro.gate_pass_banner(1, 80, 28, clock=5.0)
    b_hit = avionics_retro.gate_pass_banner(2, 80, 28, clock=5.1)
    b_end = avionics_retro.gate_pass_banner(2, 80, 28, clock=6.0)
    txt_hit = ''.join(chr(v[0]) for _k, v in sorted(b_hit.items()))
    report.check('gate_pass_banner flashes PASS // G01 on gate advance and clears after hold window',
                 'PASS // G01' in txt_hit and not b_end, f'hit={txt_hit!r} end={len(b_end)}')

    p_dive = {'at': (0.0, 1.4, 0.0), 'vel': (9.0, -3.2, 0.0), 'turn': shapes.turn_about('z', 20.0)}
    p_safe = {'at': (0.0, 4.0, 0.0), 'vel': (9.0, 0.5, 0.0), 'turn': shapes.turn_about('z', 0.0)}
    w_dive = avionics_retro.terrain_warning(p_dive, 80, 28, gate=2, clock=1.0)
    w_safe = avionics_retro.terrain_warning(p_safe, 80, 28, gate=2, clock=1.0)
    w_txt = ''.join(chr(v[0]) for _k, v in sorted(w_dive.items()))
    report.check('terrain_warning fires on rapid low-TTI descent and stays silent in safe flight',
                 ('TERRAIN' in w_txt or 'PULL UP' in w_txt) and not w_safe, f'txt={w_txt!r} safe={len(w_safe)}')

    lad = avionics_retro.pitch_ladder(p_dive, shapes.view(30.0, 16.0), 90, 32, gate=2)
    lad_off = avionics_retro.pitch_ladder(p_dive, shapes.view(30.0, 16.0), 90, 32, gate=None)
    lad_rows = {r for r, _c in lad}
    held = {'horizon': True}
    craft_keys.PAD['keys']['h'](held, 'h', 1.0)
    toggled_off = held['horizon']
    craft_keys.PAD['keys']['H'](held, 'H', 2.0)
    report.check('pitch_ladder draws airy tilted Braille rungs in central band and toggles with H key',
                 bool(lad) and not lad_off and min(lad_rows) >= 3 and max(lad_rows) <= 27
                 and toggled_off is False and held['horizon'] is True,
                 f'cells={len(lad)} rows={(min(lad_rows), max(lad_rows)) if lad_rows else ()}')

    t0, n0 = avionics_retro.gimbal_chrome(3, 19.4, clock=65.0)
    t1, n1 = avionics_retro.gimbal_chrome(3, 19.4, clock=65.5)
    report.check('gimbal_chrome blinks REC/TRK title and formats SMPTE timecode with GATE note',
                 'REC' in t0 and 'TRK' in t1 and '01:05:00' in n0 and '01:05:15' in n1
                 and 'GATE 3' in n0 and 'GATE 3' in n1,
                 f't0={t0!r} n0={n0!r} t1={t1!r} n1={n1!r}')


def test_foc_scope_balance_scope_tape_deck_and_semiotics(report):
    """Aircraft FOC scope, humanoid CoM balance scope + Esper callout, cassette tape header, and fast-path icons."""
    from coaxial.graphics import avionics_retro
    from terminal.ui import crt_retro, marquee, recorder

    rotors = [
        {'w': 420.0, 'angle': 0.4, 'amps': 64.0},
        {'w': 410.0, 'angle': 2.2, 'amps': 132.0},
    ]
    foc = crt_retro.foc_scope(rotors, i_max=120.0)
    foc_plain = '\n'.join(t.plain for t in foc)
    report.check('foc_scope builds 3 single-width Tektronix Braille rows with real WEP/phase telemetry',
                 len(foc) == 3 and 'WEP' in foc_plain and '2CH XY' in foc_plain
                 and marquee.HAS_WIDE(foc_plain) is None, f'plain={foc_plain!r}')

    now_h = {
        'loads': (210.0, 120.0), 'turn': (0.99, 0.05, 0.0, -0.06),
        'torque': {'left_knee': 48.0, 'right_hip': 12.0},
        'peak': {'left_knee': 60.0, 'right_hip': 60.0},
        'temp': {'left_knee': 56.0, 'right_hip': 30.0},
    }
    bal = crt_retro.balance_scope(now_h, 0.92, 0.95, 'NOMINAL')
    bal_plain = '\n'.join(t.plain for t in bal)
    esp = avionics_retro.esper_joint_badge(now_h, 90, 30)
    esp_txt = ''.join(chr(v[0]) for _k, v in sorted(esp.items()))
    report.check('humanoid balance_scope and Esper peak-joint badge lock onto #1 loaded joint on fast path',
                 len(bal) == 3 and 'L.KNEE' in bal_plain and '48Nm' in bal_plain
                 and marquee.HAS_WIDE(bal_plain) is None and 'PEAK L.KNEE' in esp_txt
                 and not avionics_retro.esper_joint_badge({}, 90, 30),
                 f'bal={bal_plain!r} esp={esp_txt!r}')

    was_active = recorder._ACTIVE[0]
    try:
        rec = recorder.started('quad', ('t',))
        recorder.added(rec, [[0.1], [0.2], [0.3]])
        lbl0 = recorder.tape_label(now=0.0)
        lbl1 = recorder.tape_label(now=0.25)
        strip = crt_retro.header_strip(now=0.25)
        recorder._ACTIVE[0] = None
        idle_lbl = recorder.tape_label(now=0.25)
    finally:
        recorder._ACTIVE[0] = was_active
    icons = crt_retro.pack_icon(0.65) + crt_retro.soa_icon(0.95, True, False) + crt_retro.bus_icon(55.0, 52.0)
    report.check('cassette tape deck animates in header while recording and semiotic icons stay single-cell',
                 'TAPE 0003' in lbl0 and lbl0 != lbl1 and 'TAPE 0003' in strip.plain and not idle_lbl
                 and marquee.HAS_WIDE(icons) is None and marquee.HAS_WIDE(lbl0) is None,
                 f'lbl={(lbl0, lbl1)} icons={icons!r}')


ROSTER = (test_crt_collapse_tear_corner_convergence_and_menu_bus,
          test_tactical_gate_pass_pitch_ladder_terrain_and_gimbal_osd,
          test_foc_scope_balance_scope_tape_deck_and_semiotics)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
