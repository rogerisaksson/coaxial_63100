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
        off_fn = tube.off_frame(lines)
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
        rows = [chrome.Row([Segment(' ' * 40)]) for _ in range(16)]
        rows[1] = chrome.Row([Segment('  ', None), Segment('XX', hot), Segment(' ' * 36, None)])
        rows[8] = chrome.Row([Segment(' ' * 18, None), Segment('XX', hot), Segment(' ' * 20, None)])
        stride = 42
        free = bytearray([1] * (stride * 18))
        for r, c in ((1, 2), (1, 3), (8, 18), (8, 19)):
            free[(r + 1) * stride + 1 + c] = 0
        placed = crt_retro.apply_corner_convergence(rows, free, stride, 'spinner')
        report.check('corner chromatic convergence bleeds strictly in outer corners and ignores screen center',
                     placed == 2 and bool(rows[1].put) and not rows[8].put,
                     f'placed={placed} r1={sorted(rows[1].put)} r8={sorted(rows[8].put)}')

        menu_rows = [chrome.Row([Segment(' ' * 48)]) for _ in range(14)]
        bus_n = crt_retro.apply_menu_bus(menu_rows, 2.3, chrome.put, 'spinner')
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

    was_active = recorder.ACTIVE[0]
    try:
        rec = recorder.started('quad', ('t',))
        recorder.added(rec, [[0.1], [0.2], [0.3]])
        lbl0 = recorder.tape_label(now=0.0)
        lbl1 = recorder.tape_label(now=0.25)
        strip = crt_retro.header_strip(now=0.25)
        recorder.ACTIVE[0] = None
        idle_lbl = recorder.tape_label(now=0.25)
    finally:
        recorder.ACTIVE[0] = was_active
    icons = crt_retro.pack_icon(0.65) + crt_retro.soa_icon(0.95, True, False) + crt_retro.bus_icon(55.0, 52.0)
    report.check('cassette tape deck animates in header while recording and semiotic icons stay single-cell',
                 'TAPE 0003' in lbl0 and lbl0 != lbl1 and 'TAPE 0003' in strip.plain and not idle_lbl
                 and marquee.HAS_WIDE(icons) is None and marquee.HAS_WIDE(lbl0) is None,
                 f'lbl={(lbl0, lbl1)} icons={icons!r}')


def test_menu_tab_hint_blink_and_all_column_decode(report):
    """Main menu blinks the collapsed TAB side-panel button 4 times and decodes all 4 columns on pick."""
    from rich.cells import cell_len
    from rich.console import Console
    from terminal.ui import bindings, chrome_row, stage, taskbar

    was_col = bindings.UX['column']
    was_flash = bindings.UX['flash']
    try:
        bindings.UX['column'] = False
        bindings.UX['flash'] = ('', -10.0)
        t0 = 200.0
        taskbar.hint_tab(t0)
        before = taskbar.tab_hint_lit(t0 + 0.1)
        lit0 = taskbar.tab_hint_lit(t0 + taskbar.HINT_DELAY_S + 0.10)
        off0 = taskbar.tab_hint_lit(t0 + taskbar.HINT_DELAY_S + 0.50)
        lit3 = taskbar.tab_hint_lit(t0 + taskbar.HINT_DELAY_S + 3 * taskbar.HINT_PERIOD_S + 0.10)
        done = taskbar.tab_hint_lit(t0 + taskbar.HINT_DELAY_S + 4 * taskbar.HINT_PERIOD_S + 0.10)
        con = Console(file=io.StringIO(), force_terminal=True, width=90, height=24,
                      color_system='truecolor', legacy_windows=False, theme=stage.THEME)
        taskbar.hint_tab(t0)
        t_lit = t0 + taskbar.HINT_DELAY_S + 0.10
        rail_lit = taskbar.rail().row_specs(con, 16, now=t_lit)
        lit_sty = con.get_style('keys.lit')
        rail_glows = any(seg.style == lit_sty for segs, _tx, _bg in rail_lit for seg in segs)
        ftr_lit = taskbar.footer(bindings.BARE['bar'], width=90, now=t_lit)
        ftr_key = getattr(ftr_lit, '_fast_key', ('', 0, ''))[2]
        bindings.UX['column'] = True
        stopped = not taskbar.tab_hint_lit(t_lit)
        report.check('TAB hint blinks 4 times on both rail tab and footer, then stops or yields when column opens',
                     not before and lit0 and not off0 and lit3 and not done
                     and rail_glows and ftr_key == 'TAB' and stopped,
                     f'seq={(before, lit0, off0, lit3, done)} rail={rail_glows} ftr={ftr_key!r} stop={stopped}')
    finally:
        bindings.UX['column'] = was_col
        bindings.UX['flash'] = was_flash
        taskbar.HINT['at'] = -10.0

    # 4-column teletype decode keeps fixed column widths during animation (no LED dot) and settles cleanly.
    r_mid = chrome_row.teletype_pick('\u2847 ', 'D', 'QUAD ACRO FLYING', 20,
                                     '\u30af\u30a2\u30c3\u30c9 \u30a2\u30af\u30ed', 12,
                                     'FOUR ROTORS, FULL TILT', age=0.09, now=10.09)
    r_end = chrome_row.teletype_pick('\u2847 ', 'D', 'QUAD ACRO FLYING', 20,
                                     '\u30af\u30a2\u30c3\u30c9 \u30a2\u30af\u30ed', 12,
                                     'FOUR ROTORS, FULL TILT', age=0.60, now=10.60)
    # Fixed column offsets before desc must match identically while decoding vs settled (zero jitter).
    pre_mid = cell_len(r_mid.plain[:r_mid.plain.find('  ', 25) + 2]) if len(r_mid.plain) > 25 else 0
    settled_ok = ('QUAD ACRO FLYING' in r_end.plain and '\u30af\u30a2\u30c3\u30c9' in r_end.plain
                  and 'FOUR ROTORS, FULL TILT' in r_end.plain and '\u25cf' not in r_end.plain
                  and '\u25cb' not in r_end.plain)
    decoding_ok = ('_' in r_mid.plain and 'QUAD ACRO FLYING' not in r_mid.plain
                   and 'FOUR ROTORS, FULL TILT' not in r_mid.plain and pre_mid > 0)
    report.check('4-column menu teletype decode animates all columns without LED dot and locks cleanly onto full labels',
                 decoding_ok and settled_ok, f'mid={r_mid.plain!r} end={r_end.plain!r}')


def test_docked_foc_panel_and_braille_o_radar(report):
    """Docked Tektronix FOC scope sits below gimbal with F toggle; radar draws hollow Braille 'o' gates with course zoom."""
    from coaxial.graphics import avionics, avionics_retro, foc_panel, shapes
    from machine.aircraft import airfield, grounds, pull
    from terminal.views import show_quad
    from terminal.views.quad import keys as craft_keys

    foc_panel.reset_wave()
    rotors = [
        {'w': 430.0, 'angle': 0.5, 'amps': 38.0},
        {'w': -420.0, 'angle': 2.1, 'amps': 68.0},
    ]
    frame = {'at': (0.0, 2.5, 0.0), 'vel': (0.0, 0.0, 9.0), 'turn': shapes.turn_about('z', 0.0)}
    held = {'carried': True, 'foc': True, 'radar': True, 'horizon': False, 'recording': None}
    gimbal_only = show_quad.carried(frame, (0.0, 0.0, 0.0), 1, True, 110, 32, grounds, clock=1.0)
    gimbal_bot = max(r for r, _c in gimbal_only)
    foc_under = foc_panel.docked(rotors, ('PROP', 'VECT'), 110, 32, i_max=pull.I_MAX, clock=1.0,
                                 taken=gimbal_only, i_wep=pull.I_WEP)
    foc_top = foc_panel.docked(rotors, ('PROP', 'VECT'), 110, 32, i_max=pull.I_MAX, clock=1.1,
                               taken={}, i_wep=pull.I_WEP)
    under_txt = ''.join(chr(foc_under[k][0]) for k in sorted(foc_under))
    craft_keys.PAD['keys']['f'](held, 'f', 1.0)
    f_off = held['foc']
    craft_keys.PAD['keys']['F'](held, 'F', 2.0)
    ins_off = avionics_retro.craft_inset(
        frame, (0.0, 0.0, 0.0), 180.0, 16.0, 1, True, 110, height=32, field=grounds, clock=1.2,
        held=dict(held, foc=False), carried_fn=show_quad.carried, radar_fn=avionics.gate_radar, corner_fn=lambda _r, _w: {},
        rotors=rotors, labels=('PROP', 'VECT'), i_max=pull.I_MAX, i_wep=pull.I_WEP)
    ins_off_txt = ''.join(chr(ins_off[k][0]) for k in sorted(ins_off))
    report.check('docked Tektronix FOC panel sits flush under gimbal, moves up when gimbal hidden, and toggles with F',
                 bool(foc_under) and min(r for r, _c in foc_under) == gimbal_bot + 1
                 and not (set(foc_under) & set(gimbal_only))
                 and min(r for r, _c in foc_top) == 0 and 'TEK-FOC' in under_txt and 'F:FOC' in under_txt
                 and 'PROP' in under_txt and 'WEP' in under_txt
                 and f_off is False and held['foc'] is True and 'TEK-FOC' not in ins_off_txt,
                 f'g_bot={gimbal_bot} under_top={min(r for r, _c in foc_under) if foc_under else -1}')

    r_quad = avionics.radar_range(grounds.GATES)
    r_aero = avionics.radar_range(airfield.GATES)
    g1 = grounds.GATES[1]
    rad_q = avionics.gate_radar((float(g1[0]), 2.0, float(g1[2]) - 6.0), 180.0, 110, 32, 1, grounds, clock=0.0)
    a1 = airfield.GATES[1]
    rad_a = avionics.gate_radar((float(a1[0]) - 10.0, 3.0, float(a1[2]) - 10.0), 220.0, 110, 32, 1, airfield, clock=0.0)
    q_txt = ''.join(chr(rad_q[k][0]) for k in sorted(rad_q))
    a_txt = ''.join(chr(rad_a[k][0]) for k in sorted(rad_a))
    # Active next-gate hollow Braille 'O' sets 8 ring dots in RADAR_NEXT_INK around a hollow center.
    next_pk = avionics.packed(avionics.RADAR_NEXT_INK, avionics.RADAR_BG)
    next_dots = sum(bin(cp - 0x2800).count('1') for cp, pk in rad_q.values()
                    if pk == next_pk and 0x2801 <= cp <= 0x28FF)
    report.check('radar adapts range between grounds and airfield and draws hollow Braille O gate rings',
                 18.0 <= r_quad <= 24.0 and 35.0 <= r_aero <= 70.0 and r_aero > 1.75 * r_quad
                 and ('RADAR %.0fM' % r_quad) in q_txt and ('RADAR %.0fM' % r_aero) in a_txt
                 and next_dots >= 6,
                 f'r_quad={r_quad:.1f} r_aero={r_aero:.1f} next_dots={next_dots}')

    # Slalom pylons on airfield (G3..G7) draw horizontally mirrored '[' / ']' pass brackets even in steep weave turns.
    p_dirs_a = avionics.pylon_dirs(airfield)
    p_dirs_q = avionics.pylon_dirs(grounds)
    p3, p4 = airfield.GATES[3], airfield.GATES[4]

    def _has_bracket(rad, sign):
        pts_xy = set()
        r0 = min(r for r, _c in rad) + 1
        c0 = min(c for _r, c in rad) + 1
        bit_xy = ((0, 0, 0x01), (0, 1, 0x02), (0, 2, 0x04), (1, 0, 0x08),
                  (1, 1, 0x10), (1, 2, 0x20), (0, 3, 0x40), (1, 3, 0x80))
        for (r, c), (cp, pk) in rad.items():
            if pk == next_pk and 0x2801 <= cp <= 0x28FF:
                b = cp - 0x2800
                for dx, dy, mask in bit_xy:
                    if b & mask:
                        pts_xy.add(((c - c0) * 2 + dx, (r - r0) * 4 + dy))
        return any(
            {(x, y - 1), (x, y), (x, y + 1), (x + sign, y - 1), (x + 2 * sign, y - 1),
             (x + sign, y + 1), (x + 2 * sign, y + 1)} <= pts_xy
            and (x + sign, y) not in pts_xy
            for x, y in pts_xy
        )

    rad_p3 = avionics.gate_radar((float(p3[0]) + 14.0, 4.0, float(p3[2]) + 12.0), 50.0, 110, 32, 3, airfield, clock=0.5)
    rad_p3s = avionics.gate_radar((float(p3[0]) + 2.0, 4.0, float(p3[2]) + 18.0), 5.0, 110, 32, 3, airfield, clock=0.5)
    rad_p4 = avionics.gate_radar((float(p4[0]) + 14.0, 4.0, float(p4[2]) + 12.0), 50.0, 110, 32, 4, airfield, clock=0.5)
    rad_p4s = avionics.gate_radar((float(p4[0]) + 22.0, 4.0, float(p4[2]) + 2.0), 95.0, 110, 32, 4, airfield, clock=0.5)
    open_right = _has_bracket(rad_p3, 1) and _has_bracket(rad_p3s, 1)
    open_left = _has_bracket(rad_p4, -1) and _has_bracket(rad_p4s, -1)
    dot34 = p_dirs_a[3][0] * p_dirs_a[4][0] + p_dirs_a[3][1] * p_dirs_a[4][1]
    dot35 = p_dirs_a[3][0] * p_dirs_a[5][0] + p_dirs_a[3][1] * p_dirs_a[5][1]
    report.check('airfield slalom pylons mirror open-bracket pass direction left vs right even at steep weave yaw',
                 set(p_dirs_a) == {3, 4, 5, 6, 7} and not p_dirs_q and dot34 < -0.9 and dot35 > 0.9
                 and open_right and open_left,
                 f'dirs={sorted(p_dirs_a)} open_r={open_right} open_l={open_left}')


def test_the_vu_says_its_held_peak(report):
    """A VU's note says the reading and its drag pointer's held peak in one unit (`vu_meter`'s told): the drives' W
    or KW, braking signed; the peak held as the needle falls back."""
    from coaxial.graphics import retro_meters as rm
    said = [rm.watts_said(w, 8000.0, peak) for w, peak in ((845.0, 950.0), (2600.0, 9800.0), (-300.0, 9800.0))]
    rm.reset_meters()
    notes = []
    for k, frac in enumerate([0.9] * 20 + [0.2] * 10):
        cells = rm.vu_meter(frac, 120, 40, clock=k / 30.0, channel='peak', told=lambda peak: 'PK%.2f' % peak)
        bottom = max(r for r, _c in cells)
        notes.append(''.join(chr(ch) for (r, _c), (ch, _ink) in sorted(cells.items()) if r == bottom))
    held = [float(n.split('PK')[1].split()[0]) for n in notes]
    report.check('the note now/peak, KW from a thousand, braking signed; the peak held as the needle falls',
                 said == ['845/950W', '2.60/9.80KW', '-0.30/9.80KW'] and held[-1] == max(held) and held[-1] > 0.8,
                 (said, held[-3:]))


def test_chrome_and_panels_clear_fps(report):
    """`panels_of` keeps the FPS meter clear of inner panels, `dress` reserves corner width against
    lock brackets, and `sto.note` records view-fed gate state."""
    import io
    import types
    from rich.console import Console
    from rich.segment import Segment
    from terminal.ui import bindings, chrome_dress, chrome_row, rate, stage, sto

    con = Console(file=io.StringIO(), force_terminal=True, width=120, height=36,
                  color_system='truecolor', theme=stage.THEME, highlight=False, legacy_windows=False)
    for t in (10.0, 10.033):
        rate.rate_of(con).tick(t, work_s=0.012, at=t + 0.033)
    orig = types.SimpleNamespace(kind='sim', real=False, port='native://', label='Simulated')
    lay = stage.panels_of(con, orig, 'GATE DRIVERS',
                          [[stage.hud('STAGE', [('m', 'idle')]), stage.hud('GATES', [('U', 'off')])]],
                          bindings.BARE)
    out = ''.join(s.text for s in con.render(lay, con.options.update(height=36))).splitlines()
    fi, si = next((i for i, l in enumerate(out) if 'fps' in l), -1), next((i for i, l in enumerate(out) if 'STAGE' in l), -1)
    p_ok = 0 <= fi < si and all("'top'" not in l and "'bot'" not in l for l in out)

    rows = [chrome_row.Row([Segment(' ' * 80)]) for _ in range(12)]
    for k in (1, 10):
        rows[k] = chrome_row.Row([Segment(' ' * 12 + 'X' * 40 + ' ' * 28)])
    chrome_dress.dress(rows, 'ROTOR OBSERVER', True, 0.0, reserve=24)
    r0 = ''.join(s.text for s in rows[0].segments())
    r_ok = '\u250c' not in r0 and 'SPN' in r0

    prev = dict(sto.SEEN)
    try:
        sto.note({'nfault': True, 'afe_on': True, 'vgate_mv': 15000})
        s_ok = sto.SEEN['state'] is not None and sto.SEEN['fed_at'] > 0.0
    finally:
        sto.SEEN.update(prev)
    report.check('panels/chrome clear FPS meter and sto.note stamps view-fed state',
                 p_ok and r_ok and s_ok, (p_ok, r_ok, s_ok))


ROSTER = (test_crt_collapse_tear_corner_convergence_and_menu_bus,
          test_tactical_gate_pass_pitch_ladder_terrain_and_gimbal_osd,
          test_foc_scope_balance_scope_tape_deck_and_semiotics,
          test_menu_tab_hint_blink_and_all_column_decode,
          test_docked_foc_panel_and_braille_o_radar, test_the_vu_says_its_held_peak,
          test_chrome_and_panels_clear_fps)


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
