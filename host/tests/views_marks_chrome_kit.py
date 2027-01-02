"""A page's chrome: its footer's keys, its lights and marks, its sparkline (test_views_marks)."""


def _spans(shown):
    """A shown text's styled spans, none where what is shown is no text."""
    return getattr(shown, 'spans', ())


def test_console_chrome_feedback_osd_and_sparkline(report):
    """Footer key flash, ^P help line, Tab sync, menu LEDs, boot capsule, HUD flash, OSD, REC diode, sparkline, pips."""
    import io
    from rich.console import Console
    from rich.text import Text
    from coaxial.graphics import onboard
    from machine.aircraft import grounds
    from terminal import menu_roster, warmup
    from terminal.ui import bindings, crt_fx, phosphor, rate, recorder, scroll, stage, taskbar

    was_ux = dict(bindings.UX)
    try:
        phosphor.reset_transient()
        pad = bindings.page((('VIEW', 'C', 'gimbal', (('C', 'GIMBAL'),), {'c': bindings.did(lambda _s: None)}),))
        bindings.act_on(pad, ['c'], {}, now=100.0)
        bar_lit = taskbar.footer(pad['bar'], now=100.05)
        bar_dim = taskbar.footer(pad['bar'], now=101.0)
        con = Console(file=io.StringIO(), force_terminal=True, width=100, height=12, theme=stage.THEME)
        with con.capture() as c_lit:
            con.print(bar_lit, end='')
        with con.capture() as c_dim:
            con.print(bar_dim, end='')
        help_grid, h_rows = taskbar.help_panel(pad['groups'], 1.0, width=100)
        with con.capture() as c_help:
            con.print(help_grid, end='')
        bindings.act_on(pad, ['\t'], {}, now=102.0)
        tab_sync = crt_fx.sync_roll_level(102.02)
        report.check('tactile footer key flash lights active key, ? help shows ^P tube, and Tab triggers CRT sync',
                     c_lit.get() != c_dim.get() and '^P' in c_help.get() and h_rows >= 4 and tab_sync > 0.5,
                     f'lit_diff={c_lit.get() != c_dim.get()} has_ctrlp={"^P" in c_help.get()} tab_sync={tab_sync:.2f}')

        rt, at = rate.Rate(), 0.0
        for late in (0.0,) * 20 + (0.05,) + (0.0,) * 20:
            at += 1.0 / 30.0 + late
            rt.tick(at, work_s=0.016, at=at)
        graph = rt.sparkline()
        report.check('the corner draws its frames as they come: a flat line, a late one standing out of it',
                     len(graph) == rate.SPARK_SAMPLES // 2 and len(set(graph)) == 2 and max(map(graph.count, set(graph))) == len(graph) - 1, graph)
        rt.ms, rt.fps = 16.0, 30.0
        lbl_ok, sty_ok = rt.label(), rt.style_name()
        rt.ms = 31.0
        sty_warn = rt.style_name()
        has_br = any(0x2801 <= ord(ch) <= 0x28FF for ch in lbl_ok)
        report.check('Rate says its graph and warns near 30 FPS budget',
                     has_br and sty_ok == 'rate' and sty_warn == 'rate.warn', f'lbl={lbl_ok!r} sty={(sty_ok, sty_warn)}')

        rec = {'rows': [0], 'began': 0.0}
        c_lo = recorder.corner(rec, 60, now=0.75)
        c_hi = recorder.corner(rec, 60, now=0.25)
        dot_lo = next(k for cp, k in c_lo.values() if cp == ord('\u25cf'))
        dot_hi = next(k for cp, k in c_hi.values() if cp == ord('\u25cf'))
        txt_rec = ''.join(chr(cp) for _pos, (cp, _k) in sorted(c_hi.items())).strip()
        report.check('recorder.corner pulses the REC diode at 1 Hz while preserving exact REC badge text',
                     dot_hi != dot_lo and txt_rec == '\u25cf REC \u2819 1', f'txt={txt_rec!r} eq={dot_hi == dot_lo}')

        import re
        from terminal.ui import chrome
        pips_txt = scroll.pip_column(1, 3, 6)
        con_c = Console(file=io.StringIO(), force_terminal=True, width=120, height=30, theme=stage.THEME)
        bp = chrome.Crt(chrome.Chrome(warmup.boot_panel('LINKING ROTORS', 0.5, 2.0, 10.0, width=120),
                                      'COAXIAL 63100', lock=True, tags=True, now=10.0))
        with con_c.capture() as c_bp:
            con_c.print(bp, end='')
        bp_lines = [re.sub(r'\x1b\[[0-9;]*m', '', ln) for ln in c_bp.get().splitlines()]
        bp_row = next((i for i, ln in enumerate(bp_lines) if 'MA/GN/ON' in ln), -1)
        bp_col = bp_lines[bp_row].find('MA/GN/ON') if bp_row >= 0 else -1
        bp_centered = 28 <= bp_col <= 56 and 8 <= bp_row <= 16
        stage.HUD_PREV.clear()
        p0 = stage.hud('TEST_FLASH', [('stage', 'HOVER')])
        p1 = stage.hud('TEST_FLASH', [('stage', 'FULL TILT')])
        flashed = any(sp.style == 'value.flash' for sp in _spans(p1.renderable))
        calm0 = not any(sp.style == 'value.flash' for sp in _spans(p0.renderable))
        rows_m = [t for t in menu_roster.roster(0).renderables if isinstance(t, Text) and t.plain.strip()]
        has_pick = (any(sp.style == 'menu.pick' for sp in rows_m[0].spans)
                    and rows_m[0].plain[:2] in menu_roster.SWEEP_BAR)
        onboard.reset_blur()
        g_osd = onboard.picture((0.0, 12.0, 0.0), (0.0, 0.25, 0.15), gate=None, field=grounds)
        osd_dots = sum(1 for row in g_osd for cp, _k in row if 0x2801 <= cp <= 0x28FF)
        report.check('scroll pips, centered MU/TH/UR boot capsule, HUD status flash, menu highlight, and gimbal OSD work cleanly',
                     pips_txt == '\u25ab\u25aa\u25aa\u25ab\u25ab\u25ab' and bp_centered
                     and calm0 and flashed and has_pick and osd_dots >= 4,
                     f'pips={pips_txt!r} bp={(bp_row, bp_col)} calm0={calm0} flashed={flashed} pick={has_pick} osd={osd_dots}')
    finally:
        bindings.UX.clear()
        bindings.UX.update(was_ux)
        phosphor.reset_transient()
        stage.HUD_PREV.clear()
