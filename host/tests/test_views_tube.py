"""The tube switched on over the shell and off from the last frame (`terminal.ui.tube`)."""
import io
import sys

from tools.dev.focus import chosen
from views_kit import Report

#: The screen the frames are drawn at, cells.
WIDTH, HEIGHT = 80, 24


def _white(row):
    """The cells of the beam's white in `row`."""
    return len(row.split('255;255;255m', 1)[-1].split('\x1b', 1)[0]) if '255;255;255m' in row else 0


def test_the_tube_switches_on_over_the_shell(report):
    """On: the shell's text kept, a white dot at its centre, drawn out to a line, the first frame
    unfolding from it over the shell, whole at the end."""
    from terminal.ui import tube
    shell = ['PS C:\\> .\\system_terminal.ps1'] + [''] * (HEIGHT - 1)
    lines = ['row %02d' % r for r in range(HEIGHT)]
    frame = tube._on_frame(shell, lines)
    dot, line, unfolding, whole = (frame(u, WIDTH, HEIGHT) for u in (tube.DOT / 2, (tube.DOT + tube.LINE) / 2,
                                                                     (tube.LINE + 1.0) / 2, 1.0))
    report.check('a dot, a line, the frame unfolding over the shell, whole at the end',
                 'system_terminal' in dot[0] and _white(dot[HEIGHT // 2]) < _white(line[HEIGHT // 2])
                 and 'system_terminal' in unfolding[0] and 0 < sum(r.startswith('row') for r in unfolding) < HEIGHT
                 and whole == lines, '%d rows unfolded' % sum(r.startswith('row') for r in unfolding))


def test_the_tube_switches_off_from_the_last_frame(report):
    """Off: the last frame whole at first, folded to a line, a dot, nothing; the shell back on the
    main screen, its cursor shown."""
    from terminal.ui import tube
    lines = ['row %02d' % r for r in range(HEIGHT)]
    frame = tube._off_frame(lines)
    first, folded, gone = (frame(u, WIDTH, HEIGHT) for u in (0.0, tube.FOLDED / 2, 1.0))
    real, sys.stdout = sys.stdout, io.StringIO()
    try:
        tube.off(lines)
        said = sys.stdout.getvalue()
    finally:
        sys.stdout = real
    report.check('the frame whole, then folded about its centre, then dark; the main screen back',
                 first == lines and sum(row.startswith('row') for row in folded) < HEIGHT
                 and not any(row.startswith('row') for row in gone) and said.endswith(tube.MAIN + tube.SHOW),
                 '%d rows folded' % sum(row.startswith('row') for row in folded))


def test_a_frame_is_written_as_the_crt_lays_it(report):
    """A curtain's frame (`stage._Tube`): its rows as the CRT lays them, written from the screen's top, a row a
    line, the width each - the cells rich's Live drew through its screen, two splits of the frame fewer."""
    import re
    from rich.console import Console
    from rich.live import Live
    from rich.text import Text
    from terminal.ui import chrome, stage
    frame = Text('\n'.join('row %02d' % r for r in range(HEIGHT)))

    def console(file):
        return Console(file=file, force_terminal=True, width=WIDTH, height=HEIGHT, color_system='truecolor',
                       legacy_windows=False)

    def rows(said):
        # escapes out, the CRT's snow and sweep (braille, by the clock) as the blanks they fell in
        cells = re.sub('[⠀-⣿]', ' ', re.sub(r'\x1b\[[0-9;?]*[A-Za-z]', '', said))
        return [row for row in cells.split('\n') if row.startswith('row')]
    ours, theirs = io.StringIO(), io.StringIO()
    with stage.curtain(console(ours)) as page:
        mark = len(ours.getvalue())
        page.update(frame, refresh=True)
        written = ours.getvalue()[mark:]
    with Live(console=console(theirs), screen=True, auto_refresh=False, transient=True) as live:
        mark = len(theirs.getvalue())
        live.update(chrome.Crt(frame), refresh=True)
        drawn = theirs.getvalue()[mark:]
    got, want = rows(written), rows(drawn)
    report.check("from the screen's top, a row a line, as rich's Live drew it",
                 written.startswith('\x1b[H') and len(got) == HEIGHT and all(len(r) == WIDTH for r in got)
                 and got == want, '%d rows, %d as wide as the screen, %d as rich drew them'
                 % (len(got), sum(len(r) == WIDTH for r in got), sum(a == b for a, b in zip(got, want))))

    # Fast compositor in Crt.lines must match Rich Layout cell-for-cell on frame_of + Marquee.
    import types
    from terminal.ui import bindings
    from terminal.ui.marquee import Marquee
    con_f = Console(file=io.StringIO(), force_terminal=True, width=110, height=28,
                    color_system='truecolor', legacy_windows=False, theme=stage.THEME, highlight=False)
    orig = types.SimpleNamespace(kind='sim', real=False, port='native://', label='Simulated')
    art = Marquee('\n'.join('\u28ff' * 60 for _ in range(18)), centred=True)
    lay = stage.frame_of(con_f, orig, 'QUAD ACRO FLYING', art, [stage.hud('TEST', [('k', 'v')])], bindings.BARE)
    fast = getattr(lay, '_crt_fast', None)
    opts = con_f.options.update(height=28)
    f_rows = chrome._compose_fast(con_f, opts, fast) if fast is not None else None
    s_rows = [chrome._Row(ln) for ln in con_f.render_lines(lay, opts, pad=True)]
    same_text = (f_rows is not None and len(f_rows) == len(s_rows) == 28 and all(
        re.sub(r'T\+\d\d:\d\d\.\d', 'T+XX:XX.X', ''.join(s.text for s in fr.segments()))
        == re.sub(r'T\+\d\d:\d\d\.\d', 'T+XX:XX.X', ''.join(s.text for s in sr.segments()))
        for fr, sr in zip(f_rows, s_rows)))
    report.check('CRT fast viewport compositor matches Rich Layout cell-for-cell', same_text)


def test_asian_locales_and_wide_hud_alignment(report):
    """Asian OS locales pick their country's script; non-Asian locales keep Japanese katakana;
    wide East Asian and combining South/SE Asian scripts keep every CRT row exact width."""
    import os
    import re
    from rich.cells import cell_len
    from rich.console import Console
    from rich.text import Text
    from coaxial.draw import dial
    from coaxial.graphics import approach
    from machine.rig import hud_locale
    from terminal import menu
    from terminal.ui import chrome, stage

    expected = (
        ('ko_KR.UTF-8', 'ko'), ('th-TH', 'th'), ('zh-CN', 'zh_hans'), ('zh-SG', 'zh_hans'),
        ('zh-TW', 'zh_hant'), ('zh-HK', 'zh_hant'), ('vi-VN', 'vi'), ('hi-IN', 'hi'),
        ('bn-BD', 'bn'), ('ta-LK', 'ta'), ('ne-NP', 'ne'), ('id-ID', 'id'), ('ms-MY', 'ms'),
        ('fil-PH', 'tl'), ('km-KH', 'km'), ('lo-LA', 'lo'), ('my-MM', 'my'), ('mn-MN', 'mn'),
        ('kk-KZ', 'kk'), ('uz-UZ', 'uz'), ('tr-TR', 'tr'), ('ka-GE', 'ka'), ('hy-AM', 'hy'),
        ('ar-SA', 'west'), ('ja-JP', 'ja'), ('sv-SE', 'ja'), ('en-US', 'ja'), ('C', 'ja'),
    )
    bad_map = [(tag, hud_locale.resolve_lang(tag), want) for tag, want in expected
               if hud_locale.resolve_lang(tag) != want]
    report.check('every Asian locale resolves to its native pack and non-Asian falls back to ja',
                 not bad_map, str(bad_map[:4]))

    ja_keys = set(hud_locale.pack('ja-JP')['pages'])
    bad_packs = []
    for lang in ('ja',) + tuple(hud_locale._LEXICONS):
        p = hud_locale._build_pack(lang)
        if set(p['pages']) != ja_keys or not p['locked'] or len(p['sub_names']) != 2:
            bad_packs.append(lang)
    report.check('every Asian pack covers all %d page titles and HUD terms' % len(ja_keys),
                 not bad_packs, str(bad_packs))

    sheared = []
    width_mismatch = []
    for lang in ('ja',) + tuple(hud_locale._LEXICONS):
        p = hud_locale._build_pack(lang)
        terms = [p['locked'], p['pitch'], p['bank'], p['gate'], p['marked'], *p['sub_names'],
                 *(x for v in p['pages'].values() for x in v)]
        for s in terms:
            if hud_locale.display_width(s) != cell_len(s):
                width_mismatch.append((lang, s, hud_locale.display_width(s), cell_len(s)))
    report.check('display_width matches rich cell_len for every term in every Asian pack',
                 not width_mismatch, str(width_mismatch[:4]))

    prev_env = os.environ.get('COAXIAL_LOCALE')
    try:
        tags = ('ko-KR', 'zh-CN', 'zh-TW', 'th-TH', 'hi-IN', 'bn-BD', 'ta-LK',
                'km-KH', 'lo-LA', 'my-MM', 'vi-VN', 'ja-JP')
        for tag in tags:
            os.environ['COAXIAL_LOCALE'] = tag
            for label, inner, title, w, h in (
                ('crt', Text('X'), 'THERMAL OBSERVER', 80, 20),
                ('menu', menu.roster(0), 'COAXIAL 63100', 110, 30),
                ('band', stage.band_of('THERMAL OBSERVER'), 'THERMAL OBSERVER', 100, 12),
            ):
                buf = io.StringIO()
                con = Console(file=buf, width=w, height=h, force_terminal=True,
                              color_system='truecolor', legacy_windows=False, theme=stage.THEME)
                con.print(chrome.Crt(chrome.Chrome(inner, title)), end='')
                lines = re.sub(r'\x1b\[[0-9;]*m', '', buf.getvalue()).splitlines()
                widths = {cell_len(line) for line in lines}
                if len(lines) != h or widths != {w}:
                    sheared.append((label + ':' + tag, len(lines), sorted(widths)))
            face = dial.render(45.0, 88, 34, field=420, kelvin=315.15)
            d_widths = {cell_len(line) for line in face.splitlines()}
            if d_widths != {88}:
                sheared.append(('dial:' + tag, sorted(d_widths)))
            grid = [[' '] * 90 for _ in range(24)]
            tone = [[None] * 90 for _ in range(24)]
            approach.hud(grid, tone, bytearray(90 * 24), 90, 24,
                         approach.flight(1.0), {'rows': 24.0, 'hrow': 12.0}, 1.0, 2, (7, 17, 25, 65), True)
            a_widths = {cell_len(''.join(row)) for row in grid}
            if a_widths != {90}:
                sheared.append(('approach:' + tag, sorted(a_widths)))
    finally:
        if prev_env is None:
            os.environ.pop('COAXIAL_LOCALE', None)
        else:
            os.environ['COAXIAL_LOCALE'] = prev_env
    report.check('wide and combining Asian scripts keep every Chrome/CRT, menu, dial and HUD row un-sheared',
                 not sheared, str(sheared[:6]))


def test_retrofuturism_phosphor_crt_suite(report):
    """Switchable phosphor profiles (Ctrl+P), CRT vignette/bloom, 2-frame Braille persistence,
    telemetry jolts, two-tone MA/GN/ON ticker, tube warm-up glow, and oscilloscope beam-head bloom."""
    import re
    from rich.cells import cell_len
    from rich.console import Console
    from rich.text import Text
    from terminal.ui import bindings, chrome, phosphor, stage, tube
    from terminal.views.quad import traces

    try:
        phosphor.reset_transient()
        chrome._TRAIL.clear()
        phosphor.set_profile('spinner')

        # Ctrl+P cycles phosphor profiles cleanly without touching SHARED.
        pad = bindings.page(())
        seen_profiles = []
        for _ in range(3):
            leaving, rest = bindings.act_on(pad, ['\x10'], {})
            seen_profiles.append((phosphor.profile(), leaving, rest))
        report.check('Ctrl+P cycles spinner -> nostromo -> amber -> spinner with zero leftover keys',
                     seen_profiles == [('nostromo', None, []), ('amber', None, []), ('spinner', None, [])],
                     str(seen_profiles))

        # Every phosphor profile + active alarm jolt + ticker preserves exact row cell widths.
        bad_rows = []
        for prof in phosphor.PROFILES:
            phosphor.reset_transient()
            chrome._TRAIL.clear()
            phosphor.set_profile(prof)
            phosphor.jolt(1.0, 'ALERT: AIRFRAME IMPACT // RESET', alarm=True)
            buf = io.StringIO()
            con = Console(file=buf, width=WIDTH, height=HEIGHT, force_terminal=True,
                          color_system='truecolor', legacy_windows=False, theme=stage.THEME)
            con.print(chrome.Crt(chrome.Chrome(Text('X \u28ff\u28ff\u28ff\u28ff\u28ff'), 'THERMAL OBSERVER')),
                      end='')
            raw = buf.getvalue()
            plain = re.sub(r'\x1b\[[0-9;]*m', '', raw).splitlines()
            widths = {cell_len(line) for line in plain}
            if len(plain) != HEIGHT or widths != {WIDTH}:
                bad_rows.append((prof, len(plain), sorted(widths)))
            if prof != 'spinner' and '\x1b[38;2;' not in raw:
                bad_rows.append((prof, 'missing truecolor phosphor grading'))
        report.check('all three phosphor profiles and active CRT jolts keep every row exact width',
                     not bad_rows, str(bad_rows))

        # 2-frame Braille persistence trail ghosts moving bright Braille into vacated blank cells.
        trail = phosphor.PhosphorTrail()
        f1 = [chrome._Row([chrome.Segment('\u28ff' + ' ' * 19,
                           chrome.Style(color=chrome.Color.from_rgb(220, 230, 240)))])
              for _ in range(4)]
        f2 = [chrome._Row([chrome.Segment(' ' * 20)]) for _ in range(4)]
        free1 = bytearray([1] * (6 * 22))
        trail.apply(f1, 10.0, free1, 22, 'spinner')
        free2 = bytearray([1] * (6 * 22))
        trail.apply(f2, 10.03, free2, 22, 'spinner')
        ghosted = 0 in f2[0].put and f2[0].put[0][0] == '\u28ff'
        report.check('PhosphorTrail paints 2-frame Braille afterglow into vacated blank cells',
                     ghosted, str(f2[0].put))

        # Flight telemetry transitions trigger jolts and two-tone MA/GN/ON ticker messages.
        phosphor.reset_transient()
        held = {}
        phosphor.track_flight(held, {'crashes': 0, 'lap': {'gate': 1}, 'air': {'kind': 'calm'}, 'stage': 'hover'},
                              rotors=[{'board_c': 40.0}], over=False)
        phosphor.track_flight(held, {'crashes': 1, 'lap': {'gate': 2}, 'air': {'kind': 'gusts', 'wind': (3, 0, 4)},
                                     'stage': 'dive', 'cells': {'left': 0.2, 'volts': 54.0}},
                              rotors=[{'board_c': 74.0}], over=True)
        amp, alarm = phosphor.jolt_level()
        prefix, body, _is_al = phosphor.ticker_parts()
        report.check('track_flight triggers CRT impact jolt and pure-ASCII MA/GN/ON teletype ticker',
                     amp > 0.2 and alarm and prefix.startswith(phosphor.TICKER_ID)
                     and bool(body) and (prefix + body).isascii(),
                     f'amp={amp:.2f} alarm={alarm} prefix={prefix!r} body={body!r}')

        # Tube cold-start warm-up ramps ANSI truecolor intensity and settles to exact lines at u=1.0.
        lit_lines = ['\x1b[38;2;200;160;120mrow %02d\x1b[0m' % r for r in range(HEIGHT)]
        warm_fn = tube._on_frame([''] * HEIGHT, lit_lines)
        mid = warm_fn((tube.LINE + 0.98) * 0.5, WIDTH, HEIGHT)
        done = warm_fn(1.0, WIDTH, HEIGHT)
        report.check('tube warm-up modulates ANSI RGB while unfolding and matches exact lines at u=1.0',
                     done == lit_lines and mid[HEIGHT // 2] != lit_lines[HEIGHT // 2]
                     and '\x1b[38;2;' in mid[HEIGHT // 2], mid[HEIGHT // 2])

        # Oscilloscope traces apply incandescent beam-head bloom at the newest rightmost column.
        tr = [(float(k), 0.5 + 0.2 * k, 61.0, 200.0 + 50.0 * k, 40.0 + k) for k in range(10)]
        h_lines = traces.heights(tr, 9.0, 38)
        joined = '\n'.join(h_lines)
        report.check('oscilloscope traces highlight newest live column with beam-head bloom',
                     traces.LEFT_HEAD in joined or traces.RIGHT_HEAD in joined, joined[:80])
    finally:
        phosphor.reset_transient()
        phosphor.set_profile('spinner')
        chrome._TRAIL.clear()


def test_nostromo_3d_reticle_overlays(report):
    """3D Nostromo world overlays (drop-line, wind streaks, horizon haze, gate corner reticle)
    render cleanly on flying crafts with both 5-tuple and 6-tuple gate specs."""
    import math
    from coaxial.graphics import engine, onboard, ornithopter, quadcopter, reticle, shapes
    from machine.aircraft import grounds

    gx, gy, gz, heading = grounds.GATES[2][:4]
    rad = math.radians(heading)
    fx, fz = math.sin(rad), math.cos(rad)
    at = (gx - 5.0 * fx, max(2.8, gy + 0.4), gz - 5.0 * fz)
    pose = {'at': at, 'turn': ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
            'vel': (5.0 * fx, 0.0, 5.0 * fz), 'h': at[1], 'controls': (0.4, 0.0, 0.0, 0.0)}
    cam_yaw = (math.degrees(math.atan2(fx, fz)) + 190.0) % 360.0
    m = shapes.view(cam_yaw, 8.0)
    centre = (at[0] + 1.5 * fx, at[1] - 0.4, at[2] + 1.5 * fz)
    fine = engine.fine(engine.camera(80, 28, 4.8, distance=22.0, zoom=1.0))

    h_props = reticle.horizon_band(m, fine)
    w_props = reticle.wind_streaks((4.0, 0.2, -3.0), 2.5, centre, 4.8, m, fine, vel=(6.0 * fx, 0.0, 6.0 * fz))
    v_only = reticle.wind_streaks(None, 2.5, centre, 4.8, m, fine, vel=(10.0 * fx, 0.0, 10.0 * fz))
    d0, _ = reticle.drop_line(at, m, fine, centre, 80, 28, clock=0.15)
    d1, _ = reticle.drop_line(at, m, fine, centre, 80, 28, clock=0.45)
    rises = len(d0) >= 3 and len(d1) >= 3 and (d0[2][0] != d1[2][0]).any()
    b_props, f_props, over = reticle.overlays(pose, m, fine, centre, 80, 28, 4.8, gate=2,
                                              field=grounds, wind=(4.0, 0.2, -3.0), clock=2.5)
    tags = ''.join(chr(cp) for (_r, _c), (cp, _k) in sorted((over or {}).items()))
    report.check('reticle.overlays produces horizon, wind/speed streaks, traveling normal wave, gate brackets',
                 bool(h_props) and bool(w_props) and bool(v_only) and rises
                 and len(b_props) >= 2 and len(f_props) >= 3 and 'M' in tags and 'G02' in tags,
                 f'h={len(h_props)} w={len(w_props)} v={len(v_only)} rises={rises} b={len(b_props)} f={len(f_props)} tags={tags!r}')

    # Onboard gimbal renders pure airspeed streaks (without ambient wind) when flying fast.
    g_still = onboard.picture(at, (rad, 0.0, 0.0), gate=2, field=grounds, vel=(0.0, 0.0, 0.0))
    g_fast = onboard.picture(at, (rad, 0.0, 0.0), gate=2, field=grounds, vel=(14.0 * fx, 0.0, 14.0 * fz))
    report.check('onboard gimbal renders pure airspeed streaks at flight speed',
                 g_fast != g_still and len(g_fast) == len(g_still),
                 f'still={len(g_still)} fast={len(g_fast)}')

    # GPU camera-shutter motion blur state & hardware pipeline verification.
    from coaxial.graphics import card, gpu, gpu_motion
    still_pose = dict(pose, at=at, vel=(0.0, 0.0, 0.0))
    fast_pose = dict(pose, at=(at[0] + 0.35 * fx, at[1] + 0.08, at[2] + 0.35 * fz),
                     vel=(10.5 * fx, 1.5, 10.5 * fz),
                     turn=((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)))
    m_pan = shapes.view(cam_yaw + 3.5, 8.0)
    cen1 = (centre[0] + 0.35 * fx, centre[1], centre[2] + 0.35 * fz)
    gpu_motion.reset_motion()
    cm0, (_mp0, _cp0, ws0) = gpu_motion.step_motion(still_pose, fine, m, centre, cam_yaw, 1.0, gate=2)
    cm1, (mp1, cp1, ws1) = gpu_motion.step_motion(fast_pose, fine, m_pan, cen1, cam_yaw + 3.5, 1.033, gate=2)
    # Camera cut (> CUT_DIST_M) must suppress shutter blur cleanly.
    cen_cut = (centre[0] + 12.0, centre[1], centre[2])
    cm_cut, (_mpc, _cpc, ws_cut) = gpu_motion.step_motion(fast_pose, fine, m_pan, cen_cut, cam_yaw + 3.5, 1.066, gate=2)
    report.check('gpu_motion.step_motion drives craft/world shutter on motion and suppresses camera cuts',
                 cm0 is None and ws0 == 0.0 and cm1 is not None and ws1 > 0.3
                 and cm_cut is None and ws_cut == 0.0,
                 f'ws0={ws0:.2f} ws1={ws1:.2f} cm1={cm1} ws_cut={ws_cut:.2f}')

    found_gpu = card.adapter()
    if found_gpu is not None:
        with gpu.LitRaster(found=found_gpu) as lr:
            wb = gpu_motion.world_blur_for(lr)
            assert wb is not None
            wp_still = wb.render(m_pan, cen1, m_pan, cen1, fine, 80, 28, gate=2, line_=False,
                                 field=grounds, shutter=0.0)
            wp_blur = wb.render(m_pan, cen1, mp1, cp1, fine, 80, 28, gate=2, line_=False,
                                field=grounds, shutter=ws1)
            rg0 = wb._res_cache[1] if wb._res_cache else None
            wb.render(m_pan, cen1, mp1, cp1, fine, 80, 28, gate=2, line_=False,
                      field=grounds, shutter=ws1)
            rg_reused = rg0 is not None and wb._res_cache is not None and wb._res_cache[1] is rg0
            dots_still = int(wp_still[0][0].sum()) if wp_still else 0
            dots_blur = int(wp_blur[0][0].sum()) if wp_blur else 0
            # Render quad end-to-end on GPU across 2 consecutive moving frames.
            gpu_motion.reset_motion()
            q_gpu0 = quadcopter.render(still_pose, [(0.2, 120.0, 35.0, 32.0, 28.0)] * 4, 72, 24,
                                       yaw=cam_yaw, pitch=14.0, reach=3.6, centre=centre,
                                       colour=True, lit=lr, gate=2, field=grounds, clock=4.0)
            q_gpu1 = quadcopter.render(fast_pose, [(0.8, 220.0, 35.0, 32.0, 28.0)] * 4, 72, 24,
                                       yaw=cam_yaw + 3.5, pitch=14.0, reach=3.6, centre=cen1,
                                       colour=True, lit=lr, gate=2, field=grounds, clock=4.033)
        report.check('GPU WorldBlur reuses cached bind group and renders fine true-color motion blur cleanly',
                     dots_still == 0 and dots_blur > 0 and rg_reused and len(q_gpu0) == 24 and len(q_gpu1) == 24,
                     f'dots_still={dots_still} dots_blur={dots_blur} rg_reused={rg_reused}')

    # Verify 6-tuple gate specs (size + height) work cleanly without unpacking errors.
    class _TallField:
        GATES = ((gx, gy, gz, heading, 3.0, 2.2),)
    g_props, g_over = reticle.gate_reticle(0, at, _TallField, m, fine, centre, 80, 28)
    report.check('gate_reticle supports 6-tuple (width, height) gate definitions',
                 bool(g_props) and bool(g_over), f'props={len(g_props)} over={len(g_over)}')

    # Render both ornithopter and quadcopter end-to-end with wind + clock + gate enabled.
    o_lines = ornithopter.render(pose, [(0.2, 120.0, 35.0, 32.0, 28.0)] * 2, 72, 24,
                                 yaw=cam_yaw, pitch=14.0, reach=4.8, centre=centre,
                                 colour=True, lit=None, gate=2, field=grounds,
                                 wind=(4.0, 0.2, -3.0), clock=2.5)
    q_lines = quadcopter.render(pose, [(0.2, 120.0, 35.0, 32.0, 28.0)] * 4, 72, 24,
                                yaw=cam_yaw, pitch=14.0, reach=4.8, centre=centre,
                                colour=True, lit=None, gate=2, field=grounds,
                                wind=(4.0, 0.2, -3.0), clock=2.5)
    report.check('ornithopter and quadcopter render cleanly with Nostromo 3D overlays active',
                 len(o_lines) == 24 and len(q_lines) == 24,
                 f'o={len(o_lines)} q={len(q_lines)}')


ROSTER = (test_the_tube_switches_on_over_the_shell, test_the_tube_switches_off_from_the_last_frame,
          test_a_frame_is_written_as_the_crt_lays_it, test_asian_locales_and_wide_hud_alignment,
          test_retrofuturism_phosphor_crt_suite, test_nostromo_3d_reticle_overlays)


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
