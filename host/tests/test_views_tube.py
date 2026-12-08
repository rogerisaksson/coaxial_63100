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


ROSTER = (test_the_tube_switches_on_over_the_shell, test_the_tube_switches_off_from_the_last_frame,
          test_a_frame_is_written_as_the_crt_lays_it, test_asian_locales_and_wide_hud_alignment)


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
