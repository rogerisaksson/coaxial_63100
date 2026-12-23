"""The tube's frames written from flat cell planes in C against the Python twin.

Checks `terminal.ui.tty_plane` and `tools.cores.raster_tty` against `chrome.graded` and
`tty_out.encode_rows`."""
import sys

from tools.dev.focus import chosen
from tools.dev.job_limit import bounded
from views_kit import Report

#: A terminal that stops reading (`test_a_terminal_that_stops_reading_holds_no_frame_loop`): how long after its hold
#: began the keys write and the hold ends, s, the hold no sooner than the keys' write returned; how long by hand the
#: held write waits for its gate, s - in a relay's job what is left of its limit (`job_limit.bounded`).
KEYS_AT_S, HOLD_S, GATE_S = 0.25, 0.5, 5.0


def test_a_frame_is_written_from_its_cell_planes(report):
    """The tube's frame from its cell planes in C (`tty_plane`): the Python twin's bytes where no two styles share
    an SGR, the twin's screen after each diff - a wide row's and a link's sent by the twin -, a resized window
    sent whole, in fewer characters and a third of the twin's time at the most."""
    import io
    import random
    import re
    import time
    from rich.cells import cell_len
    from rich.color import Color
    from rich.console import Console
    from rich.segment import Segment
    from rich.style import Style
    from machine.rig import ansi
    from terminal.ui import chrome, chrome_row, tty_out, tty_plane
    rng = random.Random(11)
    told = re.compile(r'\x1b\[(\d+);(\d+)H|\x1b\[H|\x1b\[([0-9;]*)m|\x1b\]8;[^\x1b]*\x1b\\|(\n)|(.)', re.S)
    inks = [None] + [Style(color=Color.from_rgb(16 * k + 7, 250 - 9 * k, 40 + 11 * k), bold=k % 4 == 1,
                           bgcolor=(None, Color.from_rgb(9, 20, k))[k % 3 == 0]) for k in range(14)]
    linked = Style(color=Color.from_rgb(1, 2, 3), link='file:///plane')

    def row(w, odd=None):
        segs, at = [], 0
        while at < w:
            n = min(w - at, rng.randrange(1, 9))
            segs.append(Segment(''.join(rng.choice(' \u2800\u28ff\u2502ab') for _ in range(n)), rng.choice(inks)))
            at += n
        made = chrome_row.Row([Segment('\u5b57' + 'x' * (w - 2), inks[2])] if odd == 'wide' else
                               [Segment(segs[0].text, linked)] + segs[1:] if odd == 'link' else segs)
        for _ in range(rng.randrange(4)):
            made.put[rng.randrange(w)] = (chr(0x2800 + rng.randrange(256)), rng.choice(inks))
        return made

    def shown(payload, screen):
        """`payload` on `screen` (rows of (char, fg, bg) cells) as a terminal shows it: a wide character over two
        cells, a link's escapes none."""
        r = c = 0
        fg, bg = ansi.PLAIN, None
        for m in told.finditer(payload):
            if m.group(1) or m.group(0) == '\x1b[H':
                r, c = (int(m.group(1)) - 1, int(m.group(2)) - 1) if m.group(1) else (0, 0)
            elif m.group(3) is not None:
                codes, j = [int(x) for x in m.group(3).split(';') if x] or [0], 0
                while j < len(codes):
                    fg, bg, took_ = ansi.step(codes, j, fg, bg)
                    j += took_
            elif m.group(4):
                r, c = r + 1, 0
            elif m.group(5):
                for ch in (m.group(5), '')[:cell_len(m.group(5))]:
                    screen[r][c], c = (ch, fg, bg), c + 1
        return screen

    def con(w, h):
        return Console(file=io.StringIO(), force_terminal=True, width=w, height=h, color_system='truecolor',
                       legacy_windows=False)
    plane, w, h = tty_plane.Plane(), 60, 16
    rows = [row(w) for _ in range(h)]
    whole = plane.frame(con(w, h), rows, None, False)
    report.check("a frame whole is the twin's, byte for byte",
                 whole.decode() == tty_out.encode_rows(con(w, h), chrome.graded(rows, None))[0], len(whole))
    rows[3], rows[9], same, sent = row(w, 'wide'), row(w, 'link'), True, [0, 0]
    blank, twin = (lambda: [[(' ', ansi.PLAIN, None)] * w for _ in range(h)]), None
    screen = shown(plane.frame(con(w, h), rows, 'nostromo', False).decode(), blank())
    for _ in range(20):
        for r in rng.sample(range(h), 4):
            rows[r] = row(w, ('wide', 'link', None, None)[r % 4])
        payload = plane.frame(con(w, h), rows, 'nostromo', True).decode()
        full, strs = tty_out.encode_rows(con(w, h), chrome.graded(rows, 'nostromo'), prev_rows=twin, diff=bool(twin))
        same = same and shown(payload, screen) == shown(tty_out.CURSOR_HOME + '\n'.join(strs), blank())
        sent, twin = [sent[0] + len(payload), sent[1] + len(full)], strs
    report.check("each diff leaves the twin's screen, cell and colour, a wide and a link row the twin's", same,
                 sent)
    report.check('fewer characters than the twin', sent[0] < sent[1], sent)
    report.check('a resized window is sent whole', plane.frame(con(w - 7, h - 3), [row(w - 7) for _ in range(h - 3)],
                                                               'nostromo', True).startswith(b'\x1b[H'))
    rows, took = [row(260) for _ in range(70)], [[], []]
    strs = tty_out.encode_rows(con(260, 70), chrome.graded(rows, 'nostromo'))[1]
    plane.frame(con(260, 70), rows, 'nostromo', False)
    for _ in range(5):
        began = time.perf_counter()
        plane.frame(con(260, 70), rows, 'nostromo', True)
        took[0].append(time.perf_counter() - began)
        began = time.perf_counter()
        tty_out.encode_rows(con(260, 70), chrome.graded(rows, 'nostromo'), prev_rows=strs, diff=True)
        took[1].append(time.perf_counter() - began)
    report.check("a frame in a third of the twin's time at the most", 3 * min(took[0]) < min(took[1]),
                 [round(min(t) * 1e3, 2) for t in took])


def test_a_terminal_that_stops_reading_holds_no_frame_loop(report):
    """`tty_out.Writer`: while the terminal takes no more - a frame's write held 0.5 s - the loop draws no frame and
    keeps its own beat, its keys read; the terminal reading again, the frames go on, each written whole and in order;
    what the keys write meanwhile (`tty_out.written`) waits for no frame - it returns with the frame still held - and
    goes out after it. The hold and the keys' write are timed from the hold's start: timed from the test's, a view
    slow to its second frame - a loaded runner's - had the keys write before the hold and the hold cut short; the
    hold ends once the keys' write returned, never before. The beat is the loop's own, its beats told by its tick:
    counted as fewer than 25 frames of 30, a loop beating slower than 83 ms could not show it."""
    import io
    import statistics
    import threading
    import time
    from rich.console import Console
    from rich.text import Text
    from terminal.ui import screen, stage, tty_out
    gate, writes, said, beats = threading.Event(), [], {}, []

    class Stalled(io.StringIO):
        """A terminal that stops reading at its second frame till `gate` opens."""

        def write(self, s):
            if s.startswith(tty_out.CURSOR_HOME) and _frames() == 1:
                said['held'] = time.perf_counter()
                _timed(KEYS_AT_S, keys_write)
                gate.wait(bounded(GATE_S))
            writes.append((time.perf_counter(), s))
            return len(s)

        def isatty(self):
            return True

    def _frames():
        return sum(w.startswith(tty_out.CURSOR_HOME) for _t, w in writes)

    def _timed(at, then):
        timer = threading.Timer(at, then)
        timer.daemon = True                 # fired by the time the gate opens; none outlives the test
        timer.start()

    def keys_write():
        began = time.perf_counter()
        tty_out.written('\x1b[0m')
        # returned while the held frame is still unwritten: it waited for none; then the hold's rest, the gate after
        said.update(took=time.perf_counter() - began, waited='\x1b[0m' in tty_out.LATER, unwritten=_frames() == 1)
        _timed(max(0.0, said['held'] + HOLD_S - time.perf_counter()), gate.set)
    con = Console(file=Stalled(), force_terminal=True, width=80, height=20, color_system='truecolor',
                  theme=stage.THEME, highlight=False, legacy_windows=False)
    drawn = []

    def draw():
        drawn.append(time.perf_counter())
        return Text('frame %d' % len(drawn))
    screen.run_view(con, False, 1.0 / 30.0, 30, draw, scroll_keys=False, tick=lambda: beats.append(time.perf_counter()))
    frames = [(t, s) for t, s in writes if s.startswith(tty_out.CURSOR_HOME) and len(s) > 100]
    began, opened = said['held'], frames[1][0]
    held = [t for t in drawn[2:] if t < opened - 1.0 / 30.0]
    numbers = [int(s.split('frame ')[1].split()[0]) for _t, s in frames]
    # Half the beats the hold's length holds at the loop's beat outside it at the least: a loop the terminal held beats
    # once in it at most, and the loop's idle waits run over by a few (57 ms in it, 46.9 outside, on arm64 Windows).
    kept = [t for t in beats if began < t < opened]
    beat = statistics.median(b - a for a, b in zip(beats, beats[1:]) if not began < b < opened)
    report.check('none drawn while the terminal took none but the one waiting for it, the beats kept: fewer frames '
                 'than beats', len(held) <= 1 and len(kept) >= 0.5 * (opened - began) / beat,
                 '%d drawn while held, %d of %d frames drawn, %d beats in the %.0f ms hold at the loop\'s %.1f ms'
                 % (len(held), len(drawn), len(beats), len(kept), 1e3 * (opened - began), 1e3 * beat))
    report.check('each frame written whole and in order',
                 all(s.count('\n') == 19 for _t, s in frames) and numbers == sorted(set(numbers)), numbers)
    report.check("the keys' write waited for no frame, held till it was written",
                 said.get('unwritten') and said.get('waited') and not tty_out.LATER, said)


def test_a_frame_lasts_whole_refreshes_of_the_screen(report):
    """A view's period laid on the screen's refresh (terminal.ui.refresh): 30 frames a second on a 144 Hz screen
    are 4.8 refreshes each, shown 5, 5, 5, 5 and 4 - a judder at an even rate; laid, 5 each. A screen whose refresh
    a whole number of periods already is keeps its period, an unknown refresh leaves it as asked, and a beat whose
    work outruns its period steps a whole refresh at a time."""
    import os
    from terminal.ui import refresh
    from terminal.ui.beat import Beat
    was = os.environ.get(refresh.ENV)
    laid = {}
    try:
        for hz in ('144', '60', '0'):
            os.environ[refresh.ENV] = hz
            refresh.interval.cache_clear()
            beat = Beat(refresh.laid(1.0 / 30.0))
            beat.works = [0.045] * 8
            laid[hz] = (refresh.laid(1.0 / 30.0), refresh.laid(0.08), beat.after(0.0))
    finally:
        os.environ.pop(refresh.ENV, None) if was is None else os.environ.__setitem__(refresh.ENV, was)
        refresh.interval.cache_clear()
    report.check('30 a second on 144 Hz: 5 refreshes a frame, the calm front page 12',
                 abs(laid['144'][0] - 5 / 144) < 1e-12 and abs(laid['144'][1] - 12 / 144) < 1e-12, laid['144'])
    report.check('on 60 Hz a thirtieth is 2 refreshes already: kept', abs(laid['60'][0] - 1 / 30) < 1e-12, laid['60'])
    report.check('a refresh not known: as asked', laid['0'][:2] == (1.0 / 30.0, 0.08), laid['0'])
    report.check('work past the period steps whole refreshes: 49 ms of work on 144 Hz is 8 of them',
                 abs(laid['144'][2] - 8 / 144) < 1e-12, laid['144'][2])


def test_a_row_is_read_in_c_as_its_twin_reads_it(report):
    """quick_tty.c's `tty_row` reads a rendered line as chrome_row.Row's own reading (`_read`) does, bit for bit -
    its segments past its controls, its text, each cell's background and its type -: rows rich renders of a panel,
    a table, kana, Braille and box drawing, and lines hand made at the reading's edges; a line with a character
    that may be wide (a dot, a square, kana beside a control) handed to the row's own reading."""
    from rich import box
    from rich.console import Console
    from rich.panel import Panel
    from rich.segment import ControlType, Segment
    from rich.style import Style
    from rich.table import Table
    from rich.text import Text
    from terminal.ui import chrome_row
    from tools.cores import raster_tty
    row = raster_tty.row()
    if row is None:
        report.skip('a row read in C as its twin reads it', 'quick is not built here')
        return
    console = Console(width=60, color_system='truecolor', force_terminal=True, legacy_windows=False)
    table = Table(box=box.SQUARE, style='on grey11')
    table.add_column('ﾚｰﾀﾞｰ', style='cyan on black')
    table.add_row(Text('\u28ff\u2840 ok', style='bold yellow on red'), )
    table.add_row(Text('\u25aa dot \u00b7 sq', style='green'))
    rendered = console.render_lines(Panel(table, title='ｺｱｷｼｬﾙ'), pad=True)
    bg, fg = Style(bgcolor='red'), Style(color='blue')
    made = [[Segment('ｺｱｷｼｬﾙ', fg), Segment(' x', bg)], [Segment('\u25aa \u00b7', fg)], [Segment('ｱ\tｲ', fg)],
            [Segment('\u28ff', bg), Segment('ﾛﾞ', None), Segment('\u2500', fg), Segment('ab\x01', bg)],
            [Segment('ｱ\x7f', fg)], [], [Segment('pre', fg), Segment('', None, [(ControlType.HOME,)]), Segment('post')]]
    apart, by_c = [], 0
    for line in list(rendered) + made:
        got = row(line)
        twin = chrome_row.Row.__new__(chrome_row.Row)
        twin._read(line)
        if got is None:
            continue
        by_c += 1
        segs, text, back = got
        if (text, bytes(back), type(back), [tuple(x) for x in segs], True) != (
                twin.text, bytes(twin.bg), type(twin.bg), [tuple(x) for x in twin.segs], twin.single):
            apart.append(repr(text))
    report.check('every line C reads, read as the row reads it', by_c >= len(rendered) and not apart,
                 (by_c, len(rendered) + len(made), apart[:3]))
    report.check('a line with a character that may be wide is the row\'s own',
                 [row(line) is None for line in made[1:3] + made[4:5]] == [True, True, True])


def test_a_laid_drawing_is_read_in_c_as_its_twin_reads_it(report):
    """quick_tty_runs.c's `tty_runs` reads a laid drawing's runs (marquee.laid_fast's: rows, row offsets, each run's
    start, end and colour key) into the very Segments marquee's own reading (`_read_runs`) makes - each run its
    row's text on its key's style, a key not kept yet asked of `_style_for_key` -: runs as the drawing sends them
    (lists), as numpy holds them (32 and 64 bits); a row of no run is the row whole, on no style."""
    import numpy as np
    from terminal.ui import marquee
    from tools.cores import raster_tty
    laid = raster_tty.runs()
    if laid is None:
        report.skip('a laid drawing read in C as its twin reads it', 'quick is not built here')
        return
    rows = ['\u28ff\u28ff ab \u2840', 'plain row', '', '\u28c0' * 40]
    runs = ([0, 3, 3, 3, 5], [0, 2, 6, 0, 20], [2, 6, 7, 20, 40],
            [0x10ff20, -1, (5 << 24) | 0x0000ff, 0x123456, (9 << 24) | 0xfedcba])
    marquee.KEY_STYLES.pop(0x123456, None)
    twin = marquee.read_runs(rows, *runs)
    read = {'lists': laid(rows, *runs, marquee.Segment, marquee.KEY_STYLES, marquee.style_for_key)}
    for bits in (np.int32, np.int64):
        read[np.dtype(bits).name] = laid(rows, *[np.array(r, bits) for r in runs], marquee.Segment,
                                         marquee.KEY_STYLES, marquee.style_for_key)
    report.check('the runs read in C are the twin\'s Segments, as lists and as numpy',
                 all(got == twin and all(type(s) is marquee.Segment for line in got for s in line)
                     for got in read.values()), {k: v == twin for k, v in read.items()})
    report.check('a row of no run is the row whole, on no style', twin[1] == [marquee.Segment('plain row', None)])


def _scanned(lines, put, prof, nxt, max_trail, scan):
    """`lines` read as chrome's rows (`put` the cells put on them first), their free cells as chrome lays them, and
    `scan` over them: (its dots, the rows' puts, the free cells, the trail)."""
    from terminal.ui import chrome_row
    rows = [chrome_row.Row(line) for line in lines]
    for (r, c), cell in put.items():
        rows[r].put[c] = cell
    width = len(rows[0].text)
    stride = width + 2
    free = bytearray(stride * (len(rows) + 2))
    for r, row in enumerate(rows):
        for c in range(width):
            free[(r + 1) * stride + 1 + c] = row.blank(c)
    trail = dict(nxt)
    placed = scan(rows, free, stride, prof, trail, max_trail)
    return placed, [dict(row.put) for row in rows], bytes(free), trail


def test_a_frame_is_scanned_in_c_as_its_twin_scans_it(report):
    """quick_crt.c's `crt_scan` lays a frame's phosphor as crt_fx's own scan (`_scan`) does, bit for bit - each cell
    of the next frame's trail, each dot of halation put and the free cell it takes, the dots it counts -: hot Braille
    (trail and halo) with blank ends, warm (trail alone), an alarm's background (halo alone), halfwidth kana, kana two
    cells wide (its clusters), cells put already, the trail's and the halation's most reached."""
    from rich.color import Color
    from rich.segment import Segment
    from rich.style import Style
    from terminal.ui import crt_fx
    from tools.cores import raster_tty
    if raster_tty.scan() is None:
        report.skip('a frame scanned in C as its twin scans it', 'quick is not built here')
        return
    hot, warm = Style(color=Color.from_rgb(240, 250, 240)), Style(color=Color.from_rgb(200, 180, 150))
    alarm, ink = Style(bgcolor=Color.from_rgb(220, 30, 30)), Style(color=Color.from_rgb(90, 90, 90))
    blank = [Segment(' ' * 40, None)]
    lines = [blank, [Segment('  ', None), Segment(' \u28ff\u2847 ', hot), Segment(' ' * 34, None)],
             [Segment('ab', None), Segment('\u28c0\u28c0', warm), Segment(' ' * 36, None)],
             [Segment('    ', None), Segment('ALARM', alarm), Segment(' ' * 31, None)],
             [Segment('  ', None), Segment('\uff7a\u28ff\u28ff', hot), Segment(' ' * 35, None)],
             [Segment('\u6f22', ink), Segment(' ', None), Segment('\u6f22\u28ff\u2801', hot), Segment(' ' * 33, None)],
             *([Segment(' ', None), *[x for _ in range(9) for x in (Segment('\u28ff', hot), Segment('   ', None))],
                Segment('   ', None)] for _ in range(8)), blank]
    put = {(1, 1): ('\u2800', None), (2, 5): ('x', ink), (3, 9): ('\u2800', alarm)}
    apart = []
    for prof in ('nostromo', 'spinner'):
        for nxt, most in (({}, 220), ({(0, 0): (1, (16, 16, 16), 0)}, 7), ({}, 1)):
            got = _scanned(lines, put, prof, nxt, most, crt_fx.scan_trail_and_halo)
            twin = _scanned(lines, put, prof, nxt, most, lambda rows, free, stride, prof_, trail, most_: crt_fx.scan_py(
                rows, free, stride, prof_, trail, most_, (len(trail) < most_, True, len(rows[0].text),
                                                          chr(0x2800 + crt_fx.HUG_LEFT_DOT),
                                                          chr(0x2800 + crt_fx.HUG_RIGHT_DOT))))
            if got != twin:
                apart.append((prof, most, got[0], twin[0], len(got[3]), len(twin[3])))
    whole = _scanned(lines, put, 'nostromo', {}, 220, crt_fx.scan_trail_and_halo)
    report.check('every frame C scans, scanned as its twin scans it', not apart, apart[:3])
    report.check('the halation\'s most is reached and the trail takes kana\'s clusters',
                 whole[0] == crt_fx.MAX_HALO and (5, 5) in whole[3] and (5, 6) in whole[3], (whole[0], len(whole[3])))


def test_a_late_frame_names_what_loads_the_machine(report):
    """A frame begun a refresh past its slot has the machine's load reported (`stalls`): its threads busy and the
    heaviest processes, each process's load read - this one's as it spins -; none where reports are off (a test's, the
    harness's), one at most every REPORT_S where on; the frame trace a line a call where COAXIAL_FRAME_TRACE names a
    file, none where it names none."""
    import json
    import os
    import tempfile
    import threading
    import time
    from terminal.ui import frame_trace, stalls
    with tempfile.TemporaryDirectory(prefix='stalls_') as folder:
        log, traced = os.path.join(folder, 'stalls.log'), os.path.join(folder, 'frames.txt')
        # a spinning thread's process read busy, the machine at least so: a tenth of a core at least, its core shared with
        # a relay's other batons (0.44 in a Linux container's relay, 0.92 alone; the machine's 0.5 on a runner, where
        # it was asked past 0.5); it spins till both readings are taken - a runner's
        # took past a fixed 1.5 s and read it at rest
        done, SPUN = threading.Event(), 0.1
        spin = threading.Thread(target=lambda: [None for _ in iter(lambda: not done.is_set(), False)])
        spin.start()
        try:
            line = stalls.report('late', 0.052, log=log)
            _busy, everyone = stalls.loaded(top=1 << 16)
        finally:
            done.set()
            spin.join()
        with open(log, encoding='utf-8') as f:
            kept = json.loads(f.read())
        mine = [r for r in everyone if r[1] == os.getpid()]
        report.check("a late frame reports the threads busy and the heaviest processes, each one's load read",
                     kept == line and line['kind'] == 'late' and line['by_ms'] == 52.0 and line['busy'] >= SPUN
                     and 0 < len(line['top']) <= stalls.TOP and mine and mine[0][3] >= SPUN, (line['busy'], mine))
        was, threads = (stalls.LAST[0], stalls.ON[0]), threading.active_count()
        stalls.ON[0] = False
        stalls.missed('late', 0.05)
        off = threading.active_count() - threads
        stalls.ON[0], stalls.LAST[0] = True, time.monotonic()
        stalls.missed('late', 0.05)
        report.check('none reported where reports are off; where on, one at most every REPORT_S: one asked within it '
                     'starts none', off == 0 and threading.active_count() == threads,
                     (off, threading.active_count() - threads))
        stalls.LAST[0], stalls.ON[0] = was
        os.environ[frame_trace.TRACE] = traced
        try:
            frame_trace.told('clock', 1.0, 2.5)
        finally:
            os.environ.pop(frame_trace.TRACE)
        frame_trace.told('drawing', 1)
        frame_trace.closed()
        with open(traced, encoding='ascii') as f:
            lines = f.read().split('\n')
        report.check('the frame trace a line a call where its variable names a file, none where it names none',
                     len(lines) == 2 and lines[0].startswith('clock ') and lines[0].endswith(' 1.000000 2.500000'),
                     lines)


ROSTER = (
    test_a_frame_is_written_from_its_cell_planes,
    test_a_terminal_that_stops_reading_holds_no_frame_loop,
    test_a_frame_lasts_whole_refreshes_of_the_screen,
    test_a_row_is_read_in_c_as_its_twin_reads_it,
    test_a_laid_drawing_is_read_in_c_as_its_twin_reads_it,
    test_a_frame_is_scanned_in_c_as_its_twin_scans_it,
    test_a_late_frame_names_what_loads_the_machine,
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
