"""A POSIX terminal's keys under the kitty keyboard protocol (`terminal.ui.kitty`, `console.Keys`). Pressed,
repeated and let go as VS Code's xterm.js tells them, the reader's keys as a tty types them; the front page as
xterm.js itself shows it (`tools.dev.xterm_read`), held to each frame's own cells (`terminal.ui.tty_cells`), the
shell's screen under it untouched while the tube holds the alternate screen (`terminal.ui.window.HELD`), a page's red
lines said on it once the tube is off (`terminal.ui.reds.said_again`)."""
import contextlib
import io
import os
import sys
import time

from tools import HOST
from tools.dev.focus import chosen
from tools.dev.fresh import OPEN
from tools.dev.job_limit import bounded
from tools.dev.typed_at import Typed
from kitty_waits_kit import (test_a_hold_hears_enter_typed_at_its_first_word, test_a_page_that_never_shows_is_told_by_its_screen,
                             test_a_program_that_stands_says_where)
from views_kit import Report


#: How long after the front page opened Q is pressed, s; its window; how long it may take to open and to leave by
#: hand, s - in a relay's job what is left of its limit (`job_limit.bounded`); what is told of one that did not leave
#: with 0, characters of its last words.
QUITS, SIZE, OPEN_S, LEAVE_S, TAIL = (0.0, 1.0), (150, 44), 240, 60, 3000
#: SHAFT ANGLE failing three ways, a program of its own (FAILING), the terminal otherwise as `python -m terminal` runs
#: it: its first open finds no board (LINK, `open_rig`'s red line), its closing tells a stop the board refused
#: (REFUSED, `show_angle`), and it answers 1, which the loader holds the page with (ANSWERED, `loader.held`).
LINK, REFUSED = 'no board answered', ('motor', 'FAILED: the stop refused')
ANSWERED = '\n  angle failed - code 1, the lines above say why'
FAILING = '''import runpy, sys
sys.path.insert(0, %r)
from coaxial.errors import RigError
from terminal.pages import angle
from terminal.ui import screen
from terminal.views import show_angle

opened, run = screen._open_rig_in, angle.run


def unanswered(*args):
    """The first open: no board answered; the next as the stand-in answers."""
    screen._open_rig_in = opened
    raise RigError(%r)


screen._open_rig_in = unanswered
show_angle.closing = lambda done, console, drawn: screen.closing(done + [%r], console, drawn)
angle.run = lambda args, name: run(args, name) and 1
runpy.run_module('terminal', run_name='__main__', alter_sys=True)
''' % (HOST, LINK, REFUSED)
#: Windows 11's first build: the builds under it are Windows 10's.
WINDOWS_11 = 22000


def _pseudoconsole():
    """The conpty.dll the page is read through for xterm.js as VS Code shows it (`xterm_read.read`): VS Code's own where
    the system's is Windows 10's, None - the system's - elsewhere and where VS Code has none. Windows 10's own passes on
    neither the escape that asks for the alternate screen nor a palette's colour as one: on build 19045 the front page
    read through it held 24 faults, through VS Code's none, and VS Code draws through its own there."""
    if sys.platform != 'win32' or sys.getwindowsversion().build >= WINDOWS_11:
        return None
    from tools.dev import conpty_frames
    return conpty_frames.vscode_conpty()


def test_the_protocol_reads_as_a_tty_types(report):
    """`kitty.decoded`: a press types its key's text, a repeat again, a release none; Shift and Ctrl as a tty
    sends them and Ctrl+C the interrupt; the arrows and function keys as the reader knows them; the held keys'
    presses and releases told, the focus told; a mouse report and a paste left as they came."""
    from terminal.ui import kitty
    cases = (
        ('\x1b[119u', ('w', [('w', True)], None, False)),
        ('\x1b[119;1:2u', ('w', [('w', True)], None, False)),
        ('\x1b[119;1:3u', ('', [('w', False)], None, False)),
        ('\x1b[119:87;2u', ('W', [('w', True)], None, False)),
        ('\x1b[100;2u', ('D', [('d', True)], None, False)),
        ('\x1b[57441;2u\x1b[57447;1:3u', ('', [('shift', True), ('shift', False)], None, False)),
        ('\x1b[99;5u', ('', [], None, True)),
        ('\x1b[97;5u', ('\x01', [('a', True)], None, False)),
        ('\x1b[13u\x1b[27u\x1b[127u\x1b[9u', ('\r\x1b\x7f\t', [], None, False)),
        ('\x1b[1;1:1A\x1b[1;1:3A\x1b[15;1:1~\x1b[1;1:1P', ('\x1b[A\x1b[15~\x1bOP', [], None, False)),
        ('\x1b[I', ('', [], True, False)),
        ('\x1b[O', ('', [], False, False)),
        ('q\x1b[<0;10;5M\x1b[200~w\x1b[201~\x1b[A', ('q\x1b[<0;10;5M\x1b[200~w\x1b[201~\x1b[A', [], None, False)),
    )
    bad = [(seq, kitty.decoded(seq), want) for seq, want in cases if kitty.decoded(seq) != want]
    report.check("each of the protocol's keys as a tty types it, the held keys' presses and releases told",
                 not bad, bad[:2])


def test_held_keys_are_the_ones_pressed(report):
    """`console.Keys` reading the protocol: `held` the keys pressed and not let go - a release cut between two
    reads told whole -, a window left letting go of them all; the keys typed as a tty types them; a terminal that
    never spoke the protocol held as before (None)."""
    from terminal.ui import console

    class Fed(console.Keys):
        """Keys read off `chunks`, a chunk a read, as the terminal sent them."""

        def __init__(self, chunks):
            super().__init__(True)
            self.chunks = list(chunks)

        def _drain(self):
            return [self.chunks.pop(0)] if self.chunks else []

    keys, seen = Fed(['\x1b[119u', '\x1b[57441;2u', '\x1b[119;1:', '3u', '\x1b[100;1u', '\x1b[O']), []
    for _ in range(6):
        keys.poll()
        seen.append(sorted(keys.held() or ()))
    typed = keys.taken()
    report.check('held: pressed, a release cut across two reads, a window left',
                 seen == [['w'], ['shift', 'w'], ['shift', 'w'], ['shift'], ['d', 'shift'], []], seen)
    report.check('typed as a tty types them, a release and a modifier none', typed == ['w', 'd'], typed)
    plain = Fed(['w'])
    plain.poll()
    report.check('a terminal that never spoke the protocol: held as before', plain.held() is None, plain.held())


def test_a_tty_is_told_the_protocol_and_given_it_back(report):
    """On a POSIX tty `Keys` pushes the protocol and the focus reports as it opens and pops them as it closes, and
    a key the terminal tells pressed is held: a child on a pseudo-terminal, read and written as a terminal does."""
    if sys.platform == 'win32':
        report.skip('a tty told the protocol and given it back', 'no pseudo-terminal on Windows')
        return
    import os
    import pty
    import select
    import subprocess
    import time
    from terminal.ui import kitty
    code = ('import sys, time\n'
            'from terminal.ui.console import Keys\n'
            'with Keys(True) as k:\n'
            '    print("READY", flush=True)\n'
            '    end = time.monotonic() + 10\n'
            '    while time.monotonic() < end and not k.held():\n'
            '        k.poll()\n'
            '        time.sleep(0.01)\n'
            '    print("HELD", ",".join(sorted(k.held() or ())), flush=True)\n'
            'print("DONE", flush=True)\n')
    host = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    master, slave = pty.openpty()
    child = subprocess.Popen([sys.executable, '-c', code], stdin=slave, stdout=slave, stderr=slave, cwd=host)
    os.close(slave)
    got = [b'']

    def until(mark, wait=20.0):
        end = time.monotonic() + wait
        while mark not in got[0] and time.monotonic() < end:
            if select.select([master], [], [], 0.05)[0]:
                try:
                    got[0] += os.read(master, 4096)
                except OSError:
                    break
        return mark in got[0]
    try:
        ready = until(b'READY')
        os.write(master, b'\x1b[119u')
        held, done = until(b'HELD w'), until(b'DONE')
        child.wait(timeout=20)
    finally:
        if child.poll() is None:                    # out of time or failed: killed and reaped, not left
            child.kill()
            child.wait()
        os.close(master)
    text = got[0].decode('utf-8', 'replace')
    opened, closed = text.split('READY')[0], text.split('HELD')[-1]
    report.check('the protocol and focus reports pushed as Keys opens, popped as it closes',
                 ready and done and kitty.PUSH in opened and kitty.FOCUS_ON in opened
                 and kitty.POP in closed and kitty.FOCUS_OFF in closed, repr(text[:200]))
    report.check('a key the terminal tells pressed is held', held, repr(text[-120:]))


def test_the_front_page_is_left_whole(report):
    """The terminal on a terminal of its own, its front page open and Q pressed QUITS s after: it leaves with 0, whatever
    runs beside it then - its machines compiling, its thumbnails drawn, its board sought - each time."""
    env, left = dict(os.environ, PYTHONFAULTHANDLER='1'), []
    for wait in QUITS:
        run = Typed((sys.executable, '-X', 'utf8', '-m', 'terminal', '--simulated'), HOST, SIZE, env)
        try:
            bound = bounded(OPEN_S)
            opened = run.until((OPEN,), bound)
            time.sleep(wait)
            run.type('q')
            code = run.ended(bounded(LEAVE_S))
            said = ('Q %.0f s after %s: %s' % (wait, OPEN, 'left with %s' % code) if opened else
                    'no %s in the %.0f s waited for it' % (OPEN, bound))
            left.append((bool(opened), code, said + ('' if code == 0 else ': ' + run.shown()[-TAIL:])))
        finally:
            run.close()
    report.check('Q leaves the front page with 0, soon or late', all(opened and code == 0 for opened, code, _s in left),
                 [said for _o, _c, said in left])


def test_the_tube_holds_the_alternate_screen(report):
    """While the tube holds the alternate screen (`window.HELD`, from `tube.on` to `tube.off`) a page's Live writes no
    switch of the screen, its console told the switch all the same: each page's Live left it, and its lines after its
    frame went onto the shell's screen. A console the tube does not hold switches as rich does, there and back."""
    from rich.live import Live
    from terminal.ui import window
    said = {}
    for held in (True, False):
        out = io.StringIO()
        console = window.Staged(file=out, force_terminal=True, width=40, height=10, legacy_windows=False)
        was, window.HELD[0] = window.HELD[0], held
        try:
            with Live(console=console, screen=True, auto_refresh=False, transient=True):
                inside = console.is_alt_screen
        finally:
            window.HELD[0] = was
        said[held] = (inside, console.is_alt_screen, out.getvalue().count('\x1b[?1049'))
    report.check('held: no switch written, the console told it; not held: rich\'s two',
                 said == {True: (True, False, 0), False: (True, False, 2)}, said)


def test_a_red_line_is_said_again_once_the_tube_is_off(report):
    """Every red line said while the tube holds the alternate screen (`window.HELD`) - a red `say`, a closing's
    failure, a page's traceback and the line the loader holds the page with (`loader.run_page`) -, drawn over there by
    the front page, is kept and said again once the tube is off (`reds.said_again`, as the loader leaves): after the
    shell's screen is back, in order, each as it was said, its traceback on its stream, once. A red line said with the
    screen not held is kept never, an ok line never."""
    import argparse
    import types
    from terminal import loader
    from terminal.ui import reds, screen, tube, window

    class Tty(io.StringIO):
        def isatty(self):
            return True

    def broke(_args, _name):
        raise RuntimeError('the page broke')
    after, real = [], (sys.stdout, sys.stderr, sys.stdin, window.HELD[0])
    try:
        for held in (False, True):
            sys.stdout = sys.stderr = Tty()                 # one screen, both streams on it in order
            sys.stdin, window.HELD[0] = io.StringIO(), held  # no keys: the hold for Enter passes at once
            screen.say('fail', 'link', LINK)
            screen.say('ok', 'link', 'answered')
            screen.closing([('gates', 'off'), REFUSED], True, 0)
            loader.run_page(types.SimpleNamespace(run=broke), 'crash', argparse.Namespace(frames=1))
            tube.off(['row'])
            reds.said_again()
            reds.said_again()
            after.append(sys.stdout.getvalue().partition(tube.MAIN + tube.SHOW))
        sys.stdout = Tty()
        screen.say('fail', 'link', LINK)
        screen.say('fail', *REFUSED)
        red_lines = sys.stdout.getvalue()
    finally:
        sys.stdout, sys.stderr, sys.stdin, window.HELD[0] = real
    told, _, again = after[1]
    end = 'RuntimeError: the page broke\n'
    trace = told[told.find('Traceback (most recent call last)'):told.find(end) + len(end)]
    meant = red_lines + trace + '\n  crash failed - the traceback\'s last lines above say why\n'
    report.check('the red lines the tube\'s screen held said after the shell\'s is back, in order, as said, once; '
                 'none kept unheld', after[0][2] == '' and again == meant and trace.startswith('Traceback')
                 and not reds.FAILED, (after[0][2], again[-300:]))


def test_a_frame_after_a_print_is_sent_whole(report):
    """What is printed through a page's console while its curtain stands - a build's failing words, a thread's
    traceback, by the Live's redirect - is drawn from the screen's top with the frame laid anew under it, rich's way;
    the tube's next frame is then sent whole (`window.Staged.over`), as its first is: its changes alone left that
    drawing's cells stale (24 to 34 of them in xterm.js through Windows' pseudoconsole, a fresh runner's). So is the
    one after a print a frame was laid in the midst of, a thread's on a busy machine: told as it began, the print was
    laid over that whole frame, and every change after it on a page a line up, for good."""
    from rich.text import Text
    from terminal.ui import stage, tty_out, window
    out = io.StringIO()
    console = window.Staged(file=out, force_terminal=True, width=60, height=12, legacy_windows=False,
                            color_system='truecolor')
    sent = []
    with stage.curtain(console) as page:
        assert isinstance(page, stage.Tube)             # a terminal's curtain: the tube

        def framed(name):
            at = len(out.getvalue())
            page.hold(True, sync=True, diff=True)
            page.update(Text(name), refresh=True)
            page.emit(1.0)
            page.hold(False, sync=True, diff=True)
            page.writer.drain(1.0)
            return tty_out.CURSOR_HOME in out.getvalue()[at:]

        class Amid:

            """A line printed, a frame laid before its bytes are out."""

            def __rich_console__(self, _console, _options):
                framed('amid')
                yield Text('a thread failed')
        for k, printed in enumerate((None, None, 'a build failed', None, Amid(), None)):
            if printed:
                console.print(printed)
            sent.append(framed('frame %d' % k))
    report.check('the first frame whole, the next its changes, the one after a print whole, the next its changes',
                 sent[:4] == [True, False, True, False], sent)
    report.check('the one after a print a frame was laid amid whole, the next its changes', sent[4:] == [True, False], sent)


def test_a_frames_cells_are_kept_as_it_is_written(report):
    """A frame's cells (`tty_cells.model`): rich's own rendering of its rows' segments, each in its style from none,
    rows apart by CR LF; kept by the writer's trace before the frame's bytes go out, marked writing, and marked written
    after them - as the judge reads them back (`xterm_read._record`): written or not, the process, the size, the cells.
    A frame with no cells beside it keeps none."""
    import tempfile
    from rich.color import ColorSystem
    from rich.segment import Segment
    from rich.style import Style
    from terminal.ui import tty_cells
    from tools.dev import xterm_read
    lines = [[Segment('ab', Style(color='#102030', bgcolor='#405060')), Segment('  ')], [Segment('cd', Style(bold=True))]]
    cells = tty_cells.model(ColorSystem.TRUECOLOR, lines)
    report.check('the cells: each segment in its own style from none, rows apart by CR LF',
                 cells == b'\x1b[H\x1b[38;2;16;32;48;48;2;64;80;96mab\x1b[0m  \r\n\x1b[1mcd\x1b[0m', cells)
    told = tty_cells.Told(('frame', None))
    told.cells = (cells, 4, 2)
    with tempfile.TemporaryDirectory() as kept:
        path = os.path.join(kept, 'cells.bin')
        trace = tty_cells.Trace(path)
        try:
            bare, kept_whole = trace.writing(('frame', None)), trace.writing(told)
            writing = xterm_read._record(path)
            trace.written()
            written = xterm_read._record(path)
        finally:
            trace.close()
    pid = os.getpid()
    report.check('kept before the bytes, marked writing; marked written after them; none for a frame without cells',
                 (bare, kept_whole, writing, written) == (False, True, (False, pid, (4, 2), cells), (True, pid, (4, 2), cells)),
                 (bare, kept_whole, writing, written))


def test_xterm_js_shows_the_front_page_whole(report):
    """The front page on a terminal of its own, read by the xterm.js VS Code draws with (`xterm_judged.judged`): the
    alternate screen taken and given back, each glyph the cells counted for it, Braille drawn, a dragged window
    filled, the keys' and the mouse's modes given back. Skipped where no xterm.js is."""
    from tools.dev import xterm_judged, xterm_read
    seen = xterm_read.read((sys.executable, '-X', 'utf8', '-m', 'terminal', '--simulated'), HOST,
                           dict(os.environ, PYTHONFAULTHANDLER='1'), conpty=_pseudoconsole())
    if seen is None:
        report.skip('xterm.js shows the front page whole', 'no xterm.js here: VS Code, or node and tools/dev/xterm_js.py run')
        return
    faults = xterm_judged.judged(seen)
    report.check('xterm.js shows the front page whole: %s, %.1f frames a second' % (seen['runtime'], seen.get('fps', 0.0)),
                 not faults, faults[:6])


def test_xterm_js_shows_a_failed_page_on_the_shell_s_screen(report):
    """The terminal with SHAFT ANGLE failing (FAILING) named first, read by xterm.js as the front page is, Enter typed
    at each hold: the page's red lines - no link at its first open, its closing's failure at the second, the loader's
    line for each answer of 1 -, said on the alternate screen the tube holds and drawn over there by the front page,
    stand on the shell's screen after Q, under the lines the terminal found, in order, as they were said - the shell's
    screen and its scrollback otherwise as found (`xterm_judged.judged`). Skipped where no xterm.js is."""
    import tempfile
    from terminal.ui import screen
    from tools.dev import xterm_judged, xterm_read
    with tempfile.TemporaryDirectory(prefix='failing_', ignore_cleanup_errors=True) as kept:
        program = os.path.join(kept, 'failing.py')
        with open(program, 'w', encoding='utf-8', newline='\n') as f:
            f.write(FAILING)
        seen = xterm_read.read((sys.executable, '-X', 'utf8', program, 'angle', '--simulated'), HOST,
                               dict(os.environ, PYTHONFAULTHANDLER='1'), conpty=_pseudoconsole())
    if seen is None:
        report.skip('xterm.js shows a failed page on the shell\'s screen',
                    'no xterm.js here: VS Code, or node and tools/dev/xterm_js.py run')
        return
    with contextlib.redirect_stdout(io.StringIO()) as out:
        screen.say('fail', 'link', LINK)
        print(ANSWERED)
        screen.say('fail', *REFUSED)
        print(ANSWERED)
    faults = xterm_judged.judged(seen, said=out.getvalue().splitlines())
    report.check('xterm.js shows a failed page\'s red lines on the shell\'s screen after Q: %s' % seen['runtime'],
                 not faults, faults[:6])


ROSTER = (
    test_the_front_page_is_left_whole,
    test_the_tube_holds_the_alternate_screen,
    test_a_red_line_is_said_again_once_the_tube_is_off,
    test_a_frame_after_a_print_is_sent_whole,
    test_a_frames_cells_are_kept_as_it_is_written,
    test_xterm_js_shows_the_front_page_whole,
    test_xterm_js_shows_a_failed_page_on_the_shell_s_screen,
    test_a_page_that_never_shows_is_told_by_its_screen,
    test_a_program_that_stands_says_where,
    test_a_hold_hears_enter_typed_at_its_first_word,
    test_the_protocol_reads_as_a_tty_types,
    test_held_keys_are_the_ones_pressed,
    test_a_tty_is_told_the_protocol_and_given_it_back,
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
