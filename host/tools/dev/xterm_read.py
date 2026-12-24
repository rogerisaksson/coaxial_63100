#!/usr/bin/env python3
"""A page on a terminal of its own as VS Code's terminal shows it: read by xterm.js, judged.

    python -X utf8 tools/dev/xterm_read.py                     # the front page (python -m terminal --simulated)
    python -X utf8 tools/dev/xterm_read.py quad --simulated --mark EXIT    # a page, by a word of its open screen
    python -X utf8 tools/dev/xterm_read.py --vscode            # Windows: in VS Code's own pseudoconsole (conpty.dll)
    python -X utf8 tools/dev/xterm_read.py --screen FILE       # the screen as xterm.js drew it, kept

The page runs on a pseudo-terminal (a pty; on Windows a pseudoconsole, as VS Code runs it) with the environment
VS Code's terminal gives, opened from a shell's screen (SHELL: more lines than the window holds, a command typed at
its prompt); every byte it writes goes to xterm.js (headless, VS Code's own where installed), and what xterm.js
answers is typed back at it. The screen is asked for when the page stands open (OPENED): as it opened, its window
dragged smaller, larger and back, another page opened from it and the first one back - each with the page's process
stopped where a frame was written whole, that frame's own cells (`terminal.ui.tty_cells`) held against the screen -;
and when the page has left on LEAVE. `judged` holds each against what a whole terminal shows - the alternate screen
taken and given back, every cell the frame's (none stale, none erased in a ground the frame does not mean), every
glyph the cells the page counts for it, Braille drawn, the window filled, the keys' and the mouse's modes given back,
the shell's screen and its scrollback as the page found them - and tells the frames a second xterm.js got.
"""
import argparse
import contextlib
import os
import sys
import tempfile
import threading
import time

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from terminal.ui import tty_cells  # noqa: E402
from tools import HOST  # noqa: E402
from tools.dev import xterm_js  # noqa: E402
from tools.dev.fresh import LEAVE_S, OPEN, OPEN_S, SIZE  # noqa: E402
from tools.dev.job_limit import bounded  # noqa: E402
from tools.dev.typed_at import Typed  # noqa: E402

#: The window dragged to, cells, smaller than SIZE and then larger; the frames waited for at each look, and how long
#: they may take by hand, s - in a relay's job no longer than what is left of its limit (`job_limit.bounded`).
RESIZED, GROWN, FRAMES, FRAMES_S = (120, 36), (160, 50), 60, 120
#: How often the page's bytes are handed to xterm.js, s; the key that leaves a page.
FEED_S, LEAVE = 0.002, 'q'
#: A frame's synchronized update (DEC 2026), as the page's writer begins and ends each.
SYNC_BEGIN, SYNC_END = b'\x1b[?2026h', b'\x1b[?2026l'
#: What VS Code's terminal tells a program of itself; a POSIX terminal's name beside.
VSCODE, NAMED = {'TERM_PROGRAM': 'vscode', 'COLORTERM': 'truecolor'}, {'TERM': 'xterm-256color'}
WINDOWS = os.name == 'nt'
#: The glyph xterm.js puts for bytes that are no character; Braille's first and last.
NO_CHARACTER, BRAILLE = '\ufffd', ('\u2801', '\u28ff')
#: The looks while the page stands open: opened, its window dragged smaller, larger and back as it opened - left at
#: the size the shell's screen was found at: a pseudoconsole repaints that screen as its own window stands, and after
#: one dragged larger it stood 6 lines off where xterm.js's did, the page writing nothing on it -, switched to another
#: page and back.
OPENED = ('open', 'resized', 'grown', 'restored', 'switched', 'back')
#: The windows of the looks dragged to.
DRAGGED = (('resized', RESIZED), ('grown', GROWN), ('restored', SIZE))
#: The shell's lines the page opens over - more than the window holds -, its prompt, the command typed at it, and the
#: key that then starts the page, read unechoed.
FOUND = ''.join('found %02d: a line the shell left on its screen\n' % k for k in range(1, 61))
PROMPT, TYPED, GO = '$ ', 'python -m terminal', '\r'
#: The words a page's failure holds the terminal at till Enter is typed (`loader.held`): GO typed then.
#: The lines told of a screen left otherwise than it was found.
UNLIKE = 8
HOLD = 'Enter for the front page'
#: The shell, as a program: its lines and prompt; the command read as a shell reads a line, echoed; then the page's own
#: words run, on the go read unechoed - till then nothing more is written, and the screen it found is looked at.
SHELL = '''import os, subprocess, sys
sys.stdout.write(%r)
sys.stdout.flush()
sys.stdin.readline()
if os.name == 'nt':
    import msvcrt
    msvcrt.getwch()
else:
    import termios, tty
    was = termios.tcgetattr(0)
    tty.setcbreak(0, termios.TCSANOW)
    os.read(0, 1)
    termios.tcsetattr(0, termios.TCSANOW, was)
sys.exit(subprocess.call(sys.argv[1:]))
''' % (FOUND + PROMPT)
#: The shell's program and the frames' cells (`tty_cells.Trace`), files in a folder of their own a run.
SHELL_AT, CELLS_AT = 'shell.py', 'cells.bin'
#: Another page opened from the front page, by its key, and its band's words; the front page back on ESC (the kitty
#: protocol's off Windows, whose keys come as its console's records) and its band's.
SWITCH = (('a', 'SHAFT ANGLE'), ('\x1b' if WINDOWS else '\x1b[27u', 'COAXIAL 63100'))
#: How long the page writes nothing before a look, s; how many frames a look waits for one written whole; how often the
#: screen is looked at for a page's band, s; how long a screen unlike its frame is given, the page still stopped, before
#: it is looked at again, s: a cell stale on a stopped page stays so, what the terminal had yet to show is shown by then.
QUIET_S, TRIES, LOOK_S, SETTLE_S = 0.4, 20, 0.25, 3.0
#: Windows' right to stop a process's threads and let them go on (PROCESS_SUSPEND_RESUME).
SUSPEND_RESUME = 0x0800


class Fed:
    """What `run` writes handed to `term` as it comes, the end of each frame timed (time.perf_counter)."""

    def __init__(self, run, term):
        self.run, self.term, self.ends = run, term, []
        self._at, self._stop, self._feeding = 0, threading.Event(), threading.Lock()
        self._thread = threading.Thread(target=self._feed, name='xterm-fed', daemon=True)
        self._thread.start()

    def _feed(self):
        while not self._stop.is_set():
            self.passed()
            time.sleep(FEED_S)

    def passed(self):
        """Everything written so far handed on."""
        with self._feeding:
            # an end cut across two looks is counted at the second: the bytes before, an end's length less one
            lapped = min(self._at, len(SYNC_END) - 1)
            lap = self.run.said(self._at - lapped)
            data = lap[lapped:]
            if not data:
                return
            self.ends += [time.perf_counter()] * lap.count(SYNC_END)
            self._at += len(data)
            self.term.write(data)

    def frames(self, more, seconds):
        """Waits till `more` frames ended from now, `seconds` at most, or the program ended: whether they came."""
        want, end = len(self.ends) + more, time.monotonic() + seconds
        while len(self.ends) < want and time.monotonic() < end and self.run.ended(0) is None:
            time.sleep(FEED_S)
        self.passed()
        return len(self.ends) >= want

    def quiet(self, seconds):
        """Waits till the program wrote nothing for `seconds` - TRIES of them at the most -, all it wrote handed on."""
        for _ in range(TRIES):
            had = self._at
            time.sleep(seconds)
            self.passed()
            if self._at == had:
                return

    def close(self):
        """The feeding stopped, what is left handed on."""
        self._stop.set()
        self._thread.join()
        self.passed()


def rate(ends):
    """Frames a second over the frame ends `ends`; 0.0 for fewer than two."""
    return (len(ends) - 1) / (ends[-1] - ends[0]) if len(ends) > 1 and ends[-1] > ends[0] else 0.0


def _record(path):
    """The frame the page last kept at `path` (`tty_cells.Trace`): (whether written whole, its process, its size, its
    cells); None where none is kept yet."""
    try:
        with open(path, 'rb') as f:
            head, _, cells = f.read().partition(b'\n')
    except OSError:
        return None
    words = head.split()
    if len(words) != 6 or not all(word.isdigit() for word in words[1:]):
        return None
    pid, _count, cols, rows, length = map(int, words[1:])
    return (words[0] == tty_cells.WRITTEN, pid, (cols, rows), cells[:length]) if len(cells) >= length else None


def _stopped(pid, stop):
    """The process `pid` stopped where `stop`, else let go on: by SIGSTOP and SIGCONT; on Windows its threads suspended."""
    if sys.platform != 'win32':
        import signal
        os.kill(pid, signal.SIGSTOP if stop else signal.SIGCONT)
        return
    import ctypes
    kernel, nt = ctypes.WinDLL('kernel32', use_last_error=True), ctypes.WinDLL('ntdll')
    kernel.OpenProcess.restype, kernel.OpenProcess.argtypes = ctypes.c_void_p, (ctypes.c_ulong, ctypes.c_int, ctypes.c_ulong)
    kernel.CloseHandle.argtypes = (ctypes.c_void_p,)
    handle = kernel.OpenProcess(SUSPEND_RESUME, 0, pid)
    if not handle:
        raise ctypes.WinError(ctypes.get_last_error())
    try:
        (nt.NtSuspendProcess if stop else nt.NtResumeProcess)(ctypes.c_void_p(handle))
    finally:
        kernel.CloseHandle(handle)


def _held(term, fed, cells):
    """The screen with the page's process stopped where its last frame was written whole, and that frame's own cells
    (kept at `cells`) held against it: (screen, held - `xterm_js.Xterm.held` -, None where TRIES frames found none)."""
    for _ in range(TRIES):
        record = _record(cells)
        looked = None if record is None else _stopped_look(term, fed, cells, record[1])
        if looked is not None:
            return looked
        fed.frames(1, bounded(FRAMES_S))
    return term.seen(), None


def _stopped_look(term, fed, cells, pid):
    """(screen, held) as `_held` tells them, the page's process `pid` stopped meanwhile; None where it stopped in the
    middle of a frame, or is gone. A screen unlike its frame is looked at again once SETTLE_S more of it is shown."""
    try:
        _stopped(pid, True)
    except OSError:                     # the page's process gone: its exit told by `judged`, no frame held
        return None
    try:
        fed.quiet(QUIET_S)
        record = _record(cells)
        if record is None or not record[0]:
            return None
        held = term.held(record[3], record[2])
        if any(held[kind][0] for kind, _words in HELD):
            fed.quiet(SETTLE_S)
            held = term.held(record[3], record[2])
        return term.seen(), held
    finally:
        with contextlib.suppress(OSError):
            _stopped(pid, False)


def _banded(run, term, words, seconds):
    """Whether the screen's first row came to hold `words`, a page's band, in `seconds`; a page's failure held for
    Enter (HOLD) answered once on the way."""
    end, answered = time.monotonic() + seconds, False
    while time.monotonic() < end:
        lines = term.seen()['lines']
        if words in lines[0]:
            return True
        if not answered and any(HOLD in line for line in lines):
            run.type(GO)
            answered = True
        time.sleep(LOOK_S)
    return False


def _shelled(run, term, fed, seen):
    """`seen` told the screen the shell leaves the page (`found`): its lines, the command typed and read; the page's go."""
    seen['shelled'] = bool(run.until((PROMPT.strip(),), bounded(OPEN_S)))
    fed.quiet(QUIET_S)
    began = len(run.wrote)
    run.type(TYPED + '\r')
    run.until((TYPED,), bounded(OPEN_S), began)
    fed.quiet(QUIET_S)
    seen['found'] = term.seen()
    run.type(GO)


def _looked(run, term, fed, seen, mark, cells, switch):
    """`seen` filled: the screen the page found, whether it opened - a page named first that failed answered at its
    hold (HOLD) -, each of OPENED with its frame held, the pages switched to, the frames a second at the first, its exit
    code, the screen it left - each wait what is left of the relay's limit at most (`job_limit.bounded`)."""
    _shelled(run, term, fed, seen)
    if run.until((mark, HOLD), bounded(OPEN_S)) == HOLD:
        run.type(GO)
    seen['waited'] = bounded(OPEN_S)
    seen['opened'] = bool(run.until((mark,), seen['waited']))
    seen['look_s'] = bounded(FRAMES_S)
    seen['framed'] = fed.frames(FRAMES, seen['look_s'])
    seen['fps'] = rate(fed.ends[-FRAMES:])
    seen['open'], seen['open held'] = _held(term, fed, cells)
    for look, size in DRAGGED:
        term.resize(size)
        run.drag(size)
        seen['look_s'] = bounded(FRAMES_S)
        seen['framed'] = fed.frames(FRAMES, seen['look_s']) and seen['framed']
        seen[look], seen[look + ' held'] = _held(term, fed, cells)
    seen['switched to'] = []
    for look, (key, band) in zip(OPENED[-2:], switch):
        run.type(key)
        seen['switched to'].append((band, _banded(run, term, band, bounded(OPEN_S))))
        seen['look_s'] = bounded(FRAMES_S)
        seen['framed'] = fed.frames(FRAMES, seen['look_s']) and seen['framed']
        seen[look], seen[look + ' held'] = _held(term, fed, cells)
    run.type(LEAVE)
    seen['exit'] = run.ended(bounded(LEAVE_S))
    fed.close()
    seen['left'] = term.seen()
    said = run.said()
    seen['begun'], seen['ended'] = said.count(SYNC_BEGIN), said.count(SYNC_END)


def switched(words):
    """The pages a run of the terminal's `words` is switched to, each (key, band): from the front page another and
    back; from a page named first, the front page."""
    named = next((word for word in words[words.index('terminal') + 1:] if not word.startswith('-')), None) \
        if 'terminal' in words else None
    return SWITCH if named is None else SWITCH[1:]


def read(words, root, env=None, conpty=None, mark=OPEN):
    """What xterm.js saw of the program `words` run from `root` on a terminal of SIZE, opened from SHELL's screen:
    {'runtime', 'shelled', 'found', 'opened', 'framed', 'fps', 'switched to', 'exit', 'begun', 'ended', 'left', each of
    OPENED: its screen (`xterm_js.Xterm.seen`), and each with ' held': its frame's cells held against it
    (`xterm_js.Xterm.held`)}; None where no xterm.js is here (`xterm_js.runtime`). `mark`: the word that tells the page
    open; `conpty`: `typed_at.Typed`'s."""
    runtime = xterm_js.runtime()
    if runtime is None:
        return None
    with tempfile.TemporaryDirectory(prefix='xterm_read_', ignore_cleanup_errors=True) as kept:
        shell, cells = os.path.join(kept, SHELL_AT), os.path.join(kept, CELLS_AT)
        with open(shell, 'w', encoding='utf-8', newline='\n') as f:
            f.write(SHELL)
        env = dict(os.environ if env is None else env, **VSCODE, **({} if WINDOWS else NAMED), **{tty_cells.TRACE: cells})
        seen: dict = {'runtime': runtime.what}
        term = xterm_js.Xterm(SIZE, lambda reply: run.type(reply), runtime)
        run = Typed((sys.executable, '-X', 'utf8', shell, *words), root, SIZE, env, conpty=conpty)
        fed = Fed(run, term)
        try:
            _looked(run, term, fed, seen, mark, cells, switched(words))
        finally:
            fed.close()
            run.close()
            term.close()
    return seen


def _drawn(look, screen):
    """What the screen `screen` of the look `look` holds against the page while it is shown."""
    from rich.cells import cell_len
    text = ''.join(screen['lines'])
    faults = [] if screen['buffer'] == 'alternate' else ['%s: on the %s screen, not the alternate' % (look, screen['buffer'])]
    faults += ['%s: the cursor shown' % look] if screen['modes']['showCursor'] else []
    faults += ['%s: bytes that are no character drawn' % look] if NO_CHARACTER in text else []
    faults += [] if any(BRAILLE[0] <= glyph <= BRAILLE[1] for glyph in text) else ['%s: no Braille drawn' % look]
    wide = sorted('%s U+%04X: %d cells, %d counted' % (glyph, ord(glyph[0]), cells, cell_len(glyph))
                  for glyph, cells in screen['widths'].items() if cells != cell_len(glyph))
    return faults + ['%s: %d glyphs wider or narrower than counted: %s' % (look, len(wide), '; '.join(wide[:4]))] * bool(wide)


#: What each count of a frame held against the screen tells (`xterm_js.Xterm.held`).
HELD = (('stale', 'cells shown that the frame does not draw'),
        ('erased', 'blank cells in a ground the frame does not mean'),
        ('looks', 'glyphs in a look the frame does not mean'))


def _whole(look, held):
    """What the frame held against the screen of `look` (`xterm_js.Xterm.held`) holds against the page."""
    if held is None:
        return ['%s: no frame written whole to hold the screen to' % look]
    faults = [] if held['size'] == held['window'] else [
        '%s: a frame of %d by %d in a window of %d by %d' % (look, *held['size'], *held['window'])]
    for kind, words in HELD:
        count, told = held[kind]
        faults += ['%s: %d %s (column,row shown for meant): %s' % (look, count, words, '; '.join(told))] * bool(count)
    return faults


def _found_again(found, left, said=()):
    """What the normal screen after the page left holds against the one the page found, `said` under its lines - the
    red lines the pages said on the tube's screen, a closing's and a page's own (`reds.said_again`) -: its lines - in
    the window and its scrollback - and the cursor's place among them."""
    was, now = found['normal'], left['normal']
    lines, cursor = was['lines'] + list(said), [was['cursor'][0], was['cursor'][1] + len(said)]
    faults = []
    if now['lines'] != lines:
        first = next((k for k, (a, b) in enumerate(zip(now['lines'], lines)) if a != b),
                     min(len(now['lines']), len(lines)))
        shown = '\n'.join(now['lines'][first:first + UNLIKE]) or '(none)'
        meant = lines[first] if first < len(lines) else '(none)'
        faults.append('left: the normal screen not the one the page found: %d lines for %d, the first unlike at %d: '
                      '%r for %r' % (len(now['lines']), len(lines), first, shown, meant[:60]))
    return faults + ([] if now['cursor'] == cursor else ['left: the cursor at %s for %s' % (now['cursor'], cursor)])


def _given_back(screen):
    """What the screen after the page left holds against it: a mode of the terminal's not given back."""
    modes, kitty = screen['modes'], screen['kitty']
    faults = [] if screen['buffer'] == 'normal' else ['left: on the %s screen still' % screen['buffer']]
    faults += [] if modes['showCursor'] else ['left: the cursor hidden still']
    faults += [] if modes['mouseTrackingMode'] == 'none' else ['left: the mouse reported still (%s)' % modes['mouseTrackingMode']]
    faults += ['left: pastes bracketed still'] if modes['bracketedPasteMode'] else []
    faults += ['left: a synchronized update open'] if modes['synchronizedOutputMode'] else []
    if not WINDOWS:                     # a pseudoconsole asks for the focus itself, and keeps it asked
        faults += ['left: the focus reported still'] if modes['sendFocusMode'] else []
        faults += [] if not (kitty['flags'] or kitty['mainStack']) else ['left: the kitty protocol pushed still (%s)' % kitty]
    return faults


def _ran(seen):
    """What the run `seen` holds against the page: its exit, its frames and their updates, the shell's screen it
    found looked at before it opened."""
    faults = [] if seen['exit'] == 0 else ['the page left with %s' % seen['exit']]
    look_s = seen.get('look_s', FRAMES_S)
    faults += [] if seen['framed'] else ['fewer than %d frames in %.0f s at a look' % (FRAMES, look_s)]
    faults += [] if seen['begun'] == seen['ended'] else ['%d synchronized updates begun, %d ended' % (seen['begun'], seen['ended'])]
    found = seen['found']
    return faults + ([] if found['buffer'] == 'normal' and found['normal']['lines'][-1:] == [PROMPT + TYPED] else [
        "found: the shell's screen not seen before the page opened (%s)" % found['buffer']])


def _shown(seen):
    """What the looks while the page stood open (OPENED) hold against it: each drawn whole and held to its frame, each
    window dragged to filled, each page switched to shown."""
    faults = []
    for look in (look for look in OPENED if look in seen):
        faults += _drawn(look, seen[look]) + _whole(look, seen[look + ' held'])
    for look, size in DRAGGED:
        faults += [] if seen[look]['lines'][-1].strip() else ['%s: the last row of %d by %d empty' % (look, *size)]
        faults += [] if seen[look]['edge'] else ['%s: no row reaches the last column of %d by %d' % (look, *size)]
    return faults + ['switched: %s never shown' % band for band, shown in seen['switched to'] if not shown]


def _keyed(seen):
    """What the open page's keys hold against it off Windows - whose keys come as its console's records, the
    protocol never asked: the kitty protocol pushed, the focus reported."""
    if WINDOWS:
        return []
    from terminal.ui import kitty
    told = seen['open']['kitty']['flags']
    faults = [] if told == kitty.FLAGS else ['open: the kitty protocol at %d, %d pushed' % (told, kitty.FLAGS)]
    return faults + ([] if seen['open']['modes']['sendFocusMode'] else ['open: the focus not reported'])


def judged(seen, said=()):
    """What `seen` (`read`) holds against the page: [] where xterm.js shows it whole, the shell's screen given back as
    found with `said` under its lines (`_found_again`)."""
    if not seen['opened']:
        return ['the page never opened in the %.0f s waited: ' % seen.get('waited', OPEN_S)
                + ' / '.join(line for line in seen.get('found', {}).get('lines', ()) if line.strip())[-400:]]
    return (_ran(seen) + _shown(seen) + _keyed(seen) + _given_back(seen['left'])
            + _found_again(seen['found'], seen['left'], said))


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('words', nargs='*', default=['--simulated'], help="python -m terminal's own words")
    parser.add_argument('--vscode', action='store_true', help="Windows: VS Code's own conpty.dll")
    parser.add_argument('--conpty', help='Windows: a conpty.dll to make the pseudoconsole with')
    parser.add_argument('--mark', default=OPEN, help='a word the page shows once open: %s' % OPEN)
    parser.add_argument('--screen', metavar='FILE', help='the screen as xterm.js drew it open, kept there')
    args, words = parser.parse_known_args(argv)
    conpty = args.conpty
    if args.vscode:
        from tools.dev import conpty_frames
        conpty = conpty_frames.vscode_conpty() or sys.exit("xterm_read: no conpty.dll of VS Code's found")
    seen = read((sys.executable, '-X', 'utf8', '-m', 'terminal', *args.words, *words), HOST, conpty=conpty, mark=args.mark)
    if seen is None:
        print('xterm_read: no xterm.js here - VS Code installed, or node on PATH and tools/dev/xterm_js.py run')
        return 2
    if args.screen:
        with open(args.screen, 'w', encoding='utf-8', newline='\n') as f:
            f.write('\n'.join(seen['open']['lines']) + '\n')
    faults = judged(seen)
    print('xterm_read: %s; %s' % (seen['runtime'], ('the pseudoconsole %s' % conpty) if conpty else 'the system\'s terminal'))
    print('xterm_read: %.1f frames a second, %d synchronized updates' % (seen['fps'], seen['ended']))
    for fault in faults:
        print('  ' + fault)
    print('xterm_read: ' + ('red: %d faults' % len(faults) if faults else 'xterm.js shows the page whole'))
    return 1 if faults else 0


if __name__ == '__main__':
    sys.exit(main())
