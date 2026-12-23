#!/usr/bin/env python3
"""A page on a terminal of its own as VS Code's terminal shows it: read by xterm.js, judged.

    python -X utf8 tools/dev/xterm_read.py                     # the front page (python -m terminal --simulated)
    python -X utf8 tools/dev/xterm_read.py quad --simulated --mark EXIT    # a page, by a word of its open screen
    python -X utf8 tools/dev/xterm_read.py --vscode            # Windows: in VS Code's own pseudoconsole (conpty.dll)
    python -X utf8 tools/dev/xterm_read.py --screen FILE       # the screen as xterm.js drew it, kept

The page runs on a pseudo-terminal (a pty; on Windows a pseudoconsole, as VS Code runs it) with the environment
VS Code's terminal gives; every byte it writes goes to xterm.js (headless, VS Code's own where installed), and
what xterm.js answers is typed back at it. The screen is asked for when the page stands open, after its window
is dragged to RESIZED, and when the page has left on LEAVE: `judged` holds each against what a whole terminal
shows - the alternate screen taken and given back, every glyph the cells the page counts for it, Braille drawn,
the new window filled, the keys' and the mouse's modes given back - and tells the frames a second xterm.js got.
"""
import argparse
import os
import sys
import threading
import time

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import HOST  # noqa: E402
from tools.dev import xterm_js  # noqa: E402
from tools.dev.fresh import LEAVE_S, OPEN, OPEN_S, SIZE  # noqa: E402
from tools.dev.job_limit import bounded  # noqa: E402
from tools.dev.typed_at import Typed  # noqa: E402

#: The window dragged to, cells; the frames waited for at each look, and how long they may take by hand, s - in a
#: relay's job no longer than what is left of its limit (`job_limit.bounded`).
RESIZED, FRAMES, FRAMES_S = (120, 36), 60, 120
#: How often the page's bytes are handed to xterm.js, s; the key that leaves a page.
FEED_S, LEAVE = 0.002, 'q'
#: A frame's synchronized update (DEC 2026), as the page's writer begins and ends each.
SYNC_BEGIN, SYNC_END = b'\x1b[?2026h', b'\x1b[?2026l'
#: What VS Code's terminal tells a program of itself; a POSIX terminal's name beside.
VSCODE, NAMED = {'TERM_PROGRAM': 'vscode', 'COLORTERM': 'truecolor'}, {'TERM': 'xterm-256color'}
WINDOWS = os.name == 'nt'
#: The looks, in their order; the glyph xterm.js puts for bytes that are no character; Braille's first and last.
LOOKS, NO_CHARACTER, BRAILLE = ('open', 'resized', 'left'), '\ufffd', ('\u2801', '\u28ff')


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

    def close(self):
        """The feeding stopped, what is left handed on."""
        self._stop.set()
        self._thread.join()
        self.passed()


def rate(ends):
    """Frames a second over the frame ends `ends`; 0.0 for fewer than two."""
    return (len(ends) - 1) / (ends[-1] - ends[0]) if len(ends) > 1 and ends[-1] > ends[0] else 0.0


def _looked(run, term, fed, seen, mark):
    """`seen` filled: whether the page opened, each of LOOKS, the frames a second at the first, its exit code."""
    seen['waited'] = bounded(OPEN_S)
    seen['opened'] = bool(run.until((mark,), seen['waited']))
    seen['look_s'] = bounded(FRAMES_S)
    seen['framed'] = fed.frames(FRAMES, seen['look_s'])
    seen['fps'] = rate(fed.ends[-FRAMES:])
    seen['open'] = term.seen()
    term.resize(RESIZED)
    run.drag(RESIZED)
    seen['look_s'] = bounded(FRAMES_S)
    seen['framed'] = fed.frames(FRAMES, seen['look_s']) and seen['framed']
    seen['resized'] = term.seen()
    run.type(LEAVE)
    seen['exit'] = run.ended(bounded(LEAVE_S))
    fed.close()
    seen['left'] = term.seen()
    said = run.said()
    seen['begun'], seen['ended'] = said.count(SYNC_BEGIN), said.count(SYNC_END)


def read(words, root, env=None, conpty=None, mark=OPEN):
    """What xterm.js saw of the program `words` run from `root` on a terminal of SIZE: {'runtime', 'opened', 'framed',
    'fps', 'exit', 'begun', 'ended', and each of LOOKS: its screen (`xterm_js.Xterm.seen`)}; None where no xterm.js
    is here (`xterm_js.runtime`). `mark`: the word that tells the page open; `conpty`: `typed_at.Typed`'s."""
    runtime = xterm_js.runtime()
    if runtime is None:
        return None
    env = dict(os.environ if env is None else env, **VSCODE, **({} if WINDOWS else NAMED))
    seen: dict = {'runtime': runtime.what}
    term = xterm_js.Xterm(SIZE, lambda reply: run.type(reply), runtime)
    run = Typed(words, root, SIZE, env, conpty=conpty)
    fed = Fed(run, term)
    try:
        _looked(run, term, fed, seen, mark)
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


def judged(seen):
    """What `seen` (`read`) holds against the page: [] where xterm.js shows it whole."""
    if not seen['opened']:
        return ['the page never opened in the %.0f s waited: ' % seen.get('waited', OPEN_S)
                + ' / '.join(line for line in seen.get('open', {}).get('lines', ()) if line.strip())[-400:]]
    faults = [] if seen['exit'] == 0 else ['the page left with %s' % seen['exit']]
    look_s = seen.get('look_s', FRAMES_S)
    faults += [] if seen['framed'] else ['fewer than %d frames in %.0f s at a look' % (FRAMES, look_s)]
    faults += [] if seen['begun'] == seen['ended'] else ['%d synchronized updates begun, %d ended' % (seen['begun'], seen['ended'])]
    faults += _drawn('open', seen['open']) + _drawn('resized', seen['resized'])
    resized = seen['resized']
    faults += [] if resized['lines'][-1].strip() else ['resized: the last row of %d by %d empty' % RESIZED]
    faults += [] if resized['edge'] else ['resized: no row reaches the last column of %d by %d' % RESIZED]
    if not WINDOWS:                     # Windows' keys come as its console's records, the protocol never asked
        from terminal.ui import kitty
        told = seen['open']['kitty']['flags']
        faults += [] if told == kitty.FLAGS else ['open: the kitty protocol at %d, %d pushed' % (told, kitty.FLAGS)]
        faults += [] if seen['open']['modes']['sendFocusMode'] else ['open: the focus not reported']
    return faults + _given_back(seen['left'])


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
