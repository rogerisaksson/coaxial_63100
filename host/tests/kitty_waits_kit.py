"""A page waited on in vain, and Enter typed at a hold's first word (test_views_kitty)."""
import contextlib
import os
import sys
import tempfile
import threading
from unittest import mock

from tools import HOST
from tools.dev import stood, xterm_js, xterm_judged, xterm_read
from tools.dev.job_limit import bounded
from tools.dev.typed_at import Typed

#: What the program that is no page says as it is started, nothing after it.
STANDS = '\nhere the program stands\n'
#: A hold whose keys open LATE_S after they are asked for, Enter typed as its prompt shows; how long a hold may take to
#: hear it, s by hand - in a relay's job what is left of its limit (`job_limit.bounded`).
PROMPT, LATE_S, HEARD_S = 'ready? ', 0.5, 30.0
#: How long a program that stands does, s: longer than anything here waits for it.
STANDS_S = 3600.0
LATE = '''import sys, time
sys.path.insert(0, %r)
from terminal.ui import asked
opened = asked.Keys.__enter__


def late(keys):
    """The keys opened as a loaded host opens them."""
    time.sleep(%r)
    return opened(keys)


asked.Keys.__enter__ = late
asked.hold(%r)
''' % (HOST, LATE_S, PROMPT)
#: A program that says a line and stands, the line it stands at in a function of its own.
STUCK = '''import time


def it_waits():
    """The line the program stands at."""
    print('it stands', flush=True)
    time.sleep(%r)


it_waits()
''' % STANDS_S


@contextlib.contextmanager
def on_a_terminal(text):
    """The program `text` run on a terminal of its own (`typed_at.Typed`), closed after."""
    with tempfile.TemporaryDirectory(prefix='waits_', ignore_cleanup_errors=True) as kept:
        program = os.path.join(kept, 'program.py')
        with open(program, 'w', encoding='utf-8', newline='\n') as f:
            f.write(text)
        run = Typed((sys.executable, '-X', 'utf8', program), HOST, xterm_read.SIZE, dict(os.environ, PYTHONFAULTHANDLER='1'))
        try:
            yield run
        finally:
            run.close()


class Standing(Typed):
    """A terminal whose program echoes what is typed and says STANDS on the key that starts the page, ended then with
    `code` where the words it is run by name one."""

    def __init__(self, words, *_given, **_named):
        self.wrote, self._held, self._kept, self.code = bytearray(b'$ '), threading.Lock(), None, None
        self._console, self._pid = None, 0
        self.ends = int(words[-1]) if words[-1].isdigit() else None

    def type(self, text):
        self._heard((STANDS if text == xterm_read.GO else text).encode('ascii'))
        self.code = self.ends if text == xterm_read.GO else self.code

    def _code(self):
        return self.code

    def close(self):
        """No program to kill."""


class Screen:
    """What was written, as the lines of a screen: `xterm_js.Xterm`'s."""

    def __init__(self, *_given):
        self.held = b''

    def write(self, data):
        self.held += data

    def seen(self, _seconds=None):
        return {'lines': self.held.decode('ascii').splitlines()}

    def close(self):
        """No process to end."""


def test_a_page_that_never_shows_is_told_by_its_screen(report):
    """A program that says a line and stands, no page, and one that ends then: `xterm_read.read` ends at the first wait
    that comes to nothing and tells what it waited for, the code of one that ended and what stood on the screen - it went
    on through the looks, each wait taking what was left of the relay's limit, and the job was cut with nothing said."""
    runtime = xterm_js.Runtime('', (), {}, 'none')
    with (mock.patch.object(xterm_read, 'Typed', Standing), mock.patch.object(xterm_read, 'bounded', lambda _most: 0.0),
          mock.patch.object(xterm_js, 'Xterm', Screen), mock.patch.object(xterm_js, 'runtime', lambda: runtime)):
        faults = [xterm_judged.judged(xterm_read.read(words, HOST, {})) for words in (('no', 'page'), ('no', 'page', '3'))]
    waited, screen = 'the page, open or held: not in the 0 s waited; ', 'on the screen: $ python -m terminal / here the program stands'
    report.check('a page that never shows is told by what was waited for, its end and its screen', faults == [
        [waited + screen + '; at what it will not say'], [waited + 'the program ended with 3; ' + screen]], faults)


def test_a_program_that_stands_says_where(report):
    """A program that stands on a terminal is told with the line each of its threads stands at (`stood.told`), and ended by
    it: a page's stop in the gate left its screen alone to read."""
    with on_a_terminal(STUCK) as run:
        stands = run.until(('it stands',), bounded(HEARD_S))
        said, code = stood.told(run, ['its screen']), run.ended(bounded(HEARD_S))
    report.check('a program that stands says the line it stands at, and ends', stands is not None and code is not None
                 and said.startswith('on the screen: its screen; at ') and ':7 it_waits' in said, (said, code))


def test_a_hold_hears_enter_typed_at_its_first_word(report):
    """A failed page's hold (`asked.hold`), its keys slow to open, Enter typed as its prompt shows: heard - the prompt
    shown before the keys were read, a tty let go of what was typed between the two (`tty.setcbreak`'s flush)."""
    with on_a_terminal(LATE) as run:
        asked = run.until((PROMPT.strip(),), bounded(HEARD_S))
        run.type(xterm_read.GO)
        waited = bounded(HEARD_S)
        code = run.ended(waited)
    report.check('a hold hears Enter typed at its first word: left with %s in the %.0f s waited' % (code, waited),
                 asked is not None and code == 0, run.shown()[-400:])
