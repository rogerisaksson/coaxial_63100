"""A page's frame past its time: its stacks said and the page alive (test_views_terminal)."""
import io
import os
import subprocess
import sys
import tempfile
import threading
import time

from tools import HOST
from tools.dev.job_limit import bounded
from tools.render.stalls import TIMEOUT

#: The watch's time in these, s, for the pages' own 3; a page's period here, s.
SHORT_S, PERIOD_S = 0.2, 0.05
#: A stalled draw: how long it stands, s, three of SHORT_S; how long by hand it stands on till its stack is in the log,
#: s - in a relay's job what is left of its limit (`job_limit.bounded`): the watch's thread is a loaded host's to wake.
STOOD_S, NAMED_S = 0.6, 5.0
#: That page's draws, and which of them stalls.
DRAWS, STALLED = 3, 2
#: How often the log is looked at for a word, s; how much of its end a red check tells, characters.
LOOK_S, TOLD = 0.01, 300
#: A page at work: its watch's time and how long each of its frames works past it, s, how many, how deep their calls go;
#: what it says drawn to its end, and how long it is given by hand, s. Read by a timer that holds no lock those calls ended
#: the process at every other frame.
SOON_S, WORK_S, FRAMES, DEEP, DRAWN, PAGE_S = 0.1, 0.25, 10, 400, 'drawn to the end', 60.0
AT_WORK = '''import io, sys, time
from rich.console import Console
from terminal.ui import frame_watch, screen
frame_watch.STALL_S, frame_watch.STALL_LOG = %r, sys.argv[1]


def down(left):
    return 0 if left == 0 else 1 + down(left - 1)


def working_draw():
    end = time.perf_counter() + %r
    while time.perf_counter() < end:
        down(%r)
    return 'a frame'


screen.run_view(Console(file=io.StringIO()), True, %r, %r, working_draw, scroll_keys=False)
print(%r)
''' % (SOON_S, WORK_S, DEEP, PERIOD_S, FRAMES, DRAWN)


def _read(path):
    """The log at `path`; '' where there is none."""
    try:
        with open(path, encoding='utf-8') as f:
            return f.read()
    except OSError:
        return ''


def test_a_stalled_frame_leaves_its_stack(report):
    """A page in a console whose frame stands past STALL_S appends every thread's stack to its
    stall log, the stalled call named: HUMANOID froze as the mouse moved on the bench, not here."""
    from rich.console import Console
    from terminal.ui import frame_watch, screen
    was, drawn = (frame_watch.STALL_S, frame_watch.STALL_LOG), []
    with tempfile.TemporaryDirectory() as tmp:
        log = os.path.join(tmp, 'stalls.txt')

        def stalled_draw():
            drawn.append(len(drawn))
            if len(drawn) == STALLED:     # stood past STALL_S, and on till its stack is in the log where the host is late
                time.sleep(STOOD_S)
                until = time.monotonic() + bounded(NAMED_S)
                while 'stalled_draw' not in _read(log) and time.monotonic() < until:
                    time.sleep(LOOK_S)
            return 'frame %d' % len(drawn)
        frame_watch.STALL_S, frame_watch.STALL_LOG = SHORT_S, log
        try:
            screen.run_view(Console(file=io.StringIO()), True, PERIOD_S, DRAWS, stalled_draw, scroll_keys=False)
        finally:
            frame_watch.STALL_S, frame_watch.STALL_LOG = was
        text = _read(log)
    report.check('a frame past STALL_S leaves the stack of its stalled draw', 'stalled_draw' in text, text[-TOLD:])


def test_a_frame_at_work_past_its_time_is_said_and_its_page_goes_on(report):
    """A page whose every frame works past STALL_S, its calls coming and going, is said and drawn to its end: the watch
    that read them with no lock held ended the terminal by an access violation, its screen given back and nothing said."""
    with tempfile.TemporaryDirectory() as tmp:
        log = os.path.join(tmp, 'stalls.txt')
        ran = subprocess.run([sys.executable, '-X', 'utf8', '-c', AT_WORK, log], cwd=HOST, stdin=subprocess.DEVNULL,
                             capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=bounded(PAGE_S))
        text = _read(log)
    said = text.count(TIMEOUT)
    report.check('a page whose every frame works past STALL_S is drawn to its end', ran.returncode == 0 and DRAWN in ran.stdout,
                 'exit %#x, %d frames said; %s' % (ran.returncode & 0xffffffff, said, ran.stderr[-TOLD:]))
    report.check('its frames said, each once at the most, the call at work named', 0 < said <= FRAMES and ' in down' in text,
                 '%d of %d said: %s' % (said, FRAMES, text[-TOLD:]))


def test_a_frame_done_in_time_is_not_said(report):
    """Frames begun and done inside STALL_S leave no word, one that is not does, and the watch's thread ends with it."""
    from terminal.ui import frame_watch
    was = frame_watch.STALL_S
    with tempfile.TemporaryDirectory() as tmp:
        log = os.path.join(tmp, 'stalls.txt')
        frame_watch.STALL_S = SHORT_S
        with open(log, 'a', encoding='utf-8') as kept:
            watch = frame_watch.Watch(kept)
            try:
                for _ in range(FRAMES):
                    watch.armed()
                    watch.let_go()
                time.sleep(2 * SHORT_S)
                quiet = _read(log)
                watch.armed()
                until = time.monotonic() + bounded(NAMED_S)
                while TIMEOUT not in _read(log) and time.monotonic() < until:
                    time.sleep(LOOK_S)
            finally:
                watch.close()
                frame_watch.STALL_S = was
        told = _read(log).count(TIMEOUT)
    left = [t.name for t in threading.enumerate() if t.name == 'frame watch']
    report.check('frames done in time leave no word; one that stands is said once; the watch gone with its page',
                 quiet == '' and told == 1 and not left, (quiet[-TOLD:], told, left))
