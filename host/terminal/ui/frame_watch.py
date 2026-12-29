"""A page's frame past STALL_S: every thread's stack said onto STALL_LOG, the page going on.

    watch = frame_watch.begun()      # the log opened, a line naming the run in it; None where it cannot be
    watch.armed()                    # a frame begun: the stacks said once it has stood STALL_S
    watch.let_go()                   # the frame done: nothing said of it from here
    watch.close()                    # no frame watched, the log closed

A thread of Python's says them, the interpreter's lock held (`faulthandler.dump_traceback`): no other thread runs Python
meanwhile, what is read lies still. faulthandler's own timer (`dump_traceback_later`) reads them from a thread that holds
no lock. The code a frame let go of was then read as it went, and the watch ended the terminal it watched: SHAFT ANGLE
gone by an access violation in 3 of 3 with the watch falling in a frame's drawing, none in 6 in its wait for the beat.
"""
import datetime
import faulthandler
import os
import sys
import threading
import time
from contextlib import suppress

#: A frame of a page in a console past STALL_S has every thread's stack appended to STALL_LOG (`tools.render.stalls` reads
#: it): HUMANOID froze as the mouse moved on the bench, and not here in 300 frames under 6 070 sweeps.
STALL_S = 3.0
STALL_LOG = os.path.join(os.environ.get('LOCALAPPDATA') or os.path.expanduser('~/.cache'), 'coaxial_63100',
                         'stalls.txt')


class Watch:

    """A page's frames, one after another, each said onto `log` once where it stands STALL_S. The page's thread alone
    writes when the frame under way is `due`, the watch's own alone reads it."""

    def __init__(self, log):
        self.log, self.due, self._over = log, None, threading.Event()
        self._thread = threading.Thread(target=self._watched, name='frame watch', daemon=True)
        self._thread.start()

    def armed(self):
        """A frame begun: due STALL_S from now."""
        self.due = time.monotonic() + STALL_S

    def let_go(self):
        """The frame done: none due."""
        self.due = None

    def close(self):
        """No frame watched from here; the log closed once what is being said of one is."""
        self.let_go()
        self._over.set()
        self._thread.join()
        self.log.close()

    def _watched(self):
        """The watch's thread: asleep till the frame under way is due, that frame said once, till `close`."""
        said = None
        while not self._over.wait(self._rest(said)):
            due = self.due
            if due not in (None, said) and time.monotonic() >= due:
                said = due
                self._say()

    def _rest(self, said):
        """s till the frame under way is due; STALL_S where there is none, or it is `said`: one begun meanwhile is due
        no sooner."""
        due = self.due
        return STALL_S if due in (None, said) else max(0.0, due - time.monotonic())

    def _say(self):
        """Every thread's stack onto the log, headed as faulthandler heads its timer's."""
        self.log.write('Timeout (%s)!\n' % datetime.timedelta(seconds=STALL_S))
        self.log.flush()
        faulthandler.dump_traceback(file=self.log, all_threads=True)


def _opened():
    """STALL_LOG open to append, a line naming the run in it; None where it cannot be."""
    log = None
    try:
        os.makedirs(os.path.dirname(STALL_LOG), exist_ok=True)
        log = open(STALL_LOG, 'a', encoding='utf-8')
        log.write('%s %s\n' % (time.strftime('%Y-%m-%d %H:%M:%S'), ' '.join(sys.argv)))
        log.flush()
    except OSError:
        if log is not None:
            with suppress(OSError):
                log.close()
        return None
    return log


def begun():
    """A watch on this run's page, saying onto STALL_LOG; None where that cannot be opened."""
    log = _opened()
    return None if log is None else Watch(log)
