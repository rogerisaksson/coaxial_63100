"""No module of the robot's has its running threads read by a timer with no lock (test_layout)."""
import ast
import glob
import io
import os

from layout_wmi_kit import LOADED

#: faulthandler's timer: every thread's stack read from a thread of C's while they run on. A call's frame or code let go
#: under it is read as it goes, an access violation: a process of Python 3.12 or 3.14 that calls 400 deep was gone within
#: its first dumps, 6 of 6, and the terminal's own watch ended the terminal. `terminal.ui.frame_watch` says them held.
TIMER, MODULE = 'dump_traceback_later', 'faulthandler'


def _timed(tree):
    """The lines of the module `tree` that take the timer, by its module or by its own name."""
    return [node.lineno for node in ast.walk(tree)
            if (isinstance(node, ast.Attribute) and node.attr == TIMER)
            or (isinstance(node, ast.ImportFrom) and node.module == MODULE and any(a.name == TIMER for a in node.names))]


def timed(host):
    """['path:line'] of LOADED's modules under `host` that take the timer."""
    out = []
    for path in sorted(p for d in LOADED for p in glob.glob(os.path.join(host, *d.split('/'), '**', '*.py'), recursive=True)):
        with io.open(path, encoding='utf-8') as fh:
            text = fh.read()
        if TIMER in text:
            out += ['%s:%d' % (os.path.relpath(path, host).replace(os.sep, '/'), line) for line in _timed(ast.parse(text))]
    return out


def test_no_module_has_its_threads_read_unheld(r):
    """No module the robot's processes load has faulthandler's timer read its threads: the watch of a page's frames ended
    the terminal by it."""
    found = timed(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    r.check('no module of the robot has its running threads read by a timer that holds no lock', not found, '; '.join(found[:4]))
