"""Whether this process runs the code its tree holds, and the terminal begun again where it does not.

    code_loaded.moved()         # {module: its file's digest now} of the loaded whose files hold another text, {} while none
    code_loaded.again(argv)     # the terminal on `argv` run on the tree as it stands: its answer
"""
import os
import subprocess
import sys

import psutil

from tools import HOST
from tools.cores import beside

#: What a terminal answers with whose tree's code has moved under it: to be begun again.
AGAIN = 66
#: Set for a terminal that another waits for, which begins the next.
WAITED_FOR = 'COAXIAL_TERMINAL_WAITED_FOR'
#: {module: (its file, that file's digest as it was loaded), () for one of no tree's}; when this process began, ns.
_LOADED: dict = {}
_BEGAN_NS = int(1e9 * psutil.Process().create_time())


def _told(path, top):
    """(`path`, its digest: '' where it is newer than this process), () where it is no source under `top`."""
    if not (path.endswith('.py') and os.path.normcase(os.path.abspath(path)).startswith(top)):
        return ()
    digest = beside.holds(path)
    return path, digest if digest and os.stat(path).st_mtime_ns <= _BEGAN_NS else ''


def moved(folder=HOST):
    """{module: its file's digest now} of those loaded from `folder` whose files hold another text than they were loaded of."""
    top = os.path.normcase(os.path.join(folder, ''))
    for name in [name for name in sys.modules if name not in _LOADED]:
        _LOADED[name] = _told(getattr(sys.modules.get(name), '__file__', None) or '', top)
    now = {name: beside.holds(held[0]) for name, held in _LOADED.items() if held}
    return {name: digest for name, digest in now.items() if digest != _LOADED[name][1]}


def _answered(command):
    """What the terminal run by `command` answers; Ctrl+C is its own to hear."""
    from machine.process import tether
    with subprocess.Popen(command, env=dict(os.environ, **{WAITED_FOR: '1'})) as ran:
        tether.hold(ran)
        while True:
            try:
                return ran.wait()
            except KeyboardInterrupt:
                continue


def again(argv, command=None):
    """The terminal run on `argv` as this one was begun (`command`), anew each time it asks for that: its answer."""
    if os.environ.get(WAITED_FOR):
        return AGAIN
    begun = command or sys.orig_argv[:len(sys.orig_argv) - len(sys.argv[1:])]
    answer = AGAIN
    while answer == AGAIN:
        answer = _answered([*begun, *argv])
    return answer
