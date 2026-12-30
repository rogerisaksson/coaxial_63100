"""`python -m terminal`: the loader, guarded so a crew's spawned worker importing it runs nothing.

This interpreter's own cores are laid first (`tools.cores.first`), said where a compiler is at them: whatever is
imported after loads them. A page named on the command line has its drawing's process (its AHEAD) started next, before
the loader's own imports take their 0.27 s: opened by name, it finds its drawing that much nearer up.
A module installed here that fails to import is named, with why, and setup's page asks to update
(tools/setup/page.py `failed`): no traceback ends the terminal there.
"""
import atexit
import contextlib
import importlib
import os
import sys

#: What the process answers with: 1 till the loader has said, as after an error it did not answer for.
ANSWER = [1]


def _gone():
    """The last of what Python runs at its exit: the process ended with its answer, the C libraries' own exit handlers
    not run. A thread beside the page may stand in one yet - Mesa's LLVM building the GPU context the raster warms on,
    longest for a new user, whose shader cache is empty - and torn down under it ended the terminal by a segfault,
    a leaving in 90 on an ARM Linux."""
    mp_util = sys.modules.get('multiprocessing.util')
    if mp_util is not None:
        mp_util._exit_function()
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.flush()
        except (AttributeError, OSError, ValueError):       # none, or closed: nothing to say it to
            pass
    os._exit(ANSWER[0])


def _answered(main):
    """`main` run to its answer, or to the one it leaves by: the process' exit code."""
    try:
        code = main()
    except SystemExit as e:
        code = e.code
        if isinstance(code, str):
            print(code, file=sys.stderr)
            code = 1
    return int(code or 0)


@contextlib.contextmanager
def _told():
    """What tells the shell that a compiler is at the first cores: the tube is not up yet. On a terminal its line is erased once
    they are laid: a page leaves the screen it found."""
    from tools.setup import console
    shown = []

    def compiling(names):
        """The line; on a terminal no wider than it is: one that ran over would be two to erase."""
        line = 'compiling %s: their C is newer than their builds' % names
        on = sys.stderr.isatty() and console.takes_escapes(console.ERROR_HANDLE)
        print(line[:console.size()[0] - 1] if on else line, end='' if on else '\n', file=sys.stderr, flush=True)
        shown.append(on)
    try:
        yield compiling
    finally:
        if any(shown):
            print('\r' + console.ERASED, end='', file=sys.stderr, flush=True)


def _drawing_first(argv):
    """The named page's drawing started now, where the name is a module of pages/ with an AHEAD;
    a smoke run's never."""
    named = next((word for word in argv if not word.startswith('-')), None)
    try:
        page = importlib.import_module('terminal.pages.' + named) if named else None
    except (ImportError, ValueError):
        return
    drawing = getattr(page, 'AHEAD', None)
    if drawing is not None and '--frames' not in argv:
        from terminal.ui import ahead
        ahead.keep(*drawing)


def _begun():
    """The page or the menu run, its exit code in ANSWER; what does not import told with how to lay it."""
    atexit.register(_gone)                  # before any other is, so after them all
    try:
        from tools.cores import first
        with _told() as compiling:
            first.laid(compiling)
        if sys.stdin.isatty() and '--frames' not in sys.argv:
            from machine.process import placed, tether
            placed.interactive()
            tether.watch()          # a terminal closed whose console no longer answers ends the page all the same
        _drawing_first(sys.argv[1:])
        from .loader import main
    except Exception as fault:      # a module installed here that does not import: named, and setup asked to lay it
        from tools.setup import current, page
        told = current.failing(fault)
        if told is None:            # the checkout's own code: its traceback is the answer
            raise
        ANSWER[0] = page.failed(told, sys.argv[1:])
    else:
        ANSWER[0] = _answered(main)


if __name__ == '__main__':
    _begun()
