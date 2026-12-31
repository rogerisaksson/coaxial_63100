"""How many parts of its C a terminal's processes build now, told each other by a file each.

    under_way.tell(2)                 # this process builds two now; 0, none
    under_way.told()                  # so many are being built by this terminal's processes: its own, its drawing's, its flight's

A page draws and flies in processes of its own beside the terminal, and each builds the C of what it meets (`tools.cores.held`); numpy goes on meanwhile, slower,
and nothing on the page said so. The terminal's processes know one another by its number (`placed.INTERACTIVE`); one of nobody's terminal - a relay's, a tool's - tells
no one.
"""
import contextlib
import os

from machine.process import placed
from tools import REPO

#: Where the files stand: a name is the terminal's process and the builder's, what it holds how many.
FOLDER = os.path.join(REPO, '.cache', 'under_way')


def _terminal():
    """The number of the terminal this process is of, '' for one that is of none."""
    return os.environ.get(placed.INTERACTIVE, '')


def tell(many):
    """This process builds so `many` parts now."""
    whose = _terminal()
    if not whose:
        return
    path = os.path.join(FOLDER, '%s_%d' % (whose, os.getpid()))
    with contextlib.suppress(OSError):              # a disk that takes no file: the page says nothing of it, and builds on
        if not many:
            os.remove(path)
            return
        os.makedirs(FOLDER, exist_ok=True)
        with open(path, 'w', encoding='ascii') as f:
            f.write('%d' % many)


def _read(path):
    """How many the file at `path` says, 0 where its process is gone - the file let go then - or it is being written."""
    from tools.dev import census
    try:
        if census.alive(int(path.rsplit('_', 1)[1])):
            with open(path, encoding='ascii') as f:
                return int(f.read() or 0)
        os.remove(path)
    except (OSError, ValueError):
        pass
    return 0


def told():
    """How many parts of their C this terminal's processes build now."""
    whose = _terminal()
    try:
        names = [name for name in os.listdir(FOLDER) if whose and name.startswith(whose + '_')]
    except OSError:
        return 0
    return sum(_read(os.path.join(FOLDER, name)) for name in names)
