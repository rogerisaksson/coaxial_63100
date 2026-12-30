"""One heavy tool at a time on a desk: CAD, finite elements and flow wait their turn.

    background.guarded(8.0, alone=True)     # the first thing a heavy tool asks as it is started by hand: held to 8 GB, and alone
    heavy.turn(8.0, 'fe_net')               # ... the turn itself, for as long as this process lives

The relays share a desk by its ledger (`tools.dev.ledger`), a job a core and none past the commit. A tool started by hand asked nobody: three voxel solves on
the card, a law's compilation and four sessions' suites went at once, 30 jobs on 24 cores, and the desk stood still. So such a tool waits till no other
session's is running, then books its cores and its commit beside the relays' jobs, that are fewer meanwhile. The system lets the turn go with the process,
whatever ends it. What the tool starts is of its turn; a relay's own job has been let in already; a runner is nobody's desk.
"""
import atexit
import json
import os

from tools.dev import background, census
from tools.dev.bookings import LEDGER, Locked, nested

#: What a tool that has the turn tells those it starts; the lock all of a desk's take, and who has it.
TURN, LOCK, WHOSE = 'COAXIAL_HEAVY_TURN', '.heavy', '.heavy-whose'
#: How its booking's name begins in the ledger.
KIND = 'heavy-'
#: The cores a heavy tool is booked at: a solve's threads and its kernel's.
CORES = 4
_HELD: list = []


def whose(ledger=LEDGER):
    """(the name of the tool that has the turn, its process), or None where none that lives has."""
    try:
        with open(os.path.join(ledger, WHOSE), encoding='utf-8') as f:
            told = json.load(f)
    except (OSError, ValueError):
        return None
    return (told['name'], told['pid']) if census.alive(told['pid']) else None


def excused():
    """Why this process needs no turn, '' where it does: it has one, a relay let it in, or the machine is a runner."""
    return 'has it' if _HELD or os.environ.get(TURN) else 'a runner' if background.runner() else 'of a relay' if nested() else ''


def turn(most_gb, name, say=print):
    """The desk's one heavy turn taken for `name`, at `most_gb`, and kept till this process ends; waited for, told once whom for. Whether it had to be taken."""
    if excused():
        return False
    from tools.dev import ledger
    before = whose()
    if before is not None:
        say('%s waits for its turn: %s (process %d) is the desk\'s heavy tool now' % (name, *before))
    lock = Locked(LOCK)
    lock.__enter__()
    with open(os.path.join(LEDGER, WHOSE), 'w', encoding='utf-8') as f:
        json.dump({'name': name, 'pid': os.getpid()}, f)
    booking = ledger.reserved(min(CORES, background.widths()[-1]), most_gb, KIND + name, say=lambda what: say('%s, its turn come, is %s' % (name, what)))
    booking.__enter__()
    _HELD.extend((lock, booking))
    atexit.register(booking.__exit__)
    os.environ[TURN] = str(os.getpid())
    return True
