"""A relay's job's limit, its rule and as the job is told it, and the watchdog that fires before it.

The rule is the standard library's alone: a job laying a probe's bounds before any environment reads it
(tools/dev/probed.py)."""
import faulthandler
import os
import time
from typing import Callable

from tools.dev.suites_named import LIVE_GYNOID, LIVE_MODEL

#: A job out of time: its Python processes' stacks said this long before its tree is killed, s; on Windows, where no job is
#: asked for them, a suite's own said this long before (`stacks_told`): past what its bounded waits have to say (`bounded`).
SAY_S, STACKS_S = 10.0, 5.0
#: s a suite runs at most: the live models' - a model's turns, the robot's loop's errands -, the rest's.
LIVE_MOST_S, MOST_S = 1200, 300
#: A job's limit over the seconds its suite is expected to take (`limited`): a renderer or a C compiler runs slower
#: relative to machine_detector.work() than the host that recorded work.json (test_camera at 307.8 s on a 306.2 s
#: limit, test_tick on ARM64).
LIMIT_X = 1.5


#: A relay's job's limit, s, in its environment; '' none (--measure). Whether the suite laid a watchdog of its own.
LIMIT, _OWN = 'COAXIAL_JOB_S', [False]


def timeout(name: str) -> int:
    """s a suite runs at most: LIVE_MOST_S the live models', MOST_S the rest."""
    return LIVE_MOST_S if name in (LIVE_MODEL, LIVE_GYNOID) else MOST_S


def limited(name: str, seconds: float) -> float:
    """s a job of suite `name` runs at most where it is expected to take `seconds`: LIMIT_X times those, `timeout`'s
    at least."""
    return max(timeout(name), LIMIT_X * seconds)


def _till(limit: str) -> float:
    """s till the relay cuts this job, `limit` s from its start."""
    import psutil
    return float(limit) - (time.time() - psutil.Process().create_time())


def left(seconds: float | Callable[[], float]) -> float | None:
    """`seconds` (a callable's, asked then); in a relay's job (LIMIT) what is left SAY_S before the relay's limit,
    at the host's measured pace (`runner.limit`), None where it sets none."""
    limit = os.environ.get(LIMIT)
    if limit is None:
        return seconds() if callable(seconds) else seconds
    if not limit:
        return None
    gone = _till(limit)
    return gone - SAY_S if gone > SAY_S else gone


def bounded(seconds: float) -> float:
    """s a wait inside a job may take: what is left till SAY_S before the relay's limit, `seconds` by hand - a wait that
    ends before the relay's cut says what it waited for, where a cut job says only where it stood. Those last seconds are
    no wait's: a second wait took them (`left`), the first's words cut with the job. A relay that measures sets no limit
    and loads its host as any does: a wait there may take a suite's MOST_S. On `seconds`, an idle desk's, two threads'
    800 turns of the interpreter ran out of 2.5 s on a loaded Mac, and their suite died with them."""
    limit = os.environ.get(LIMIT)
    if limit is None:
        return seconds
    return max(0.0, _till(limit) - SAY_S) if limit else max(seconds, float(MOST_S))


def told(timeout: float | None) -> str:
    """`timeout` as LIMIT says it to a job: its seconds, '' where the relay sets none."""
    return str(timeout or '')


def watchdog(seconds: float | Callable[[], float]):
    """Every thread's stack printed and the process gone `left(seconds)` on: a hung suite says where, and its
    emulators go with it (tools.emu.emulator's job object)."""
    if (after := left(seconds)) is not None and after > 0.0:
        _OWN[0] = True
        faulthandler.dump_traceback_later(after, exit=True)


def stacks_told():
    """Every thread's stack printed STACKS_S before the relay's cut, the process left to it, where that cut is a kill with
    no word of where the job stood: Windows' - off it the relay asks as it cuts (`focus.last_words`) -; not over a suite's
    own `watchdog`. The timer reads threads that run, no lock held, and may end the process it reads (`layout_unheld_kit`):
    one about to be cut has that to lose alone, and one that stands in C with the interpreter's lock is said by it too."""
    limit = os.environ.get(LIMIT)
    if os.name == 'nt' and limit and not _OWN[0] and (after := _till(limit) - STACKS_S) > 0.0:
        faulthandler.dump_traceback_later(after)
