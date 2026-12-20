"""A relay's job's limit as the job is told it, and the watchdog that fires before it."""
import faulthandler
import os
import time
from typing import Callable

#: A job out of time: its Python processes' stacks said this long before its tree is killed, s.
SAY_S = 10.0


#: A relay's job's limit, s, in its environment; '' none (--measure).
LIMIT = 'COAXIAL_JOB_S'


def left(seconds: float | Callable[[], float]) -> float | None:
    """`seconds` (a callable's, asked then); in a relay's job (LIMIT) what is left SAY_S before the relay's limit,
    at the host's measured pace (`runner.limit`), None where it sets none."""
    limit = os.environ.get(LIMIT)
    if limit is None:
        return seconds() if callable(seconds) else seconds
    if not limit:
        return None
    import psutil
    gone = float(limit) - (time.time() - psutil.Process().create_time())
    return gone - SAY_S if gone > SAY_S else gone


def told(timeout: float | None) -> str:
    """`timeout` as LIMIT says it to a job: its seconds, '' where the relay sets none."""
    return str(timeout or '')


def watchdog(seconds: float | Callable[[], float]):
    """Every thread's stack printed and the process gone `left(seconds)` on: a hung suite says where, and its
    emulators go with it (tools.emu.emulator's job object)."""
    if (after := left(seconds)) is not None and after > 0.0:
        faulthandler.dump_traceback_later(after, exit=True)
