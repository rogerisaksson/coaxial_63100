"""The machines' control systems compiled behind the front page: its entries greyed till each is done.

The pages that lay a machine's control system say which (their COMPILED: the robot, a craft). The terminal starts one
compile for those behind their sources as its front page opens (`start`, `tools.sim.warmed` in a process of its own),
the crafts first, the robot last; each step it says is kept here (STATE) for the front page to show on the machine's entry, greyed and
not chosen till its machine is done (`busy`, `said`); the terminal on its way out ends it (`stop`).

    compiling.start(['robot', 'quad'])      # those behind compiled apart, told here as they go
    compiling.busy('robot')                 # whether its compile is under way
    compiling.said('robot')                 # 'ROBOT: STANDING: 12 OF 34 BUILT ON 6 CORES  0:41', None when done
    compiling.quiet(True)                   # a page opened: the compile on at the lowest priority beside it
    compiling.stop()                        # the compile ended, its machines left as they stand
"""
import subprocess
import threading
import time

#: {machine: [its compile's share, its last step's text, when the compile began (time.monotonic)]} while its compile
#: is under way; a machine not here is done or was never behind.
STATE: dict = {}
LOCK = threading.Lock()
#: The compile's process while it runs and the machines it compiles, generation counter, and one-shot atexit
#: guard plus reap timeout (s).
RUN: list = [None]
ITS: list = [()]
_GEN: list = [0]
_ATEXIT: list = [False]
_STOP_WAIT_S = 1.0
#: The compiler's niceness while a page draws, and while none does, off Windows.
NICE_QUIET, NICE_LOUD = 19, 10
#: The braille spinner in front of a compiling row or pre-menu bar, SPIN_HZ frames a second.
SPIN, SPIN_HZ = '\u28fe\u28fd\u28fb\u28bf\u287f\u28df\u28ef\u28f7', 10.0
#: Shared C11 / 3D warmup targets per page name (`board`: `native://` C11 firmware/world,
#: `raster`: `raster.c` 3D engine & Braille C11, `mesh`: STL board decimates & shadowmap).
PAGE_WARMED = {
    'session': ('board',),
    'imu': ('board', 'raster', 'mesh'),
    'angle': ('board',),
    'adc': ('board',),
    'motor': ('board',),
    'thermal_observer': ('board', 'raster', 'mesh'),
    'humanoid': ('raster',),
    'quad': ('raster',),
    'helicopter': ('raster',),
    'ornithopter': ('raster',),
    'aerobat': ('raster',),
    'atlas': ('raster',),
}


def needs_of(page):
    """Tuple of compile/warmup target keys that `page` waits on while active in `STATE`."""
    own = getattr(page, 'COMPILED', None)
    extra = PAGE_WARMED.get(getattr(page, 'NAME', ''), ())
    return ((own,) if own is not None else ()) + tuple(t for t in extra if t != own)


def note(target, text, share=0.0):
    """Record or update an in-process C11 or mesh compile step for `target` in `STATE`."""
    now = time.monotonic()
    with LOCK:
        if target in STATE:
            STATE[target][:2] = [share, text]
        else:
            STATE[target] = [share, text, now]


def done(target):
    """Clear `target` from `STATE` once its compile or preload finishes."""
    with LOCK:
        STATE.pop(target, None)


def start(machines):
    """`machines` behind their sources compiled in a process of its own, fast crafts ahead of the
    slower robot so aircraft never sit behind humanoid builds, read from a thread into STATE."""
    import atexit
    from tools.sim import warmed
    with LOCK:
        if RUN[0] is not None:
            return []
        gen = _GEN[0]
    behind = warmed.behind(machines)
    if not behind:
        return []
    ordered = [m for m in behind if m != warmed.ROBOT] + [m for m in behind if m == warmed.ROBOT]
    began = time.monotonic()
    with LOCK:
        if RUN[0] is not None or _GEN[0] != gen:
            return []
        STATE.update({m: [0.0, 'WAITING', began] for m in ordered})
        run = RUN[0] = warmed.started(ordered)
        ITS[0] = tuple(ordered)
        if not _ATEXIT[0]:
            # Windows ends no child with its parent: a terminal closed mid-compile left it building on.
            atexit.register(stop)
            _ATEXIT[0] = True
    threading.Thread(target=read, args=(run, ordered), name='compiling', daemon=True).start()
    return ordered


def read(run, behind):
    """`run`'s lines into STATE as they come, each machine let go at its end - its last line's, or the run's -, while
    `run` is the compile's: stopped, its reader read on 0.6-0.9 s and let go the machines a compile begun since had
    put in STATE, their entries chosen while that one compiled them."""
    from tools.sim import warmed

    def step(machine, share, text):
        with LOCK:
            if RUN[0] is not run:
                return
            for m in behind[:behind.index(machine)] if machine in behind else ():
                STATE.pop(m, None)
            if machine in STATE:
                STATE[machine][:2] = [share, text]
    def done(machine):
        with LOCK:
            if RUN[0] is run:
                STATE.pop(machine, None)
    try:
        warmed.told(run, step, done)
    except ValueError:                      # `stop` closes what is read here: the end of a compile stopped, no fault
        with LOCK:
            if RUN[0] is run:
                raise
    finally:
        with LOCK:
            if RUN[0] is run:
                for m in behind:
                    STATE.pop(m, None)
                RUN[0], ITS[0] = None, ()


def busy(machine):
    """Whether `machine`'s compile is under way."""
    with LOCK:
        return machine in STATE


def blocking(machine):
    """Whether `machine` is actively compiling right now (not merely queued behind another page)."""
    with LOCK:
        got = STATE.get(machine)
    return got is not None and got[1] != 'WAITING'


def said(machine, now=None):
    """What `machine`'s entry says while its compile is under way - its last step and the time the compile has
    stood -, None when it is done."""
    with LOCK:
        got = STATE.get(machine)
    if got is None:
        return None
    _share, text, began = got
    seconds = int((time.monotonic() if now is None else now) - began)
    return '%s: %s  %d:%02d' % (machine.upper(), text, seconds // 60, seconds % 60)


def quiet(on):
    """The compile under way at the lowest priority while a page runs (`on`): it builds on beside the page - not
    stopped to be begun again from its start as the page is left, a pull's restamp every machine's again - and below
    normal back at the front page, the pace it had where the relay's jobs run below normal too. A process it starts
    takes its priority as it starts; on POSIX it only goes lower."""
    with LOCK:
        run = RUN[0]
    if run is None or run.poll() is not None:
        return
    import os
    import psutil
    low = (psutil.IDLE_PRIORITY_CLASS if on else psutil.BELOW_NORMAL_PRIORITY_CLASS) if os.name == 'nt' else (
        NICE_QUIET if on else NICE_LOUD)
    try:
        tree = [psutil.Process(run.pid)]
        tree += tree[0].children(recursive=True)
    except psutil.Error:
        return
    for proc in tree:
        try:
            proc.nice(low)
        except psutil.Error:
            pass


def stop():
    """The compile ended where it runs: its machines left as they stand, compiled again when next behind - its own
    entries let go, not those a warm-up still building (`note`) holds."""
    with LOCK:
        _GEN[0] += 1
        run, its = RUN[0], ITS[0]
        RUN[0], ITS[0] = None, ()
        for m in its:
            STATE.pop(m, None)
    if run is not None:
        if run.poll() is None:
            from tools.dev import focus
            focus.kill_tree(run.pid)
            try:
                run.kill()
            except OSError:
                pass
        if run.stdout is not None:
            try:
                run.stdout.close()
            except OSError:
                pass
        try:
            run.wait(timeout=_STOP_WAIT_S)
        except (OSError, subprocess.TimeoutExpired):
            pass
