"""The machines' control systems compiled behind the front page: its entries greyed till each is done.

The pages that lay a machine's control system say which (their COMPILED: the robot, a craft). As its front page opens the
terminal asks of each whether all its page asks for is here - its parts' C, their libraries, its solids, the cores
(`tools.sim.warmed.behind`) -, and compiles those behind, one after another in a process of its own (`start`): the crafts
first, the robot last, one that is asked for before the rest (`sooner`). What each waits for is kept here (STATE) for the
front page to show on the machine's entry, greyed and not chosen till all of it is here (`busy`, `said`); sources that move
under an open terminal, a pull's, have it asked again (`look`); the terminal on its way out ends it (`stop`).

    compiling.start(['robot', 'quad'])      # asked beside the page; those behind compiled apart, told here as they go
    compiling.busy('robot')                 # whether it waits yet: asked, queued or compiled
    compiling.sooner('quad')                # queued, it is compiled next
    compiling.look(['robot', 'quad'])       # asked again where the sources have moved since
    compiling.slow('quad')                  # what of it stays Python's own on this machine, said on its entry
    compiling.said('robot')                 # 'COMPILING ROBOT: STANDING: 12 OF 34 BUILT ON 6 CORES  0:41', None when done
    compiling.glance()                      # 'COMPILING HELIQUAD' behind a turning cell: a page's corner says it (`ui.rate`)
    compiling.stop()                        # the compile ended, its machines left as they stand
"""
import subprocess
import threading
import time

#: {machine: [its compile's share, its last step's text, when the compile began (time.monotonic)]} while its compile
#: is under way; a machine not here is done or was never behind.
STATE: dict = {}
LOCK = threading.Lock()
#: What an entry says while it is not known whether all it asks for is here, and while another's is compiled.
ASKED, WAITING = 'LOOKING WHAT IS BUILT', 'QUEUED'
NOT_BUILT = 'C NOT BUILT: RUNS IN PYTHON, SLOWLY'
#: {machine: why some of it runs in Python here, its compile done or broken off}: what its entry says then.
SLOW: dict = {}
#: What the sources were as the machines were last asked for (`warmed.moved`).
_SEEN: list = [None]
#: The compile's process while it runs and the machines it compiles, generation counter, and one-shot atexit
#: guard plus reap timeout (s).
RUN: list = [None]
ITS: list = [()]
_GEN: list = [0]
_ATEXIT: list = [False]
_STOP_WAIT_S = 1.0
#: The braille spinner in front of a compiling row or pre-menu bar, SPIN_HZ frames a second.
SPIN, SPIN_HZ = '\u28fe\u28fd\u28fb\u28bf\u287f\u28df\u28ef\u28f7', 10.0
#: How often a page asks what its processes build, s, and what they said last.
LOOKS_S = 0.25
_LOOKED: dict = {'at': float('-inf'), 'own': (0, 0)}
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
    'heliquad': ('raster',),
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
    """Each of `machines` asked beside the page whether all it asks for is here (`warmed.behind`), its entry waiting for the
    answer, and those behind compiled in a process of their own, fast crafts ahead of the slower robot so aircraft never
    sit behind humanoid builds: the thread that does, None where a compile is under way."""
    from tools.sim import warmed
    asked = [m for m in dict.fromkeys(machines) if m in warmed.MACHINES and m != warmed.ROBOT] + [m for m in (warmed.ROBOT,) if m in machines]
    began = time.monotonic()
    with LOCK:
        if RUN[0] is not None:
            return None
        gen = _GEN[0]
        STATE.update({m: [0.0, ASKED, began] for m in asked})
    asking = threading.Thread(target=_asked, args=(asked, gen), name='compiling', daemon=True)
    asking.start()
    return asking


def _asked(asked, gen):
    """Each of `asked` let go where all it asks for is here, the rest compiled: of the generation `gen`, or nobody's any more."""
    from tools.sim import warmed
    _SEEN[0], late = warmed.moved(), []
    try:
        for machine in asked:
            late += warmed.behind([machine])
            with LOCK:
                if machine not in late and _GEN[0] == gen:
                    STATE.pop(machine, None)
    except Exception:                       # what is asked of the sources may fail as they are written: nothing waits for it
        with LOCK:
            for machine in asked:
                STATE.pop(machine, None)
        raise
    _noted(set(asked) - set(late))
    _begun(late, gen)


def _noted(machines):
    """What of each of `machines` stays Python's own here, and that one is behind though its compile is over, kept for its entry (`slow`)."""
    from tools.cores import marks
    from tools.sim import warmed
    late = set(warmed.behind(machines))
    for machine in machines:
        many = len(marks.numpys(None if machine == warmed.ROBOT else machine))
        SLOW[machine] = NOT_BUILT if machine in late else '%d OF THE PARTS IN PYTHON' % many if many else ''


def _begun(ordered, gen):
    """The compile of the machines `ordered` begun in that order, and read from a thread into STATE."""
    import atexit
    from tools.sim import warmed
    began = time.monotonic()
    with LOCK:
        if not ordered or RUN[0] is not None or _GEN[0] != gen:
            return
        STATE.update({m: [0.0, WAITING, began] for m in ordered})
        run = RUN[0] = warmed.started(ordered)
        ITS[0] = tuple(ordered)
        if not _ATEXIT[0]:
            # Windows ends no child with its parent: a terminal closed mid-compile left it building on.
            atexit.register(stop)
            _ATEXIT[0] = True
    threading.Thread(target=read, args=(run, ordered), name='compiling', daemon=True).start()


def look(machines):
    """`machines` asked for again (`start`) where the sources have moved since they were: a pull under an open terminal left
    every entry said done, and the craft chosen flew on numpy's own, x0.2 of real time, till its C was built."""
    from tools.sim import warmed
    with LOCK:
        still = RUN[0] is None and not any(machine in STATE for machine in machines)
    if still and _SEEN[0] is not None and warmed.moved() != _SEEN[0]:
        start(machines)


def sooner(machine):
    """`machine` compiled next where it waits behind others: the compile ended where it is - what it has built is kept - and
    begun again with that one first."""
    with LOCK:
        its = [m for m in ITS[0] if m in STATE]
        if STATE.get(machine, (0.0, ''))[1] != WAITING or its[:1] == [machine]:
            return
    stop(holds=its)
    with LOCK:
        gen = _GEN[0]
    _begun([machine] + [m for m in its if m != machine], gen)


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
            ours = RUN[0] is run
        if ours:
            _noted(behind)
        with LOCK:
            if RUN[0] is run:
                for m in behind:
                    STATE.pop(m, None)
                RUN[0], ITS[0] = None, ()


def busy(machine):
    """Whether `machine` waits yet: asked what it misses, queued or compiled."""
    with LOCK:
        return machine in STATE


def slow(machine):
    """Why some of `machine` runs in Python on this host though its compile is over, '' where nothing does."""
    return SLOW.get(machine, '')


def said(machine, now=None):
    """What `machine`'s entry says while it waits - for an answer, for its turn, for its compile's last step - and for how
    long, None when it is done."""
    with LOCK:
        got = STATE.get(machine)
    if got is None:
        return None
    _share, text, began = got
    seconds = int((time.monotonic() if now is None else now) - began)
    return '%s%s: %s  %d:%02d' % ('' if text in (ASKED, WAITING) else 'COMPILING ', machine.upper(), text, seconds // 60, seconds % 60)


def glance(now=None):
    """What a page's corner says while C is compiled for this terminal, behind it or by its own processes (`under_way`), a braille cell turning before it; '' where none is."""
    from tools.cores import under_way
    at = time.monotonic() if now is None else now
    if at - _LOOKED['at'] >= LOOKS_S or at < _LOOKED['at']:
        _LOOKED.update(at=at, own=under_way.told())
    with LOCK:
        names = [name.upper() for name, (_share, text, _began) in STATE.items() if text != ASKED]
    built, python = _LOOKED['own']
    names += ['%d C PARTS' % built] * (built > 0)
    said_ = ['COMPILING ' + ' '.join(names)] * bool(names) + ['%d PARTS IN PYTHON' % python] * (python > 0)
    return '%s %s' % (SPIN[int(at * SPIN_HZ) % len(SPIN)], ', '.join(said_)) if said_ else ''


def stop(holds=()):
    """The compile ended where it runs: its machines left as they stand, compiled again when next behind - its own
    entries let go, but those that one begun anew `holds`, and not those a warm-up still building (`note`) holds."""
    with LOCK:
        _GEN[0] += 1
        run, its = RUN[0], ITS[0]
        RUN[0], ITS[0] = None, ()
        for m in [*its, *(m for m, (_share, text, _began) in STATE.items() if text == ASKED)]:
            STATE.pop(m, None)
        STATE.update({m: [0.0, WAITING, time.monotonic()] for m in holds})
    if run is None:
        return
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
