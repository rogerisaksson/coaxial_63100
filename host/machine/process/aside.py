"""A process beside the robot's loop: a module of this tree served apart, asks pickled down its stdin.

The robot's page's worker is daemonic and may have no children of multiprocessing's (`machine.process.apart`): what
it runs beside itself is a subprocess, `python -m module`, its stdout its answers' alone. The robot's planner, its
camera's map and its vision run so (`machine.way.planner`, `machine.eyes.camera`, `machine.eyes.vision`).

    aside = Aside('machine.eyes.vision', 'its vision')   # spawned at its first ask, or `start` sooner
    aside.send(ask); answer = aside.recv()          # an answer waited for
    aside.heard(answers)                            # or each onto a queue as it comes, None once it ended
    aside.close()
    serve(answer, ready)                            # the module's own loop: `ready` said first where given
"""
import atexit
import os
import pickle
import subprocess
import sys
import threading
from typing import Any

from machine.process import placed, tether
from machine.errors import MachineError

#: This tree's host directory: where `python -m machine.*` finds its packages.
HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
#: No answer said before the first ask (`serve`), EOF reap grace (s), and parent watchdog env and poll (s).
SILENT = object()
PARENT_ENV = 'COAXIAL_ASIDE_PPID'
_REAP_EOF_WAIT_S, _PARENT_POLL_S = 0.2, 1.0
_PROC_STAT = '/proc/%d/stat'
_SHARED_LOCK = threading.Lock()
_LIVE: set[int] = set()
CLAIMED: list = [0, None]
#: {an aside: what holds the core it has to itself}, and how many cores the host is to have left to its pages for that.
OWN: dict = {}
KEPT = 6


def _own_core(owner):
    """A core for the aside of `owner` alone, its processors, where the host has more than KEPT left; 0 where not. The robot's planners, its wear and its camera's map shared one
    thread: each waited for the others, and the robot's loop for it, up to 1.6 s."""
    mask, held = placed.claim() if placed.free_processors().bit_count() > KEPT else (0, None)
    if held is not None:
        OWN[id(owner)] = held
    return mask


def shared_env(owner):
    """An env carrying `placed.ASIDE`, the core the aside of `owner` is placed on: its own (`_own_core`), else one that
    the first live sibling claims for all of them."""
    with _SHARED_LOCK:
        _LIVE.add(id(owner))
        try:
            inherited = int(os.environ.get(placed.ASIDE, '0'), 16)
        except ValueError:
            inherited = 0
        if inherited:
            return None
        alone = _own_core(owner)
        if alone:
            return dict(os.environ, **{placed.ASIDE: '%x' % alone})
        mask, held = placed.claim() if CLAIMED[1] is None else (0, None)
        if mask and held is not None:
            CLAIMED[0], CLAIMED[1] = mask, held
        if CLAIMED[0]:
            return dict(os.environ, **{placed.ASIDE: '%x' % CLAIMED[0]})
    return None


def release_shared(owner):
    """Release `owner` from live sibling `Aside` processes, its own core with it, and free the shared core when none remain."""
    held, alone = None, []
    with _SHARED_LOCK:
        if owner is not None:
            _LIVE.discard(id(owner))
        alone += [OWN.pop(one) for one in ((id(owner),) if owner is not None else tuple(OWN)) if one in OWN]
        if (owner is None or not _LIVE) and CLAIMED[1] is not None:
            held = CLAIMED[1]
            CLAIMED[0], CLAIMED[1] = 0, None
    for one in (*alone, held):
        placed.free(one)


atexit.register(release_shared, None)


def _place_aside(fast: bool = False, wide: bool = False):
    """Place a sibling `Aside` process onto `placed.ASIDE` (fast SMT lane when `fast` is True), one that is `wide` onto a cache
    group of its own where the host has one to spare."""
    if wide and placed.spared() and placed.placed(cache=True):
        return True, True
    try:
        shared = int(os.environ.get(placed.ASIDE, '0'), 16)
    except ValueError:
        shared = 0
    ok = placed.placed(aside='fast' if fast else True)
    if not fast:
        return ok, not shared
    avail = sum(placed.cores())
    pool = (shared & avail) or shared
    return ok, (not shared) or bool(pool & ~(pool & -pool))


#: Where an aside with no process stands (`Aside._runs`): none begun yet, or let go for good.
UNBEGUN, CLOSED = 'unbegun', 'let go for good'
#: What an aside's process says first, up and warm (`serve`, `ready`): the first answer it owes.
BOOTED = 'booted'


class Aside:

    """`module` on a process of its own (`serve`), spawned at its first `send` or at `start`; `name` its
    errors'."""

    def __init__(self, module, name):
        self.module, self.name = module, name
        #: The process, UNBEGUN before there is one, CLOSED once let go for good (`start` begins it anew).
        self._runs: Any = UNBEGUN
        self._listening, self._lock = False, threading.Lock()

    @property
    def process(self) -> 'subprocess.Popen | None':
        """The process held, None with none."""
        return None if self._runs in (UNBEGUN, CLOSED) else self._runs

    @property
    def into(self):
        """The pipe its asks go down, None where no process is held."""
        return getattr(self.process, 'stdin', None)

    @property
    def out(self):
        """The pipe its answers come up, None where no process is held."""
        return getattr(self.process, 'stdout', None)

    def _spawn_unlocked(self):
        if self.process is None:
            env = shared_env(self)
            spawn_env = dict(os.environ if env is None else env, **{PARENT_ENV: str(os.getpid())})
            try:
                p = subprocess.Popen([sys.executable, '-m', self.module], stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, cwd=HOST, env=spawn_env, close_fds=True)
            except BaseException:
                release_shared(self)
                raise
            assert p.stdin is not None and p.stdout is not None
            tether.hold(p)
            self._runs, self._listening = p, False

    def start(self):
        """The process spawned, where it is not yet; itself."""
        with self._lock:
            self._spawn_unlocked()
        return self

    def send(self, ask):
        """`ask` down its stdin, pickled whole first: one write, not the pickler's many."""
        blob = pickle.dumps(ask, protocol=pickle.HIGHEST_PROTOCOL)
        with self._lock:
            if self._runs == CLOSED:
                raise MachineError('%s took no ask: closed' % self.name)
            self._spawn_unlocked()
            into = self._runs.stdin
            try:
                into.write(blob)
                into.flush()
            except (OSError, ValueError, RuntimeError) as e:
                raise MachineError('%s took no ask: %s' % (self.name, e)) from e

    def recv(self):
        """The process's next answer, waited for; raises once it has ended."""
        assert self.out is not None
        try:
            return pickle.load(self.out)
        except (EOFError, OSError, pickle.UnpicklingError) as e:
            why = self.ended()
            self._reap(wait=_REAP_EOF_WAIT_S, to=UNBEGUN)
            raise MachineError(why) from e

    def heard(self, answers):
        """The process's answers onto the queue `answers` as they come, None once it has ended, by a thread of its own."""
        self._listening = True
        threading.Thread(target=_heard, args=(self.out, answers), daemon=True).start()

    def ended(self):
        """What its end said: its exit code, waited for."""
        p = self.process
        if p is None:
            return '%s ended, exit code None' % self.name
        try:
            code = p.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            code = 'still running'
        return '%s ended, exit code %s' % (self.name, code)

    @staticmethod
    def _cut(process):
        """`process` killed where its end was not reached in time: a write it never reads ends, its lock let go."""
        if process is not None and process.poll() is None:
            process.kill()

    @staticmethod
    def _farewell(into):
        """None down the process's pipe `into`, its word to end, and the pipe closed: one it has closed already is let be."""
        try:
            pickle.dump(None, into)
        except (OSError, ValueError, RuntimeError):
            pass
        finally:
            try:
                into.close()
            except (OSError, ValueError, RuntimeError):
                pass

    def _reap(self, wait=1.0, to=CLOSED):
        """The process let go, the aside left `to`: CLOSED, or UNBEGUN where the next ask begins another."""
        # A send may hold the lock in a write its process never reads, and the farewell below may stall alike:
        # past `wait` s the process is killed, so neither holds this close for ever.
        late = threading.Timer(wait, self._cut, (self.process,))
        late.daemon = True
        late.start()
        try:
            with self._lock:
                process, listening = self._runs, self._listening
                self._runs, self._listening = CLOSED if process == CLOSED else to, False
                if process in (UNBEGUN, CLOSED):
                    return
                self._farewell(process.stdin)
        finally:
            late.cancel()
        if not listening:
            try:
                process.stdout.close()
            except (OSError, ValueError):
                pass
        try:
            process.wait(timeout=wait)
        except subprocess.TimeoutExpired:
            process.kill()
            try:
                process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                pass
        finally:
            release_shared(self)

    def close(self, wait=1.0):
        """The process ended: None sent, stdin closed, `wait` s to exit, then killed and reaped."""
        self._reap(wait=wait)


def _heard(out, answers):
    """`out`'s answers onto `answers` as they come; None once it has ended. Not an Aside's method: a thread
    holding its owner kept its pipe open and its process alive, 105 of the robot's planners beside 28 runs."""
    try:
        while True:
            answers.put(pickle.load(out))
    except (EOFError, OSError, pickle.UnpicklingError):
        answers.put(None)
    finally:
        try:
            out.close()
        except OSError:
            pass


def _said(out, answer):
    """`answer` pickled onto `out`: whether it was heard. The asker gone - the robot's worker ended with an ask in
    flight, its pipe's reader closed - the write is refused: what is left unsaid goes to the null device, not into
    a traceback at this process's end."""
    try:
        pickle.dump(answer, out, protocol=pickle.HIGHEST_PROTOCOL)
        out.flush()
        return True
    except OSError:
        null = os.open(os.devnull, os.O_WRONLY)
        try:
            os.dup2(null, out.fileno())
        finally:
            os.close(null)
        return False


_PEEK_PIPE: list = []


def _spun_windows(inp, time, end):
    """Windows' pipe peeked at till there is something in it, or till `end`."""
    import ctypes
    import msvcrt
    from ctypes import wintypes
    if not _PEEK_PIPE:
        peek = ctypes.WinDLL('kernel32').PeekNamedPipe
        peek.argtypes = [wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD, ctypes.c_void_p,
                         ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p]
        _PEEK_PIPE.append(peek)
    peek = _PEEK_PIPE[0]
    handle, avail = msvcrt.get_osfhandle(inp.fileno()), wintypes.DWORD(0)
    avail_ref = ctypes.byref(avail)
    while time.perf_counter() < end:
        if not peek(handle, None, 0, None, avail_ref, None) or avail.value:
            return
    return


def _spun(inp, spin_s):
    """Up to `spin_s` s polled for an ask on the pipe `inp` reads before its read blocks, the pipe's end told at
    once: its asker's asks alternate with its answers, so its buffer holds none of the next."""
    if spin_s <= 0.0:
        return
    import time
    end = time.perf_counter() + spin_s
    if sys.platform == 'win32':
        return _spun_windows(inp, time, end)
    import select
    fd = inp.fileno()
    while time.perf_counter() < end:
        if select.select([fd], [], [], 0.0)[0]:
            return


def _posix_alive(pid):
    """Whether POSIX process `pid` lives and is not a zombie."""
    try:
        if os.path.isdir('/proc'):
            with open(_PROC_STAT % pid, encoding='utf-8') as f:
                return f.read().rsplit(')', 1)[1].split()[0] != 'Z'
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def _pid_alive(pid):
    """Whether process `pid` lives and is not a zombie, without importing `tools.*`."""
    try:
        import psutil
        return psutil.pid_exists(pid) and psutil.Process(pid).status() != psutil.STATUS_ZOMBIE
    except ImportError:
        pass
    except Exception:
        return False
    if os.name != 'nt':
        return _posix_alive(pid)
    import ctypes
    k = ctypes.windll.kernel32
    handle = k.OpenProcess(0x1000, 0, pid)
    if not handle:
        return False
    code = ctypes.c_uint32()
    ok = k.GetExitCodeProcess(ctypes.c_void_p(handle), ctypes.byref(code))
    k.CloseHandle(ctypes.c_void_p(handle))
    return bool(ok) and code.value == 259                                         # known(Windows: STILL_ACTIVE)


def _watch_parent():
    """End this aside process if the parent process named in `PARENT_ENV` is no longer alive."""
    raw = os.environ.get(PARENT_ENV, '')
    if not raw.isdigit():
        return
    ppid = int(raw)

    def _poll():
        import time
        while (os.name == 'nt' or os.getppid() == ppid) and _pid_alive(ppid):
            time.sleep(_PARENT_POLL_S)
        os._exit(0)

    threading.Thread(target=_poll, name='aside-parent-watch', daemon=True).start()


def serve(answer, ready=SILENT, spin=0.0, wide=False):
    """This process a module served: `ready` said first where given, then each ask off stdin answered on
    stdout, pickled; None, stdin's end or its asker gone (`_said`) ends it. This process's prints go to
    stderr: its stdout is its answers'. Placed a core apart from the robot's others (`placed`), on a cache group of
    its own where its work is `wide`, of many threads. Up to `spin` s
    after each answer its core kept awake, polling for the next ask (`_spun`): blocked on its pipe that long the core
    slept, and the robot's vision apart took a seated look in 980 us where its own process took 410."""
    _watch_parent()
    _held, alone = _place_aside(fast=spin > 0.0, wide=wide)
    spin_s = spin * float(alone)
    out, inp, sys.stdout = sys.stdout.buffer, sys.stdin.buffer, sys.stderr
    if ready is not SILENT and not _said(out, ready):
        return
    while True:
        try:
            _spun(inp, spin_s)
            ask = pickle.load(inp)
        except (EOFError, OSError, pickle.UnpicklingError):
            return
        if ask is None or not _said(out, answer(ask)):
            return
