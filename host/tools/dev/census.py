"""The machine's census: its cores and threads, its free commit, who lives, a tree's processes.

    census.physical_cores(), census.threads()     # the machine's - a container's, its own
    census.free_commit_gb()                       # the commit charge free before the page file (Windows)
    census.ram_gb(), census.commit_gb()           # the RAM, the commit charge a run may count on
    census.console()                              # whether this process's console answers (Windows)
    census.alive(pid)                             # whether the process lives
    taken = census.Snapshot()                     # every process and its parent, read once
    taken.tree(pids, own)                         # the live processes in the trees `pids` root, less `own`'s
    taken.held_gb(taken.tree([pid]))              # what a tree holds now, GB

The relay and the machine's ledger ask it (tools.dev.focus, tools.dev.ledger), and so do the batch's widths and
the host's pace (tools.dev.background, tools.dev.machine_detector).
"""
import collections
import ctypes
import functools
import importlib.util
import os
import subprocess
from contextlib import suppress

#: A gibibyte, bytes; where Linux tells of a process, by its number.
GIB, PROC = 2 ** 30, '/proc'
STAT = PROC + '/%s/stat'
#: Whether a process's start can be read here (psutil): setup's own python, before its packages, reads none.
CLOCKED = importlib.util.find_spec('psutil') is not None
#: What a process of Windows is told to have ended on while it runs; the right to ask one that.
STILL_ACTIVE, MAY_ASK = 259, 0x1000


@functools.lru_cache(maxsize=None)
def counted():
    """(physical cores, logical processors) of those Linux gives this process's control group - a container's, not
    its host's: its cores as sysfs pairs their threads (`placed.given`, `placed.topology`) -; None where none is told:
    another system, no cpuset."""
    from machine.process import placed
    mask = placed.given()
    found = placed.topology()[0] if mask else []
    return (len(found), bin(mask).count('1')) if found else None


@functools.lru_cache(maxsize=None)
def threads():
    """The machine's logical processors: its control group's where Linux tells them (`counted`), else the system's
    count."""
    told = counted()
    return told[1] if told else (os.cpu_count() or 1)


@functools.lru_cache(maxsize=None)
def physical_cores():
    """The machine's physical cores: its control group's where Linux tells them (`counted`), else psutil's count
    where it is installed, Windows' own (Win32_Processor), else the logical count."""
    told = counted()
    if told:
        return told[0]
    try:
        import psutil
        return psutil.cpu_count(logical=False) or os.cpu_count() or 1
    except ImportError:
        pass
    if os.name == 'nt':
        with suppress(OSError, ValueError, subprocess.TimeoutExpired):
            said = subprocess.run(
                ['powershell', '-NoProfile', '-Command',
                 '(Get-CimInstance Win32_Processor | Measure-Object -Property NumberOfCores '
                 '-Sum).Sum'], capture_output=True, text=True, timeout=30).stdout
            return max(1, int(said.strip()))
    return os.cpu_count() or 1


class _Status(ctypes.Structure):
    """MEMORYSTATUSEX - its class made once: made a call, a guard asking five times a second grew by each one."""
    _fields_ = [('length', ctypes.c_uint32), ('load', ctypes.c_uint32)] + [
        (name, ctypes.c_uint64) for name in ('phys', 'phys_free', 'commit', 'commit_free',
                                             'virtual', 'virtual_free', 'extended')]


def _status():
    """The machine's memory as Windows tells it (GlobalMemoryStatusEx); None off Windows or where it tells none."""
    if os.name != 'nt':
        return None
    status = _Status(length=ctypes.sizeof(_Status))
    return status if ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(status)) else None


def _cushion(status):
    """The page file's bytes in the commit charge's limit: a cushion, no room to spend. Counted free, the relay filled it and
    the machine paged on its SSD; a runner's disk is thrown away with it, and there it counts."""
    return 0 if os.environ.get('GITHUB_ACTIONS') else max(0, status.commit - status.phys)


def free_commit_gb():
    """The commit charge still free before the page file, GB, 0 once in it; None off Windows."""
    status = _status()
    return None if status is None else max(0, status.commit_free - _cushion(status)) / GIB


def free_ram_gb():
    """The physical RAM available without paging, GB; None where neither psutil nor Windows tells the RAM."""
    try:
        import psutil
        return psutil.virtual_memory().available / GIB
    except ImportError:
        status = _status()
        return None if status is None else status.phys_free / GIB


def ram_gb():
    """The machine's physical RAM, GB; None where neither psutil nor Windows tells it."""
    try:
        import psutil
        return psutil.virtual_memory().total / GIB
    except ImportError:
        status = _status()
        return None if status is None else status.phys / GIB


def commit_gb():
    """The commit charge a run may count on, GB: the limit less the page file (`_cushion`); None off Windows."""
    status = _status()
    return None if status is None else (status.commit - _cushion(status)) / GIB


def console():
    """Whether this process has a console that answers (Windows': its code page told): begun in one, a process
    lives on when the console's host is killed - with who started the process -, and each process started in that
    console after ends at once, 0xC0000142. False with none, and off Windows."""
    return os.name == 'nt' and bool(ctypes.windll.kernel32.GetConsoleCP())


def _ended_on(pid):
    """What process `pid` of Windows ended on, STILL_ACTIVE while it runs; None for one that is not there, or not to be asked."""
    k = ctypes.windll.kernel32
    k.OpenProcess.argtypes = [ctypes.c_uint32, ctypes.c_int, ctypes.c_uint32]
    k.OpenProcess.restype = ctypes.c_void_p
    k.GetExitCodeProcess.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32)]
    k.GetExitCodeProcess.restype = ctypes.c_int
    k.CloseHandle.argtypes = [ctypes.c_void_p]
    k.CloseHandle.restype = ctypes.c_int
    handle = k.OpenProcess(MAY_ASK, 0, pid)
    if not handle:
        return None
    code = ctypes.c_uint32()
    ok = k.GetExitCodeProcess(ctypes.c_void_p(handle), ctypes.byref(code))
    k.CloseHandle(ctypes.c_void_p(handle))
    return code.value if ok else None


def _alive_on_windows(pid):
    """`alive` by what the process ended on: its number stands in the system's list till a core has torn it down, a quarter of a second on a busy one."""
    code = _ended_on(pid)
    if not CLOCKED:
        return code == STILL_ACTIVE
    import psutil
    return code in (None, STILL_ACTIVE) and bool(psutil.pid_exists(pid))


def alive(pid):
    """Whether process `pid` lives: one that has ended does not, though its parent has not reaped it and its number
    answers a signal still - a container whose first process reaps none kept two ended helpers so, and they filled its
    width for good."""
    if os.name == 'nt':
        return _alive_on_windows(pid)
    if not CLOCKED:
        with suppress(OSError):
            os.kill(pid, 0)
            return True
        return False
    import psutil
    with suppress(psutil.NoSuchProcess):
        return psutil.Process(pid).status() != psutil.STATUS_ZOMBIE
    return False


def alive_since(pid, at):
    """Whether process `pid` lives and is the one that lived at `at` (a wall time): a pid the system gave again to a
    process started after `at` is another's - a build's marker whose writer was killed named a pid Windows had
    given to msedge.exe, SystemSettings.exe and EpicWebHelper.exe, and every process asking for those libraries
    waited on it for good."""
    if not alive(pid):
        return False
    try:
        import psutil
    except ImportError:
        return True
    try:
        return psutil.Process(pid).create_time() <= at
    except psutil.Error:
        return False


class _Entry(ctypes.Structure):
    """PROCESSENTRY32 - its class made once, as `_Status`'."""
    _fields_ = [('size', ctypes.c_ulong), ('usage', ctypes.c_ulong), ('pid', ctypes.c_ulong), ('heap', ctypes.c_size_t),
                ('module', ctypes.c_ulong), ('threads', ctypes.c_ulong), ('parent', ctypes.c_ulong),
                ('base', ctypes.c_long), ('flags', ctypes.c_ulong), ('exe', ctypes.c_char * 260)]


#: Windows' walk of the machine's processes, typed once on a library instance of this module's own. Typed a call on
#: the interpreter's shared one, with a class made anew each time, two threads reading the machine at once set
#: each other's argument types and one's read failed (ctypes.ArgumentError): a relay that weighs its jobs beside
#: its asks, the containers' bookings each on a thread.
def _walk() -> 'ctypes.CDLL | None':
    """kernel32 with the walk's argument types set, once; none off Windows."""
    if os.name != 'nt':
        return None
    k = ctypes.WinDLL('kernel32')
    k.CreateToolhelp32Snapshot.argtypes, k.CreateToolhelp32Snapshot.restype = [ctypes.c_uint32] * 2, ctypes.c_void_p
    k.Process32First.argtypes, k.Process32First.restype = [ctypes.c_void_p, ctypes.POINTER(_Entry)], ctypes.c_int
    k.Process32Next.argtypes, k.Process32Next.restype = [ctypes.c_void_p, ctypes.POINTER(_Entry)], ctypes.c_int
    k.CloseHandle.argtypes, k.CloseHandle.restype = [ctypes.c_void_p], ctypes.c_int
    return k


_WALK = _walk()


#: The process a container engine's own machine is on Windows, as its name begins: WSL's.
_ENGINE = b'vmmem'


def _parents_read():
    """Each process's parent as this system keeps them, where there is no snapshot to walk."""
    if not os.path.isdir(PROC):         # macOS keeps no /proc: the system's own table, as psutil reads it, or ps
        try:
            import psutil
        except ImportError:             # setup's own python, before its packages
            rows = subprocess.run(['ps', '-Ao', 'pid=,ppid='], capture_output=True, text=True, timeout=30).stdout.splitlines()
            return {int(pid): int(parent) for pid, parent in map(str.split, rows)}, []
        return {process.pid: process.info['ppid'] or 0 for process in psutil.process_iter(['ppid'])}, []
    out = {}
    for name in filter(str.isdigit, os.listdir(PROC)):
        with suppress(OSError, ValueError, IndexError), open(STAT % name, encoding='utf-8') as f:
            out[int(name)] = int(f.read().rsplit(')', 1)[1].split()[1])
    return out, []


def _parents():
    """({pid: its parent's} of every process on the machine, the pids of a container engine's own machine)."""
    if _WALK is None:
        return _parents_read()
    k = _WALK
    raw = k.CreateToolhelp32Snapshot(2, 0)
    if not raw or raw == ctypes.c_void_p(-1).value:
        return {}, []
    snap, e, out, engine = ctypes.c_void_p(raw), _Entry(), {}, []
    e.size = ctypes.sizeof(_Entry)
    try:
        ok = k.Process32First(snap, ctypes.byref(e))
        while ok:
            out[e.pid] = e.parent
            if e.exe.startswith(_ENGINE):
                engine.append(e.pid)
            ok = k.Process32Next(snap, ctypes.byref(e))
    finally:
        k.CloseHandle(snap)
    return out, engine


class Snapshot:
    """Every process on the machine and its parent, read once: an ask of the ledger reads every job's tree off the
    one (`focus.tally`). Read a booking - psutil's children, a scan of every process each - an ask took 15 ms a
    job booked, 467 ms with 28, under the ledger's lock, and the relays' batons waited on it in a convoy."""

    #: How many this process has read: a test counts an ask's.
    count = 0

    def __init__(self):
        Snapshot.count += 1
        (self.parents, self.engine), self.began = _parents(), {}
        self.kids = collections.defaultdict(list)
        for pid, parent in self.parents.items():
            self.kids[parent].append(pid)

    def _since(self, pid):
        """When process `pid` began, read once; None where it is gone or untold."""
        if pid not in self.began:
            self.began[pid] = None
            with suppress(ImportError):
                import psutil
                with suppress(psutil.Error):
                    self.began[pid] = psutil.Process(pid).create_time()
        return self.began[pid]

    def started(self, pid):
        """The processes `pid` started: those that name it their parent and began after it, both starts read. Windows
        keeps the number of a parent that is gone and gives it to another process: read by number alone, a job of a few
        held 221 processes; and one gone between the walk and the read vouches for none - a job's process at the
        number wininit.exe names, ended as it was read, took every service on the desk into the job: 199 processes,
        36.4 GB. By number alone where no start is read at all (`CLOCKED`)."""
        if not self.kids[pid]:
            return []
        mine = self._since(pid)
        if mine is None:
            return [] if CLOCKED else list(self.kids[pid])
        return [kid for kid in self.kids[pid] if (self._since(kid) or 0.0) >= mine]

    def tree(self, pids, own=()) -> set[int]:
        """The live processes in the trees `pids` root: a job's children - the robot's planner, an emulator's
        Renode - are cores it holds too; counted by its own process alone, a batch of 28 batons held 282. Less
        those of `own` and what they start, counted by the cores booked for them: counted twice, two groups of
        two cores no longer fit a runner's four threads."""
        todo, seen = [pid for pid in pids if pid in self.parents], set(own)
        while todo:
            pid = todo.pop()
            todo += self.started(pid) if pid not in seen else []
            seen.add(pid)
        return seen - set(own)

    def held_gb(self, pids):
        """The private bytes the processes `pids` hold now, together, GB, one read of each - resident where none are
        told (POSIX) -; None unread (no psutil). Each one's own peak, summed, was no moment's: peaks apart read as one.
        The most a relay's job held is the system's count of it (`background.Counted`)."""
        try:
            import psutil
        except ImportError:
            return None
        held = 0
        for pid in pids:
            with suppress(psutil.Error):
                info = psutil.Process(pid).memory_info()
                held += getattr(info, 'private', info.rss)
        return held / GIB
