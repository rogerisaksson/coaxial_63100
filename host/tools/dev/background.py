"""A batch below the pages: below-normal priority, off the cores a page keeps.

This process and every process it starts, held below so on Windows by a job: Renode raises itself above
normal and, inheriting below normal, ran there over the page. Off the page's cores by this process's own
processors, which those it starts inherit, and by telling the robot's placement them (`placed.GIVEN`): each of
the robot's processes takes a core of its own among them. The job's own affinity held every process on all of
them, none able to take one - the system moved each nine times a second among 40 of them.

A terminal page the user runs keeps the CPU it wants while suites and searches run on what is
left. That on a desk, where its user is; a CI runner (`runner`) is nobody's: its batch has the
machine - nothing kept, the priority it was started at, the width that does most work as its run
measures it (`widths`, `machine_detector.host`).

    from tools.dev import background; background.lower()
    background.cores()                       # the physical cores the batch is left
    background.widths()                      # the jobs at once it may run: (51,) here, (2, 4) on a runner
    background.guarded(most_gb=8.0)          # this process ends itself before it takes the machine's memory
    background.guarded(8.0, alone=True)      # ... and is the desk's one heavy tool while it runs: CAD, finite elements, flow
    background.capped(12.0)                  # the system refuses it more, where nobody has said how much yet
    background.held(4.0)                     # it and all it starts held together to so much, the card's memory with it
    background.roomy(each_gb=2.0)            # how many workers of that size SHARE of the free memory holds
    with background.pooled(4, 2.0) as pool:  # a pool of so many workers, each held to so much
        pool.map(work, jobs)
    with background.Counted(argv) as run:    # a program the system counts with all it begins
        run.wait(); run.most_gb()            # the most they held together, as the system counted it

A heavy batch - a pool drawing CAD pieces, a voxel FE - is held to memory as well: `guarded` watches its own
private bytes and the machine's free memory and ends the process, told, before it passes `most_gb` or leaves less
than `floor_gb` free, so a run that swells cannot take the desk down with it. Free is the less of the commit charge
left (`census.free_commit_gb`) and the RAM available: the page file is in neither - counted, 54 GB of commit
was free where 37 GB of RAM was, and a pool sized by it paged the desk -; and a pool takes SHARE of it at the most (`roomy`).
"""
import contextlib
import ctypes
import os
import subprocess
import sys
from typing import Any

from tools.dev import census, tuned

#: Windows' BELOW_NORMAL_PRIORITY_CLASS: a child process takes its parent's when it is this or
#: idle, so a pool's workers and their buses follow; POSIX's niceness for the same.
BELOW_NORMAL, NICE = 0x4000, 10
#: ... and ABOVE_NORMAL_PRIORITY_CLASS, that no child takes of itself: held by a job (`above`).
ABOVE_NORMAL = 0x8000
#: Set by a process that has gone below or above (`lower`, `above`), and with it told all it starts: a job on a core of its own would else be put back on all of the batch's.
STANDS = 'COAXIAL_STANDS'
#: A page's own processes - its draw, its drawing ahead (`terminal.ui.ahead`), the robot's worker, its
#: camera -, a physical core each the batch leaves whole, both its threads: under the offline gate below
#: normal the HUMANOID page's frame took 41.3 ms to its 7.3 alone, 28.3 with these kept; the rest is the
#: memory bus, shared at any priority - eight streaming numpy loads alone took it to 39.3. Of a desk's cores a
#: third at most (`kept`), and two at least (DESK_CORES) where it has more than two - a laptop's user keeps a
#: pair whatever a company of agents runs beside -: the batch has two of three; a runner keeps none.
PAGE_CORES, DESK_CORES = 4, 2
#: What a CI service sets true in the environment of its jobs.
RUNNER = 'CI'
#: The free memory a guarded batch always leaves a desk, GB (`floor_gb`), and how often its guard looks, s.
FLOOR_GB, LOOK_S = 6.0, 0.2
#: The share of the memory free over `floor_gb` a pool takes as it starts: the rest the desk's and its other sessions'.
SHARE = 0.5
#: A job's limit of its priority (JOB_OBJECT_LIMIT_PRIORITY_CLASS) and its basic limits' information class.
LIMIT_PRIORITY, BASIC_LIMITS = 0x20, 2
#: A job's limit of each process's committed memory, the leave it gives the processes they start to stand outside it
#: (JOB_OBJECT_LIMIT_PROCESS_MEMORY, _SILENT_BREAKAWAY_OK), and its extended limits' information class.
LIMIT_PROCESS_MEMORY, SILENT_BREAKAWAY, EXTENDED_LIMITS = 0x100, 0x1000, 9
#: A job's limit of the memory all its processes commit together (JOB_OBJECT_LIMIT_JOB_MEMORY).
LIMIT_JOB_MEMORY = 0x200
#: The most a pool's worker may hold where its tool states no less, GB (`pooled`): a flight's or a render's takes one or two.
EACH_GB = 6.0
#: The most a field may take where its tool states no less, GB: a mesh's matrix, a grid of voxels (`tools.render.roomed`'s).
FIELD_GB = 12.0
#: CreateProcess's flag that starts a program with its threads suspended: Windows' own number (winbase.h).
SUSPENDED = 0x4
#: What getrusage's ru_maxrss counts in, bytes: kilobytes, bytes on macOS (getrusage(2)).
RSS_UNIT = 1 if sys.platform == 'darwin' else 1024
_job = None
#: kernel32 typed once on an instance of this module's own (`tools.dev.census`' reason): a program's job (`Counted`).
_KERNEL: Any = ctypes.WinDLL('kernel32', use_last_error=True) if os.name == 'nt' else None
if _KERNEL is not None:
    for _name, _args, _res in (('CreateJobObjectW', [ctypes.c_void_p] * 2, ctypes.c_void_p),
                               ('SetInformationJobObject', [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p,
                                                            ctypes.c_uint32], ctypes.c_int),
                               ('QueryInformationJobObject', [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p,
                                                              ctypes.c_uint32, ctypes.c_void_p], ctypes.c_int),
                               ('AssignProcessToJobObject', [ctypes.c_void_p] * 2, ctypes.c_int),
                               ('CloseHandle', [ctypes.c_void_p], ctypes.c_int)):
        getattr(_KERNEL, _name).argtypes, getattr(_KERNEL, _name).restype = _args, _res


class Limits(ctypes.Structure):
    """JOBOBJECT_BASIC_LIMIT_INFORMATION."""
    _fields_ = [('user_time', ctypes.c_int64), ('job_time', ctypes.c_int64), ('flags', ctypes.c_uint32),
                ('min_set', ctypes.c_size_t), ('max_set', ctypes.c_size_t), ('processes', ctypes.c_uint32),
                ('affinity', ctypes.c_size_t), ('priority', ctypes.c_uint32), ('scheduling', ctypes.c_uint32)]


class _Extended(ctypes.Structure):
    """JOBOBJECT_EXTENDED_LIMIT_INFORMATION."""
    _fields_ = [('basic', Limits), ('io', ctypes.c_uint64 * 6), ('process_memory', ctypes.c_size_t),
                ('job_memory', ctypes.c_size_t), ('peak_process', ctypes.c_size_t), ('peak_job', ctypes.c_size_t)]


def _account():
    """A job object for a program of its own, held at the batch's class where it is lowered (`lower`); None off Windows,
    without psutil to let a program begun suspended run, or where the system makes none."""
    if _KERNEL is None or not census.CLOCKED:
        return None
    job = _KERNEL.CreateJobObjectW(None, None)
    if job and _job is not None:
        limits = Limits(flags=LIMIT_PRIORITY, priority=BELOW_NORMAL)
        _KERNEL.SetInformationJobObject(job, BASIC_LIMITS, ctypes.byref(limits), ctypes.sizeof(limits))
    return job


class Counted(subprocess.Popen):
    """A program the system counts with all it begins, started as `subprocess.Popen` starts one: on Windows in a job
    object of its own - begun suspended till it stands there, held at the batch's class where it is lowered (`lower`) -;
    elsewhere its usage and that of those it waited for kept as it is reaped (`os.wait4`). `most_gb()`: the most they
    held together as the system counted it - Windows' commit (PeakJobMemoryUsed), POSIX's resident set of the largest
    (ru_maxrss) -; None where it counted none. A tree read by parent numbers summed a stranger's 36.4 GB into a job."""

    def __init__(self, argv, **kw):
        self.usage, self.job = None, _account()
        if self.job:
            kw['creationflags'] = kw.get('creationflags', 0) | SUSPENDED
        try:
            super().__init__(argv, **kw)
        except BaseException:
            self._let_go()
            raise
        if self.job:
            self._stood()

    def _stood(self):
        """The program in its job, then let run; refused there, it runs counted by nothing here."""
        import psutil
        try:
            if not _KERNEL.AssignProcessToJobObject(self.job, int(getattr(self, '_handle'))):
                self._let_go()
        finally:
            try:
                psutil.Process(self.pid).resume()
            except psutil.Error:
                self.kill()
                self._let_go()
                raise

    if sys.platform != 'win32':
        def _try_wait(self, wait_flags):
            """`subprocess.Popen`'s wait on POSIX, by `os.wait4`: the system's count of the program and those it
            waited for kept as it is reaped."""
            try:
                pid, status, usage = os.wait4(self.pid, wait_flags)
            except ChildProcessError:          # reaped elsewhere: its status, and its count, gone
                return self.pid, 0
            if pid == self.pid:
                self.usage = usage
            return pid, status

    def most_gb(self):
        """The most the program and all it began held together as the system counted it, GB; None where none."""
        info = _Extended()
        if self.job and _KERNEL.QueryInformationJobObject(self.job, EXTENDED_LIMITS, ctypes.byref(info), ctypes.sizeof(info),
                                                          None):
            return info.peak_job / census.GIB
        if not self.job and self.usage is not None:
            return self.usage.ru_maxrss * RSS_UNIT / census.GIB
        return None

    def _let_go(self):
        """The job let go: what runs in it runs on."""
        if self.job:
            _KERNEL.CloseHandle(self.job)
            self.job = None

    def __exit__(self, exc_type, value, traceback):
        try:
            super().__exit__(exc_type, value, traceback)
        finally:
            self._let_go()


def runner(environ=None):
    """Whether this host is a CI runner - nobody's desk, the batch's alone: RUNNER true in the environment."""
    return (os.environ if environ is None else environ).get(RUNNER, '').lower() in ('1', 'true')


def kept(cores=None, on_runner=None):
    """The physical cores the batch leaves the pages and the desk: of a desk's a third, PAGE_CORES at most and
    DESK_CORES at least where it has more - one of two, two of four and of eight, four of twelve or more; of a
    runner's none. This host's unless told."""
    cores = census.physical_cores() if cores is None else cores
    if runner() if on_runner is None else on_runner:
        return 0
    return min(cores - 1, max(DESK_CORES, min(PAGE_CORES, cores // 3)))


def widths(cores=None, threads=None, on_runner=None):
    """The jobs at once a batch may run here, the narrowest first: a desk's share of its threads (`tuned.WIDE`, or
    the width set from outside, `tuned.value`), no more than those left beside the cores kept (`most`); a
    runner's cores and, where it has more threads than cores, its every thread - which does more work a
    run measures as it starts (`machine_detector.host`). This host's unless told - a container's its own."""
    here = cores is None and threads is None
    cores = census.physical_cores() if cores is None else cores
    threads = census.threads() if threads is None else threads
    if runner() if on_runner is None else on_runner:
        return (cores, threads) if threads > cores else (cores,)
    left = most(cores, threads, False)
    batch = max(1, min(left, int(tuned.WIDE * threads)))
    return (min(left, tuned.value(tuned.WIDTH_KEY, batch)) if here else batch,)


def most(cores=None, threads=None, on_runner=None):
    """The threads left beside the cores kept (`kept`), both of each: the widest a batch is ever set to here."""
    cores = census.physical_cores() if cores is None else cores
    threads = census.threads() if threads is None else threads
    return max(1, threads - kept(cores, on_runner) * max(1, threads // cores))


def batons():
    """The batons a relay begins where none are told: two a thread its width may ever be set to (`most`), as half a
    batch's processes wait at any time - one a thread, 56 jobs ran and 60 % of the machine was busy, 80 the aim. What is
    busy and the commit let each job in (`tools.dev.bookings`), not their number."""
    return 2 * most()


def cores():
    """The physical cores the batch is left (`kept`'s off the machine's)."""
    return census.physical_cores() - kept()


def _held_windows(priority, spare=0, given=0):
    """This process and those it starts at `priority` on Windows, held there by a job, off the spared processors."""
    kernel = getattr(ctypes, 'windll').kernel32
    # The pseudo-handle is a pointer's width: taken as ctypes' default int it came out 32 bits
    # wide and the call failed.
    kernel.GetCurrentProcess.restype = kernel.CreateJobObjectW.restype = ctypes.c_void_p
    kernel.SetPriorityClass.argtypes = (ctypes.c_void_p, ctypes.c_uint32)
    kernel.SetInformationJobObject.argtypes = (ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_uint32)
    kernel.AssignProcessToJobObject.argtypes = (ctypes.c_void_p, ctypes.c_void_p)
    kernel.SetProcessAffinityMask.argtypes = (ctypes.c_void_p, ctypes.c_size_t)
    kernel.SetPriorityClass(kernel.GetCurrentProcess(), priority)
    global _job
    limits = Limits(flags=LIMIT_PRIORITY, priority=priority)
    if _job is None:
        _job = kernel.CreateJobObjectW(None, None)
    kernel.SetInformationJobObject(_job, BASIC_LIMITS, ctypes.byref(limits), ctypes.sizeof(limits))
    kernel.AssignProcessToJobObject(_job, kernel.GetCurrentProcess())
    if spare:
        kernel.SetProcessAffinityMask(kernel.GetCurrentProcess(), given)


def _lowered_unix(spare, threads):
    """This process and those it starts at a lower priority, off the spared processors where the system binds any."""
    if sys.platform == 'win32':                         # it has neither call
        return
    os.nice(NICE)
    if spare and hasattr(os, 'sched_setaffinity'):      # Linux's: macOS binds no process to processors
        os.sched_setaffinity(0, set(range(spare, threads)))


def lower():
    """This process below the pages and off the cores they keep (`kept`): the first's threads, a core's
    numbered beside each other; the processes it starts held to both - below by its job, off by its own
    processors and the robot's placement told them (`placed.GIVEN`). Once, whoever asks first: a relay
    (`focus.relay`), a tool that is `guarded`, a pool. The suites' own command alone asked, and what a tool ran
    through the relay, and each CAD, finite-element and flow tool, went at the pages' priority on the pages' own
    cores. A runner's batch is left as it was started: nobody's pages are there; so is a page's own
    (`placed.INTERACTIVE`) and a benchmark's (`placed.BENCH`)."""
    from machine.process import placed
    if runner() or any(os.environ.get(name) for name in (STANDS, placed.INTERACTIVE, placed.BENCH)):
        return
    os.environ[STANDS] = 'below'
    threads = os.cpu_count() or 1
    spare = kept() * max(1, threads // census.physical_cores())
    given = ((1 << threads) - 1) & ~((1 << spare) - 1)
    if sys.platform == 'win32':
        _held_windows(BELOW_NORMAL, spare, given)
    else:
        _lowered_unix(spare, threads)
    if spare:
        os.environ[placed.GIVEN] = '%x' % given


def above():
    """This process and all it starts above normal, held there by a job on Windows: the terminal's compile of the C its pages wait for, which its user waits
    for too. Not one that stands below already, of a relay; nor off Windows, where none goes up unasked."""
    if runner() or os.environ.get(STANDS):
        return
    os.environ[STANDS] = 'above'
    if sys.platform == 'win32':
        _held_windows(ABOVE_NORMAL)


def free_gb():
    """The memory the machine has free, GB: available RAM, no more than commit charge left (Windows')."""
    ram, commit = census.free_ram_gb(), census.free_commit_gb()
    if ram is None:
        return commit if commit is not None else 0.0
    return ram if commit is None else min(ram, commit)


_free_gb = free_gb


def floor_gb():
    """The free memory a batch leaves this machine, GB: FLOOR_GB on a desk, for its user; none on a runner (`runner`), nobody's - GitHub's Mac
    has 7 GB in all, 2.8 of them free, and 6 kept there ended every guarded worker as it began."""
    return 0.0 if runner() else FLOOR_GB


def roomy(each_gb):
    """How many workers of `each_gb` SHARE of the machine's free memory over `floor_gb` holds, one at the least."""
    return max(1, int(SHARE * (free_gb() - floor_gb()) / each_gb))


def workers(each_gb, asked=None, most=None):
    """How many workers of `each_gb` may run at once: bounded by `cores()`, `roomy(each_gb)`, `asked` and `most`."""
    cap = min(cores(), roomy(each_gb))
    if most is not None:
        cap = min(cap, max(1, int(most)))
    if asked:
        cap = min(cap, max(1, int(asked)))
    return max(1, cap)


#: The caps this process stands under (`_capped`): for each, its job (None on Linux) and whether what it starts shares it.
_CAPS: list[tuple[Any, bool]] = []


def _capped(most_gb, together=False):
    """This process held to `most_gb` of committed memory by the system itself (Windows: a job's process memory limit, the
    processes it starts left outside it to hold their own; Linux: its limit of data, RLIMIT_DATA, those it starts each begun
    with the same; macOS has none that holds): an allocation past it fails at once, a MemoryError, where a watching thread
    waits on whatever holds the interpreter - one long call in C took a process to 56 GB of the 10 asked and the desk to
    0.9 GB free before the thread was heard. `together`, on Windows, this process and all it starts from now on share the
    `most_gb`. A card's buffers are counted in it there: 1 GB of them took 1 GB of the process's own. Whether it holds."""
    if sys.platform == 'linux':
        import resource
        hard = resource.getrlimit(resource.RLIMIT_DATA)[1]
        asked = int(most_gb * census.GIB)
        resource.setrlimit(resource.RLIMIT_DATA, (asked if hard == resource.RLIM_INFINITY else min(asked, hard), hard))
        _CAPS.append((None, together))
        return True
    if sys.platform != 'win32':
        return False
    kernel = getattr(ctypes, 'windll').kernel32
    kernel.GetCurrentProcess.restype = kernel.CreateJobObjectW.restype = ctypes.c_void_p
    kernel.SetInformationJobObject.argtypes = (ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_uint32)
    kernel.AssignProcessToJobObject.argtypes = (ctypes.c_void_p, ctypes.c_void_p)
    info = _Extended()
    info.basic.flags = LIMIT_JOB_MEMORY if together else LIMIT_PROCESS_MEMORY | SILENT_BREAKAWAY
    info.process_memory = info.job_memory = int(most_gb * census.GIB)
    job = kernel.CreateJobObjectW(None, None)
    held = bool(job and kernel.SetInformationJobObject(job, EXTENDED_LIMITS, ctypes.byref(info), ctypes.sizeof(info))
                and kernel.AssignProcessToJobObject(job, kernel.GetCurrentProcess()))
    _CAPS.append((job, together))                        # the job lives while its handle does
    return held


def capped(most_gb=FIELD_GB):
    """This process held to `most_gb` of committed memory by the system (`_capped`), once: the first who asks says how much, a tool's own
    `guarded` or `held` before what it calls. What solves a field asks it as it is called (`tools.dev.memory_static`). Whether it is held."""
    return bool(_CAPS) or _capped(most_gb)


def held(most_gb):
    """This process and all it starts from now on held together to `most_gb` of committed memory by the system (`_capped`), or to what the
    machine has free over `floor_gb` where that is less; once, as `capped`. The first thing a tool asks that lays a mesh, fills a grid or steps a
    field - heat, air, stress -: one that outgrew its bound took a desk's memory in seconds, faster than a watch hears of it. Whether it is held."""
    return any(both for _job, both in _CAPS) or _capped(min(most_gb, max(1.0, free_gb() - floor_gb())), together=True)


def _begun(each_gb, begin, told):
    """A pool's worker as it begins: guarded, then what its tool begins it by."""
    guarded(each_gb)
    if begin is not None:
        begin(*told)


@contextlib.contextmanager
def pooled(workers, each_gb=EACH_GB, begin=None, told=()):
    """A pool of `workers` processes, each begun afresh and held to `each_gb` (`guarded`), `begin(*told)` run in each first: the tools' one way to
    share work out (`tools.dev.memory_static`), for a worker that swells is ended alone and says so."""
    from concurrent.futures import ProcessPoolExecutor
    from multiprocessing import get_context
    with ProcessPoolExecutor(max_workers=workers, mp_context=get_context('spawn'), initializer=_begun, initargs=(each_gb, begin, told)) as pool:
        yield pool


def guarded(most_gb=None, alone=False):
    """Hold this process to `most_gb` by the system (`_capped`), and watch it from a thread of its own: past
    `most_gb` of its own private bytes, or the machine left under `floor_gb` free, it is ended - told on stderr, exit
    code 3 - before the desk runs out of memory. `alone`, a heavy tool's own beginning: once it has the desk's one turn (`tools.dev.heavy`).
    Below the pages from here on (`lower`)."""
    import threading
    import time
    import psutil
    lower()
    if alone:
        from tools.dev import heavy
        heavy.turn(FIELD_GB if most_gb is None else most_gb, os.path.splitext(os.path.basename(sys.argv[0]))[0] or 'tool')
    me, floor = psutil.Process(), floor_gb()
    if most_gb is not None and not _capped(most_gb) and sys.platform == 'win32':
        sys.stderr.write('background.guarded: the system would not hold this process to %.1f GB\n' % most_gb)

    def watch():
        while True:
            info = me.memory_info()
            held = getattr(info, 'private', info.rss) / census.GIB
            free = _free_gb()
            if (most_gb is not None and held > most_gb) or free < floor:
                sys.stderr.write('background.guarded: %.1f GB held, %.1f GB free (most %s, floor %.1f) - ended\n'
                                 % (held, free, most_gb, floor))
                sys.stderr.flush()
                os._exit(3)
            time.sleep(LOOK_S)
    threading.Thread(target=watch, name='guarded', daemon=True).start()
