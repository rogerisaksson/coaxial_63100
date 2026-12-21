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
    background.roomy(each_gb=2.0)            # how many workers of that size SHARE of the free memory holds

A heavy batch - a pool drawing CAD pieces, a voxel FE - is held to memory as well: `guarded` watches its own
private bytes and the machine's free memory and ends the process, told, before it passes `most_gb` or leaves less
than FLOOR_GB free, so a run that swells cannot take the desk down with it. Free is the less of the commit charge
left (`census.free_commit_gb`) and the RAM available: the commit counts the page file too - 54 GB of it free
while 37 GB of RAM was, a pool sized by it paged the desk -; and a pool takes SHARE of it at the most (`roomy`).
"""
import ctypes
import os
import sys

from tools.dev import census, tuned

#: Windows' BELOW_NORMAL_PRIORITY_CLASS: a child process takes its parent's when it is this or
#: idle, so a pool's workers and their buses follow; POSIX's niceness for the same.
BELOW_NORMAL, NICE = 0x4000, 10
#: A page's own processes - its draw, its drawing ahead (`terminal.ui.ahead`), the robot's worker, its
#: camera -, a physical core each the batch leaves whole, both its threads: under the offline gate below
#: normal the HUMANOID page's frame took 41.3 ms to its 7.3 alone, 28.3 with these kept; the rest is the
#: memory bus, shared at any priority - eight streaming numpy loads alone took it to 39.3. Of a desk's cores a
#: third at most (`kept`), and two at least (DESK_CORES) where it has more than two - a laptop's user keeps a
#: pair whatever a company of agents runs beside -: the batch has two of three; a runner keeps none.
PAGE_CORES, DESK_CORES = 4, 2
#: What a CI service sets true in the environment of its jobs.
RUNNER = 'CI'
#: The free memory a guarded batch always leaves the machine, GB, and how often its guard looks, s.
FLOOR_GB, LOOK_S = 6.0, 0.2
#: The share of the memory free over FLOOR_GB a pool takes as it starts: the rest the desk's and its other sessions'.
SHARE = 0.5
#: A job's limit of its priority (JOB_OBJECT_LIMIT_PRIORITY_CLASS) and its basic limits' information class.
LIMIT_PRIORITY, BASIC_LIMITS = 0x20, 2
#: A job's limit of each process's committed memory, the leave it gives the processes they start to stand outside it
#: (JOB_OBJECT_LIMIT_PROCESS_MEMORY, _SILENT_BREAKAWAY_OK), and its extended limits' information class.
LIMIT_PROCESS_MEMORY, SILENT_BREAKAWAY, EXTENDED_LIMITS = 0x100, 0x1000, 9
_job = None


class Limits(ctypes.Structure):
    """JOBOBJECT_BASIC_LIMIT_INFORMATION."""
    _fields_ = [('user_time', ctypes.c_int64), ('job_time', ctypes.c_int64), ('flags', ctypes.c_uint32),
                ('min_set', ctypes.c_size_t), ('max_set', ctypes.c_size_t), ('processes', ctypes.c_uint32),
                ('affinity', ctypes.c_size_t), ('priority', ctypes.c_uint32), ('scheduling', ctypes.c_uint32)]


class _Extended(ctypes.Structure):
    """JOBOBJECT_EXTENDED_LIMIT_INFORMATION."""
    _fields_ = [('basic', Limits), ('io', ctypes.c_uint64 * 6), ('process_memory', ctypes.c_size_t),
                ('job_memory', ctypes.c_size_t), ('peak_process', ctypes.c_size_t), ('peak_job', ctypes.c_size_t)]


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


def lower():
    """This process below the pages and off the cores they keep (`kept`): the first's threads, a core's
    numbered beside each other; the processes it starts held to both - below by its job, off by its own
    processors and the robot's placement told them (`placed.GIVEN`). A runner's batch is left as it was
    started: nobody's pages are there."""
    from machine.process import placed
    if runner():
        return
    threads = os.cpu_count() or 1
    spare = kept() * max(1, threads // census.physical_cores())
    given = ((1 << threads) - 1) & ~((1 << spare) - 1)
    if sys.platform == 'win32':
        kernel = getattr(ctypes, 'windll').kernel32
        # The pseudo-handle is a pointer's width: taken as ctypes' default int it came out 32 bits
        # wide and the call failed.
        kernel.GetCurrentProcess.restype = kernel.CreateJobObjectW.restype = ctypes.c_void_p
        kernel.SetPriorityClass.argtypes = (ctypes.c_void_p, ctypes.c_uint32)
        kernel.SetInformationJobObject.argtypes = (ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_uint32)
        kernel.AssignProcessToJobObject.argtypes = (ctypes.c_void_p, ctypes.c_void_p)
        kernel.SetProcessAffinityMask.argtypes = (ctypes.c_void_p, ctypes.c_size_t)
        kernel.SetPriorityClass(kernel.GetCurrentProcess(), BELOW_NORMAL)
        global _job
        limits = Limits(flags=LIMIT_PRIORITY, priority=BELOW_NORMAL)
        if _job is None:
            _job = kernel.CreateJobObjectW(None, None)
        kernel.SetInformationJobObject(_job, BASIC_LIMITS, ctypes.byref(limits), ctypes.sizeof(limits))
        kernel.AssignProcessToJobObject(_job, kernel.GetCurrentProcess())
        if spare:
            kernel.SetProcessAffinityMask(kernel.GetCurrentProcess(), given)
    else:
        os.nice(NICE)
        if spare and hasattr(os, 'sched_setaffinity'):      # Linux's: macOS binds no process to processors
            os.sched_setaffinity(0, set(range(spare, threads)))
    if spare:
        os.environ[placed.GIVEN] = '%x' % given


def free_gb():
    """The memory the machine has free, GB: available RAM, no more than commit charge left (Windows')."""
    ram, commit = census.free_ram_gb(), census.free_commit_gb()
    if ram is None:
        return commit if commit is not None else 0.0
    return ram if commit is None else min(ram, commit)


_free_gb = free_gb


def roomy(each_gb):
    """How many workers of `each_gb` SHARE of the machine's free memory over FLOOR_GB holds, one at the least."""
    return max(1, int(SHARE * (free_gb() - FLOOR_GB) / each_gb))


def workers(each_gb, asked=None, most=None):
    """How many workers of `each_gb` may run at once: bounded by `cores()`, `roomy(each_gb)`, `asked` and `most`."""
    cap = min(cores(), roomy(each_gb))
    if most is not None:
        cap = min(cap, max(1, int(most)))
    if asked:
        cap = min(cap, max(1, int(asked)))
    return max(1, cap)


_CAPS: list = []


def _capped(most_gb):
    """This process held to `most_gb` of committed memory by the system itself, on a desk (Windows: a job's process
    memory limit, the processes it starts left outside it to hold their own): an allocation past it fails at once,
    a MemoryError, where a watching thread waits on whatever holds the interpreter - one long call in C took a
    process to 56 GB of the 10 asked and the desk to 0.9 GB free before the thread was heard. Whether it holds."""
    if sys.platform != 'win32':
        return False
    kernel = getattr(ctypes, 'windll').kernel32
    kernel.GetCurrentProcess.restype = kernel.CreateJobObjectW.restype = ctypes.c_void_p
    kernel.SetInformationJobObject.argtypes = (ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_uint32)
    kernel.AssignProcessToJobObject.argtypes = (ctypes.c_void_p, ctypes.c_void_p)
    info = _Extended()
    info.basic.flags = LIMIT_PROCESS_MEMORY | SILENT_BREAKAWAY
    info.process_memory = int(most_gb * census.GIB)
    job = kernel.CreateJobObjectW(None, None)
    held = bool(job and kernel.SetInformationJobObject(job, EXTENDED_LIMITS, ctypes.byref(info), ctypes.sizeof(info))
                and kernel.AssignProcessToJobObject(job, kernel.GetCurrentProcess()))
    _CAPS.append(job)                                    # the job lives while its handle does
    return held


def guarded(most_gb=None):
    """Hold this process to `most_gb` by the system (`_capped`), and watch it from a thread of its own: past
    `most_gb` of its own private bytes, or the machine left under FLOOR_GB free, it is ended - told on stderr, exit
    code 3 - before the desk runs out of memory."""
    import threading
    import time
    import psutil
    me = psutil.Process()
    if most_gb is not None and not _capped(most_gb) and sys.platform == 'win32':
        sys.stderr.write('background.guarded: the system would not hold this process to %.1f GB\n' % most_gb)

    def watch():
        while True:
            info = me.memory_info()
            held = getattr(info, 'private', info.rss) / census.GIB
            free = _free_gb()
            if (most_gb is not None and held > most_gb) or free < FLOOR_GB:
                sys.stderr.write('background.guarded: %.1f GB held, %.1f GB free (most %s, floor %.1f) - ended\n'
                                 % (held, free, most_gb, FLOOR_GB))
                sys.stderr.flush()
                os._exit(3)
            time.sleep(LOOK_S)
    threading.Thread(target=watch, name='guarded', daemon=True).start()
