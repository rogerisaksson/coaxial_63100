"""The native pools' workers: on any core of their process' but the asking thread's (test_placed)."""
import ctypes
import json
import os
import platform
import subprocess
import sys

#: ToolHelp's snapshot of every thread, and the rights to set one's processors and be told what they were (winnt.h).
_THREADS, _SET_AND_TOLD = 0x4, 0x0020 | 0x0040
#: Two of the stand-in's drive slots, the highest: free unless a process holds every one; their period, s (50 kHz).
SLOTS, TS = (62, 63), 1.0 / 50000.0
#: The fewest cores a host tells here: one left out, the asking thread's, two a worker may choose between.
CORES = 4
#: The processors a core is held to have (`CORE_WIDE` in the workers' C): the asking thread's, no worker's.
WIDE = 1 if platform.machine().lower() in ('arm64', 'aarch64') else 2

_STAGE = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_void_p)


def _kernel():
    """Windows' kernel32, typed for what is asked of it here."""
    from ctypes import wintypes
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    kernel.CreateToolhelp32Snapshot.restype = kernel.OpenThread.restype = wintypes.HANDLE
    kernel.OpenThread.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
    kernel.Thread32First.argtypes = kernel.Thread32Next.argtypes = [wintypes.HANDLE, ctypes.c_void_p]
    kernel.SetThreadAffinityMask.argtypes = [wintypes.HANDLE, ctypes.c_size_t]
    kernel.SetThreadAffinityMask.restype = ctypes.c_size_t
    kernel.CloseHandle.argtypes = [wintypes.HANDLE]
    return kernel


def _threads():
    """This process' threads, by the system's numbers."""
    if sys.platform != 'win32':
        return {int(task) for task in os.listdir('/proc/self/task')}
    from tools.dev.jobs import Thread
    kernel, entry, mine = _kernel(), Thread(), set()
    entry.size = ctypes.sizeof(Thread)
    snapshot = kernel.CreateToolhelp32Snapshot(_THREADS, 0)
    more = kernel.Thread32First(snapshot, ctypes.byref(entry))
    while more:
        if entry.owner == os.getpid():
            mine.add(entry.thread)
        more = kernel.Thread32Next(snapshot, ctypes.byref(entry))
    kernel.CloseHandle(snapshot)
    return mine


def _held(thread, whole):
    """The processors thread `thread` of this process' may run on, a mask. Windows tells them where others are set:
    the process' `whole` set, then its own again."""
    if sys.platform != 'win32':
        return sum(1 << cpu for cpu in os.sched_getaffinity(thread))
    kernel = _kernel()
    handle = kernel.OpenThread(_SET_AND_TOLD, False, thread)
    was = kernel.SetThreadAffinityMask(handle, whole)
    kernel.SetThreadAffinityMask(handle, was)
    kernel.CloseHandle(handle)
    return was


def begun(mask):
    """A process of this one's own, held to the processors `mask`: the world's stage asked once and two drives'
    pass, then the processors of each thread they began, told as JSON."""
    from machine.process import placed
    from tools.cores import stand, world
    placed.bind(os.getpid(), mask)
    stages, drives, stage = world.typed(), stand.library(), _STAGE(lambda _model, _data: None)
    was = _threads()
    stages.wbh_world_ahead(ctypes.cast(stage, ctypes.c_void_p).value, None, 1)
    stages.wbh_world_behind()
    for slot in SLOTS:
        drives.world_drive_init(slot, TS)
    drives.world_drives_pass(stand.Drives((ctypes.c_int * 2)(*SLOTS), (ctypes.c_uint8 * 2)(1, 1), (ctypes.c_uint8 * 2)(1, 1),
                                          (ctypes.c_float * 2)(), (ctypes.c_double * (2 * len(stand.PASS_ROW)))(), (ctypes.c_uint32 * 2)()), 2, 1)
    print(json.dumps([_held(thread, mask) for thread in _threads() - was]))


def workers_take_any_core(report, env):
    """What test_placed's test of the name tells: `begun` in a process of all this host's cores but its first."""
    from machine.process import placed
    from tools.cores import build
    name = "a pool's worker is held to no one core of its process'"
    cores = [mask for _klass, mask in placed.topology()[0]]
    if sys.platform == 'darwin' or len(cores) < CORES or build.find_cc() is None:
        report.skip(name, 'this host binds no thread, tells under %d cores to bind to or builds no C' % CORES)
        return
    mask = sum(cores[1:])
    here = os.path.dirname(os.path.abspath(__file__))
    out = subprocess.run([sys.executable, '-X', 'utf8', '-c', 'import pools_placed_kit as kit; kit.begun(%d)' % mask], cwd=here,
                         env=dict(env, PYTHONPATH=os.pathsep.join((here, env['PYTHONPATH']))), capture_output=True, text=True,
                         check=False)
    held = json.loads(out.stdout.splitlines()[-1]) if out.returncode == 0 and out.stdout.strip() else []
    free, whole = [given.bit_count() for given in held], mask.bit_count()
    report.check(name, len(free) >= 2 and min(free) >= whole - WIDE,
                 'processors each may run on: %s, of %d%s' % (free, whole, out.stderr[-300:]))
