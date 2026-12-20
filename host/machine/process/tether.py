"""A page's own processes ended with it, the page ended with the shell that started it.

    tether.hold(process)     # started here, ended when this process ends, however it ends
    tether.watch()           # this process, and what it holds, ended once the shell that started it is gone

A terminal closed ends its page through its console: Windows' CTRL_CLOSE_EVENT, Linux's and macOS' SIGHUP to the
page's process group. A console host that stops answering sends neither - VS Code's, its output left unread past
its flow control: the page waited in a console call for good, and with the terminal closed its flight's process and
four Renodes ran on beside it, 2.9 GB. Held in a job Windows ends with its last handle, a process started here ends
when this one does, killed or not; and the shell that started this one, watched, ends it once the shell is gone.
Off Windows the terminal's SIGHUP reaches the process group and every process started here in it: neither is done.
"""
import ctypes
import os
import threading
from typing import Any

#: A job's limit that ends its processes when its last handle closes, the class of information that sets it, and
#: the right a handle needs to be waited on: Windows' own numbers (winnt.h).
KILL_ON_CLOSE, EXTENDED_LIMITS, SYNCHRONIZE = 0x2000, 9, 0x00100000
#: A wait with no end, and what this process exits with once its shell is gone.
FOREVER, GONE = 0xFFFFFFFF, 1
#: The processes between a shell and the page it started that are only the page's launchers.
LAUNCHERS = ('python.exe', 'pythonw.exe', 'py.exe')


class Limits(ctypes.Structure if os.name == 'nt' else object):
    """JOBOBJECT_EXTENDED_LIMIT_INFORMATION, its basic limits and I/O counters inline."""
    if os.name == 'nt':
        _fields_ = [('per_process_time', ctypes.c_int64), ('per_job_time', ctypes.c_int64),
                    ('flags', ctypes.c_uint32), ('min_ws', ctypes.c_size_t),
                    ('max_ws', ctypes.c_size_t), ('processes', ctypes.c_uint32),
                    ('affinity', ctypes.c_size_t), ('priority', ctypes.c_uint32),
                    ('scheduling', ctypes.c_uint32), ('io', ctypes.c_uint64 * 6),
                    ('process_memory', ctypes.c_size_t), ('job_memory', ctypes.c_size_t),
                    ('peak_process', ctypes.c_size_t), ('peak_job', ctypes.c_size_t)]


#: kernel32 typed once on an instance of this module's own (`tools.dev.census`' reason); None off Windows.
_KERNEL: Any = ctypes.WinDLL('kernel32', use_last_error=True) if os.name == 'nt' else None
if _KERNEL is not None:
    for _name, _args, _res in (('CreateJobObjectW', [ctypes.c_void_p, ctypes.c_void_p], ctypes.c_void_p),
                               ('SetInformationJobObject', [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p,
                                                            ctypes.c_uint32], ctypes.c_int),
                               ('AssignProcessToJobObject', [ctypes.c_void_p, ctypes.c_void_p], ctypes.c_int),
                               ('TerminateJobObject', [ctypes.c_void_p, ctypes.c_uint], ctypes.c_int),
                               ('OpenProcess', [ctypes.c_uint32, ctypes.c_int, ctypes.c_uint32], ctypes.c_void_p),
                               ('WaitForSingleObject', [ctypes.c_void_p, ctypes.c_uint32], ctypes.c_uint32),
                               ('CloseHandle', [ctypes.c_void_p], ctypes.c_int)):
        getattr(_KERNEL, _name).argtypes, getattr(_KERNEL, _name).restype = _args, _res

_JOB: list = []
_LOCK = threading.Lock()


def _job():
    """This process's job, made once: ended, and every process in it, when this process's handle to it closes."""
    with _LOCK:
        if not _JOB:
            job = _KERNEL.CreateJobObjectW(None, None)
            limits = Limits()
            limits.flags = KILL_ON_CLOSE
            if job and not _KERNEL.SetInformationJobObject(job, EXTENDED_LIMITS, ctypes.byref(limits),
                                                           ctypes.sizeof(limits)):
                _KERNEL.CloseHandle(job)
                job = None
            _JOB.append(job)
        return _JOB[0]


def hold(process):
    """`process` - a subprocess.Popen or a multiprocessing.Process started here - in this process's job, ended when
    this one ends; whether it is held: not off Windows, nor where the system refuses."""
    if _KERNEL is None:
        return False
    handle = getattr(process, '_handle', None)
    handle = handle if handle is not None else getattr(process, 'sentinel', None)
    job = _job()
    return bool(job and handle is not None and _KERNEL.AssignProcessToJobObject(job, int(handle)))


def end():
    """Every process held here ended now; whether there was a job to end."""
    if _KERNEL is None or not _JOB or not _JOB[0]:
        return False
    return bool(_KERNEL.TerminateJobObject(_JOB[0], GONE))


def _shell():
    """A handle to the process that started this one, past its launchers - a shell - that can be waited on; None
    where there is none, or where it began after this one (its number given again)."""
    import psutil
    try:
        me = psutil.Process()
        shell = me.parent()
        while shell is not None and shell.name().lower() in LAUNCHERS:
            shell = shell.parent()
        if shell is None or shell.create_time() > me.create_time():
            return None
        handle = _KERNEL.OpenProcess(SYNCHRONIZE, 0, shell.pid)
        if handle and shell.create_time() > me.create_time():
            _KERNEL.CloseHandle(handle)
            return None
        return handle or None
    except psutil.Error:
        return None


def _gone():
    """The shell gone: what this process holds ended, and this process with it - its console no longer answers,
    and nothing else would end it."""
    end()
    os._exit(GONE)


def watch(gone=_gone):
    """A thread that calls `gone` once the shell that started this process is gone; the thread, None off Windows or
    where no shell is found."""
    if _KERNEL is None:
        return None
    handle = _shell()
    if handle is None:
        return None

    def waited():
        _KERNEL.WaitForSingleObject(handle, FOREVER)
        _KERNEL.CloseHandle(handle)
        gone()
    thread = threading.Thread(target=waited, name='shell-watch', daemon=True)
    thread.start()
    return thread
