"""A program in a job of its own: what it began and left running ended with it, no other program's.

    with jobs.Job() as job, job.started(argv, cwd=...) as run:     # a subprocess.Popen
        run.wait()
    # out of the block: what the program began and left running is ended - a build's cube helpers

On Windows a job object the program starts in, suspended until it stands there, so that whatever it begins starts
there too; the job's end is TerminateJobObject. Elsewhere a session of its own, its process group ended. A match by
name and time ended other builds' helpers: two builds side by side, the one that ended first took the other's.
"""
import contextlib
import ctypes
import os
import signal
import subprocess
import sys
from typing import Any

#: CreateProcess's flag that starts a program with its threads suspended, the rights a handle needs to put a process
#: in a job, ToolHelp's snapshot of every thread, and the right that resumes one: Windows' own numbers (winbase.h,
#: winnt.h, tlhelp32.h).
SUSPENDED, IN_JOB, THREADS, RESUME = 0x4, 0x0100 | 0x0001, 0x4, 0x0002
#: What a job's processes exit with when it is ended.
ENDED = 1


class Thread(ctypes.Structure):
    """THREADENTRY32."""
    _fields_ = [('size', ctypes.c_uint32), ('usage', ctypes.c_uint32), ('thread', ctypes.c_uint32),
                ('owner', ctypes.c_uint32), ('base', ctypes.c_int32), ('delta', ctypes.c_int32),
                ('flags', ctypes.c_uint32)]


#: kernel32 typed once on an instance of this module's own; None off Windows.
_KERNEL: Any = ctypes.WinDLL('kernel32', use_last_error=True) if os.name == 'nt' else None
if _KERNEL is not None:
    for _name, _args, _res in (('CreateJobObjectW', [ctypes.c_void_p, ctypes.c_void_p], ctypes.c_void_p),
                               ('AssignProcessToJobObject', [ctypes.c_void_p, ctypes.c_void_p], ctypes.c_int),
                               ('TerminateJobObject', [ctypes.c_void_p, ctypes.c_uint], ctypes.c_int),
                               ('OpenProcess', [ctypes.c_uint32, ctypes.c_int, ctypes.c_uint32], ctypes.c_void_p),
                               ('CreateToolhelp32Snapshot', [ctypes.c_uint32, ctypes.c_uint32], ctypes.c_void_p),
                               ('Thread32First', [ctypes.c_void_p, ctypes.c_void_p], ctypes.c_int),
                               ('Thread32Next', [ctypes.c_void_p, ctypes.c_void_p], ctypes.c_int),
                               ('OpenThread', [ctypes.c_uint32, ctypes.c_int, ctypes.c_uint32], ctypes.c_void_p),
                               ('ResumeThread', [ctypes.c_void_p], ctypes.c_uint32),
                               ('CloseHandle', [ctypes.c_void_p], ctypes.c_int)):
        getattr(_KERNEL, _name).argtypes, getattr(_KERNEL, _name).restype = _args, _res


def _resumed(pid):
    """Every thread of process `pid` resumed: a program started suspended runs."""
    snapshot = _KERNEL.CreateToolhelp32Snapshot(THREADS, 0)
    entry = Thread()
    entry.size = ctypes.sizeof(Thread)
    try:
        more = _KERNEL.Thread32First(snapshot, ctypes.byref(entry))
        while more:
            if entry.owner == pid:
                thread = _KERNEL.OpenThread(RESUME, 0, entry.thread)
                if thread:
                    _KERNEL.ResumeThread(thread)
                    _KERNEL.CloseHandle(thread)
            more = _KERNEL.Thread32Next(snapshot, ctypes.byref(entry))
    finally:
        _KERNEL.CloseHandle(snapshot)


class Job:

    """Some programs' job (the module's words); `own` False runs each as any program, ending nothing it left."""

    def __init__(self, own=True):
        #: What holds the programs started: the system's one job here on Windows, each program's group elsewhere.
        self.own, self.held = own, []

    def __enter__(self):
        return self

    def started(self, argv, **kw):
        """`argv` started as a subprocess.Popen given `kw`, in this job: each one more that it ends."""
        if not self.own:
            return subprocess.Popen(argv, **kw)
        if _KERNEL is None:
            run = subprocess.Popen(argv, start_new_session=True, **kw)
            self.held.append(run.pid)
            return run
        if not self.held:
            handle = _KERNEL.CreateJobObjectW(None, None)
            self.held += [handle] if handle else []
        run = subprocess.Popen(argv, creationflags=kw.pop('creationflags', 0) | SUSPENDED, **kw)
        process = _KERNEL.OpenProcess(IN_JOB, 0, run.pid)
        try:
            if self.held and process:              # the system refuses: the program runs, held by nothing here
                _KERNEL.AssignProcessToJobObject(self.held[0], process)
        finally:
            if process:
                _KERNEL.CloseHandle(process)
            _resumed(run.pid)
        return run

    def close(self):
        """What the programs began and left running ended; the job let go."""
        held, self.held = self.held, []
        for each in held:
            if _KERNEL is not None:
                _KERNEL.TerminateJobObject(each, ENDED)
                _KERNEL.CloseHandle(each)
            elif sys.platform != 'win32':
                with contextlib.suppress(OSError):       # the group ended by itself
                    os.killpg(each, signal.SIGTERM)

    def __exit__(self, *_exc):
        self.close()
        return False
