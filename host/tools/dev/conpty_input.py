#!/usr/bin/env python3
"""What a page's keys read in the pseudoconsole a terminal writes to, as VS Code runs a page.

    python -X utf8 tools/dev/conpty_input.py                  # the system's pseudoconsole
    python -X utf8 tools/dev/conpty_input.py --conpty DLL     # VS Code's: node-pty's conpty.dll

VS Code's terminal (xterm.js) writes the mouse in SGR to the program's pseudoconsole, which parses it into the
console's records and hands a program that reads VT its own encoding of them. Here a child holds the mouse with
`terminal.ui.console.Keys` and VT output on, as a page does, inside a pseudoconsole; this process writes what
VS Code would (`STEPS`), a step at a time, and prints what the page's keys made of it. VS Code pastes the
clipboard on a right press (terminal.integrated.rightClickBehavior copyPaste, Windows' default): the system's
pseudoconsole hands the paste on in its bracketed-paste markers, which the keys drop whole; VS Code's own
(terminal.integrated.windowsUseConptyDll, OpenConsole 1.25) without them, and the paste is typed. Windows only.
"""
import argparse
import ctypes
import json
import os
import subprocess
import sys
import tempfile
import threading
import time
from ctypes import wintypes
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev.census import STILL_ACTIVE  # noqa: E402

ESC = chr(27)
#: What VS Code sends for a chord of both buttons, then a drag of the left alone and the wheel - xterm.js's
#: _sendEvent: a press its button, a move the lowest held (left, middle, right), a release its button - with
#: its paste of the clipboard on the right press, bracketed as the page asks; and the pause after each.
STEPS = (('left down', ESC + '[<0;40;10M'), ('right down', ESC + '[<2;40;10M'),
         ('right press pastes', ESC + '[200~ab 4 /x' + ESC + '[201~'), ('both held, moved', ESC + '[<32;42;11M'),
         ('right up', ESC + '[<2;42;11m'), ('left held, moved', ESC + '[<32;46;13M'), ('left up', ESC + '[<0;46;13m'),
         ('left down again', ESC + '[<0;50;10M'), ('left dragged', ESC + '[<32;54;12M'),
         ('left up', ESC + '[<0;54;12m'), ('wheel up', ESC + '[<64;50;10M'))
PAUSE_S = 0.4
#: Child exit wait (ms) and drain-thread join timeout (s) on close.
CLOSE_WAIT_MS, CLOSE_JOIN_S = 2000, 2.0
#: The pseudoconsole's window, cells; the child's script and what the child tells, in a folder of their own.
COLUMNS, ROWS = 120, 40
SCRIPT, TOLD = 'child.py', 'keys.jsonl'
#: The child: VT output on and the mouse held, as a page has them; a line for each poll that made anything.
CHILD = r'''
import json, sys, time
sys.path.insert(0, sys.argv[1])
from terminal.ui import console
from terminal.ui.stage import vt_on
vt_on()
log = open(sys.argv[2], 'w', encoding='utf-8')
with console.Keys(True, mouse=True, select=frozenset(), pan=True) as keys:
    end = time.monotonic() + float(sys.argv[3])
    while time.monotonic() < end:
        leave, zoom = keys.poll()
        made = {'leave': leave, 'typed': keys.taken(), 'spun': keys.dragged(), 'panned': keys.panned(),
                'clicked': keys.clicked(), 'zoom': zoom}
        if leave or zoom or made['typed'] or made['clicked'] or made['spun'] != (0.0, 0.0) \
                or made['panned'] != (0.0, 0.0):
            log.write(json.dumps(made) + '\n')
            log.flush()
        time.sleep(0.01)
'''


class Coord(ctypes.Structure):
    """A console's size in cells: Windows' COORD."""

    _fields_ = (('X', ctypes.c_short), ('Y', ctypes.c_short))


class _StartupInfo(ctypes.Structure):
    _fields_ = (('cb', wintypes.DWORD), ('lpReserved', wintypes.LPWSTR), ('lpDesktop', wintypes.LPWSTR),
                ('lpTitle', wintypes.LPWSTR), ('dwX', wintypes.DWORD), ('dwY', wintypes.DWORD),
                ('dwXSize', wintypes.DWORD), ('dwYSize', wintypes.DWORD), ('dwXCountChars', wintypes.DWORD),
                ('dwYCountChars', wintypes.DWORD), ('dwFillAttribute', wintypes.DWORD), ('dwFlags', wintypes.DWORD),
                ('wShowWindow', wintypes.WORD), ('cbReserved2', wintypes.WORD), ('lpReserved2', ctypes.c_void_p),
                ('hStdInput', wintypes.HANDLE), ('hStdOutput', wintypes.HANDLE), ('hStdError', wintypes.HANDLE))


class StartupInfoEx(ctypes.Structure):
    """A new process's start with its attribute list, the pseudoconsole among them: Windows' STARTUPINFOEXW."""

    _fields_ = (('StartupInfo', _StartupInfo), ('lpAttributeList', ctypes.c_void_p))


class ProcessInfo(ctypes.Structure):
    """A started process's handles and ids: Windows' PROCESS_INFORMATION."""

    _fields_ = (('hProcess', wintypes.HANDLE), ('hThread', wintypes.HANDLE),
                ('dwProcessId', wintypes.DWORD), ('dwThreadId', wintypes.DWORD))


def kernel(conpty):
    """(kernel32, its CreatePseudoConsole, its ClosePseudoConsole, its ResizePseudoConsole) - the three taken from
    `conpty` when told (a conpty.dll, `Conpty` before each)."""
    k = ctypes.WinDLL('kernel32', use_last_error=True)
    maker = ctypes.WinDLL(conpty, use_last_error=True) if conpty else k
    prefix = 'Conpty' if conpty else ''
    create, close = getattr(maker, prefix + 'CreatePseudoConsole'), getattr(maker, prefix + 'ClosePseudoConsole')
    create.argtypes = (Coord, wintypes.HANDLE, wintypes.HANDLE, wintypes.DWORD, ctypes.POINTER(ctypes.c_void_p))
    create.restype = ctypes.c_long
    close.argtypes = (ctypes.c_void_p,)
    resize = getattr(maker, prefix + 'ResizePseudoConsole')
    resize.argtypes, resize.restype = (ctypes.c_void_p, Coord), ctypes.c_long
    k.InitializeProcThreadAttributeList.argtypes = (ctypes.c_void_p, wintypes.DWORD, wintypes.DWORD,
                                                    ctypes.POINTER(ctypes.c_size_t))
    k.DeleteProcThreadAttributeList.argtypes = (ctypes.c_void_p,)
    k.UpdateProcThreadAttribute.argtypes = (ctypes.c_void_p, wintypes.DWORD, ctypes.c_size_t, ctypes.c_void_p,
                                            ctypes.c_size_t, ctypes.c_void_p, ctypes.c_void_p)
    k.CreateProcessW.argtypes = (wintypes.LPCWSTR, wintypes.LPWSTR, ctypes.c_void_p, ctypes.c_void_p, wintypes.BOOL,
                                 wintypes.DWORD, ctypes.c_void_p, wintypes.LPCWSTR, ctypes.c_void_p, ctypes.c_void_p)
    k.CreateProcessW.restype = wintypes.BOOL
    k.CreatePipe.argtypes = (ctypes.POINTER(wintypes.HANDLE), ctypes.POINTER(wintypes.HANDLE),
                             ctypes.c_void_p, wintypes.DWORD)
    k.CreatePipe.restype = wintypes.BOOL
    k.CloseHandle.argtypes, k.CloseHandle.restype = (wintypes.HANDLE,), wintypes.BOOL
    k.ReadFile.argtypes = (wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD,
                           ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p)
    k.ReadFile.restype = wintypes.BOOL
    k.WriteFile.argtypes = (wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD,
                            ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p)
    k.WriteFile.restype = wintypes.BOOL
    k.WaitForSingleObject.argtypes = (wintypes.HANDLE, wintypes.DWORD)
    k.WaitForSingleObject.restype = wintypes.DWORD
    k.GetExitCodeProcess.argtypes = (wintypes.HANDLE, ctypes.POINTER(wintypes.DWORD))
    k.GetExitCodeProcess.restype = wintypes.BOOL
    k.TerminateProcess.argtypes = (wintypes.HANDLE, wintypes.UINT)
    k.TerminateProcess.restype = wintypes.BOOL
    return k, create, close, resize


def _env_block(env):
    """UTF-16LE NUL-terminated environment block for CreateProcessW, or None."""
    if env is None:
        return None
    blob = '\x00'.join('%s=%s' % (k, v) for k, v in env.items()) + '\x00\x00'
    return ctypes.create_string_buffer(blob.encode('utf-16le'))


class Pseudo:
    """A pseudoconsole of `size` cells, the system's or `conpty`'s: a process started in it, what it writes handed to
    `heard` as it comes, its question of the cursor's place answered; closed with its process's handles at the end."""

    def __init__(self, size, conpty=None, heard=lambda data: None):
        self.k, self._create, self._close, self._resize = kernel(conpty)
        self.size, self.heard = size, heard
        self.reads, self.writes = wintypes.HANDLE(), wintypes.HANDLE()      # this side's ends
        self._from, self._to = wintypes.HANDLE(), wintypes.HANDLE()         # the console's, its own once it stands
        self.console, self.started = ctypes.c_void_p(), ProcessInfo()
        self.attributes: Any = None
        self.drainer: threading.Thread | None = None
        self._closed = False

    def __enter__(self):
        try:
            self._stand()
        except BaseException:
            self.close()
            raise
        return self

    def __exit__(self, *_exc):
        self.close()

    def _stand(self):
        """The pipes, the console between them, and the attribute that ties a process to that console."""
        k = self.k
        for read, write in ((self._from, self.writes), (self.reads, self._to)):
            if not k.CreatePipe(ctypes.byref(read), ctypes.byref(write), None, 0):
                raise OSError('CreatePipe failed')
        if self._create(Coord(*self.size), self._from, self._to, 0, ctypes.byref(self.console)):
            raise OSError('CreatePseudoConsole failed')
        k.CloseHandle(self._from)
        self._from = wintypes.HANDLE()
        k.CloseHandle(self._to)
        self._to = wintypes.HANDLE()
        size = ctypes.c_size_t()
        k.InitializeProcThreadAttributeList(None, 1, 0, ctypes.byref(size))
        attributes = ctypes.create_string_buffer(size.value)
        if not k.InitializeProcThreadAttributeList(attributes, 1, 0, ctypes.byref(size)):
            raise OSError('InitializeProcThreadAttributeList failed')
        self.attributes = attributes
        k.UpdateProcThreadAttribute(attributes, 0, 0x00020016, self.console, ctypes.sizeof(ctypes.c_void_p), None, None)

    def write(self, text):
        """`text` typed at the process."""
        data, done = text.encode('utf-8'), wintypes.DWORD()
        self.k.WriteFile(self.writes, data, len(data), ctypes.byref(done), None)

    def resize(self, size):
        """The console's window made `size` cells; its process is told by the console."""
        self.size = size
        if self._resize(self.console, Coord(*size)):
            raise OSError('ResizePseudoConsole failed')

    def _drain(self):
        """The pseudoconsole's output read away, its cursor-position question answered."""
        buf, got = ctypes.create_string_buffer(1 << 16), wintypes.DWORD()
        while self.k.ReadFile(self.reads, buf, 1 << 16, ctypes.byref(got), None) and got.value:
            said = buf.raw[:got.value]
            self.heard(said)
            if b'\x1b[6n' in said:
                self.write(ESC + '[1;1R')

    def start(self, words, root, env=None):
        """The command `words` run in it from the folder `root`, its output read from now on."""
        info = StartupInfoEx()
        info.StartupInfo.cb, info.lpAttributeList = ctypes.sizeof(info), ctypes.addressof(self.attributes)
        # The pseudoconsole's own handles, not this process's: with its stdio redirected (a pipe, a shell's
        # capture) a child takes those unless told to use none (STARTF_USESTDHANDLES, all null).
        info.StartupInfo.dwFlags = 0x00000100
        line = ctypes.create_unicode_buffer(subprocess.list2cmdline(words))
        env_buf = _env_block(env)
        flags = 0x00080000 | (0x00000400 if env_buf is not None else 0)
        if not self.k.CreateProcessW(None, line, None, None, False, flags, env_buf, root, ctypes.byref(info),
                                     ctypes.byref(self.started)):
            raise OSError('CreateProcessW failed: %d' % ctypes.get_last_error())
        self.drainer = threading.Thread(target=self._drain, daemon=True)
        self.drainer.start()

    def wait(self, ms=0xFFFFFFFF):
        """The process waited for, `ms` at most."""
        self.k.WaitForSingleObject(self.started.hProcess, ms)

    def code(self):
        """The process's exit code, None where it still runs."""
        if not self.started.hProcess:
            return None
        told = wintypes.DWORD()
        self.k.GetExitCodeProcess(self.started.hProcess, ctypes.byref(told))
        return None if told.value == STILL_ACTIVE else told.value

    def close(self):
        """Every handle, the console, what reads it and the attributes let go."""
        if self._closed:
            return
        self._closed = True
        if self.started.hProcess and self.code() is None:
            self.k.TerminateProcess(self.started.hProcess, 1)
            self.k.WaitForSingleObject(self.started.hProcess, CLOSE_WAIT_MS)
        if self.console.value:
            self._close(self.console)
            self.console = ctypes.c_void_p()
        if self.drainer is not None:
            self.drainer.join(timeout=CLOSE_JOIN_S)
        handles = (self.started.hProcess, self.started.hThread, self._from, self._to, self.writes, self.reads)
        self.started = ProcessInfo()
        self._from, self._to = wintypes.HANDLE(), wintypes.HANDLE()
        self.writes, self.reads = wintypes.HANDLE(), wintypes.HANDLE()
        for handle in handles:
            if handle:
                self.k.CloseHandle(handle)
        if self.attributes is not None:
            self.k.DeleteProcThreadAttributeList(self.attributes)


def run(steps=STEPS, conpty=None):
    """What the child's keys made of `steps`, written to its pseudoconsole (the system's, or `conpty`'s) a
    PAUSE_S apart: a dict a poll that made anything."""
    seconds = 3.0 + PAUSE_S * len(steps)
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    with tempfile.TemporaryDirectory() as folder, Pseudo((COLUMNS, ROWS), conpty) as pseudo:
        log, script = os.path.join(folder, TOLD), os.path.join(folder, SCRIPT)
        with open(script, 'w', encoding='utf-8') as f:
            f.write(CHILD)
        pseudo.start([sys.executable, '-X', 'utf8', script, root, log, str(seconds)], root)
        time.sleep(2.0)
        for _name, sent in steps:
            pseudo.write(sent)
            time.sleep(PAUSE_S)
        pseudo.wait(int(1000 * (seconds + 5)))
        with open(log, encoding='utf-8') as f:
            return [json.loads(text) for text in f.read().splitlines()]


def main():
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    parser.add_argument('--conpty', help="a conpty.dll to make the pseudoconsole with (OpenConsole beside it)")
    args = parser.parse_args()
    for step, (name, sent) in enumerate(STEPS):
        print('%2d  %-20s %r' % (step, name, sent))
    print("-- the page's keys in %s pseudoconsole made of it:" % ('that' if args.conpty else "the system's"))
    for made in run(conpty=args.conpty):
        print('    %s' % ', '.join('%s %r' % kv for kv in made.items() if kv[1] not in (None, [], 0.0, (0.0, 0.0),
                                                                                       [0.0, 0.0], False)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
