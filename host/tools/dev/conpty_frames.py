#!/usr/bin/env python3
"""A page's frames as a pseudoconsole hands them on (VS Code's), against when the page wrote them.

    python -X utf8 tools/dev/conpty_frames.py quad                 # the system's pseudoconsole
    python -X utf8 tools/dev/conpty_frames.py humanoid --vscode    # VS Code's: node-pty's conpty.dll
    python -X utf8 tools/dev/conpty_frames.py quad --conpty DLL    # a conpty.dll told

A terminal on Windows reads no program: it reads a pseudoconsole (conhost, or the OpenConsole beside VS Code's
conpty.dll), which takes the program's bytes into a buffer of its own and paints that buffer to the terminal as
VT, on a clock of its own. Here a page (`python -m terminal PAGE --simulated --frames N`) runs in one of SIZE,
its writer tracing each frame it wrote (terminal.ui.tty_out.TRACE), and each chunk the pseudoconsole hands on is
timed as it arrives - the pipe VS Code's xterm.js reads. Both on time.perf_counter, the host's one clock. The page's
hot frames (the first third left out, its warm-up): the period of the page's writes; the pseudoconsole's
paints (chunks less than GAP_S apart one paint) and their periods; how many paints each written frame became -
none: merged with the next, two or more: split, a half-frame shown -; and how long after a write its paint came.
Windows alone.
"""
import argparse
import ctypes
import glob
import os
import subprocess
import sys
import tempfile
import threading
import time
from ctypes import wintypes

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import conpty_input as con  # noqa: E402
from terminal.ui import tty_out  # noqa: E402

ESC = chr(27)
#: The pseudoconsole's window as a terminal opens it, cells.
SIZE = (150, 44)
#: Chunks a pseudoconsole hands on less than this apart are one paint, s; the share of frames left out as warm-up.
GAP_S, HOT_FROM = 0.002, 1.0 / 3.0
#: A period this far off the page's own median is off the beat, s.
OFF_S = 0.0034
#: VS Code's own pseudoconsole; what the page under the console notes its writes in; the shares told, percent.
CONPTY, WRITES, SHARES = 'conpty.dll', 'writes.txt', (50, 90, 99)
HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def vscode_conpty():
    """VS Code's conpty.dll (node-pty's, OpenConsole beside it) in its per-user install, the newest; None."""
    found = sorted(glob.glob(os.path.join(os.environ.get('LOCALAPPDATA', ''), 'Programs', 'Microsoft VS Code', '*',
                                          'resources', 'app', 'node_modules.asar.unpacked', 'node-pty', 'build',
                                          'Release', 'conpty', CONPTY)), key=os.path.getmtime)
    return found[-1] if found else None


def captured(page, frames, size, conpty):
    """`page` run `frames` frames in a pseudoconsole of `size` (the system's, or `conpty`'s): ([(its write's start,
    end, bytes)], [(when a chunk arrived, its bytes)]), both on time.perf_counter."""
    k, create, close = con.kernel(conpty)
    in_read, in_write, out_read, out_write = (wintypes.HANDLE() for _ in range(4))
    console, started = ctypes.c_void_p(), con.ProcessInfo()
    attributes, attr_init, drainer, chunks = None, False, None, []
    folder = tempfile.mkdtemp(prefix='conpty_frames_')
    trace = os.path.join(folder, WRITES)
    try:
        for read, write in ((in_read, in_write), (out_read, out_write)):
            if not k.CreatePipe(ctypes.byref(read), ctypes.byref(write), None, 0):
                raise OSError('CreatePipe failed')
        if create(con.Coord(*size), in_read, out_write, 0, ctypes.byref(console)):
            raise OSError('CreatePseudoConsole failed')
        k.CloseHandle(in_read)
        in_read = wintypes.HANDLE()
        k.CloseHandle(out_write)
        out_write = wintypes.HANDLE()
        count = ctypes.c_size_t()
        k.InitializeProcThreadAttributeList(None, 1, 0, ctypes.byref(count))
        attributes = ctypes.create_string_buffer(count.value)
        if not k.InitializeProcThreadAttributeList(attributes, 1, 0, ctypes.byref(count)):
            raise OSError('InitializeProcThreadAttributeList failed')
        attr_init = True
        k.UpdateProcThreadAttribute(attributes, 0, 0x00020016, console, ctypes.sizeof(ctypes.c_void_p), None, None)
        info = con.StartupInfoEx()
        info.StartupInfo.cb, info.lpAttributeList = ctypes.sizeof(info), ctypes.addressof(attributes)
        info.StartupInfo.dwFlags = 0x00000100        # the pseudoconsole's handles, not this process's (conpty_input)

        def answered(text):
            data, done = text.encode('ascii'), wintypes.DWORD()
            k.WriteFile(in_write, data, len(data), ctypes.byref(done), None)

        def drain():
            buf, got = ctypes.create_string_buffer(1 << 16), wintypes.DWORD()
            while k.ReadFile(out_read, buf, 1 << 16, ctypes.byref(got), None) and got.value:
                chunks.append((time.perf_counter(), got.value))
                if ESC + '[6n' in buf.raw[:got.value].decode('utf-8', 'replace'):
                    answered(ESC + '[1;1R')

        os.environ[tty_out.TRACE] = trace          # the child takes this process's environment
        line = subprocess.list2cmdline([sys.executable, '-X', 'utf8', '-m', 'terminal', page, '--simulated',
                                        '--frames', str(frames)])
        if not k.CreateProcessW(None, ctypes.create_unicode_buffer(line), None, None, False, 0x00080000, None, HOST,
                                ctypes.byref(info), ctypes.byref(started)):
            raise OSError('CreateProcessW failed: %d' % ctypes.get_last_error())
        drainer = threading.Thread(target=drain, daemon=True)
        drainer.start()
        k.WaitForSingleObject(started.hProcess, 0xFFFFFFFF)
        with open(trace, encoding='ascii') as f:
            writes = [tuple(float(x) for x in line.split()[:3]) for line in f if line.strip()]
        return writes, chunks
    finally:
        os.environ.pop(tty_out.TRACE, None)
        for handle in (started.hProcess, started.hThread, in_read, out_write, in_write):
            if handle:
                k.CloseHandle(handle)
        if console.value:
            close(console)
        if drainer is not None:
            drainer.join(timeout=2.0)
        if out_read:
            k.CloseHandle(out_read)
        if attr_init and attributes is not None:
            k.DeleteProcThreadAttributeList(attributes)
        for name in glob.glob(os.path.join(folder, '*')):
            os.remove(name)
        os.rmdir(folder)


def tails(x):
    """`x`'s median, 90th and 99th percentiles and its most, ms."""
    import numpy as np
    return 'p50 %.1f p90 %.1f p99 %.1f max %.1f' % (*np.percentile(x, SHARES), float(np.max(x)))


def told(writes, chunks):
    """The lines a capture says: the page's writes, the pseudoconsole's paints, what became of each frame."""
    import numpy as np
    hot = writes[int(len(writes) * HOT_FROM):]
    if len(hot) < 3 or not chunks:
        return ['too little: %d hot frames, %d chunks' % (len(hot), len(chunks))]
    wrote = np.array([w[1] for w in hot])
    paints = [chunks[0][0]] + [t for (p, _n), (t, _m) in zip(chunks, chunks[1:]) if t - p >= GAP_S]
    paints = np.array([t for t in paints if wrote[0] <= t <= wrote[-1]])
    written, painted = np.diff(wrote), np.diff(paints)
    beat = np.median(written)
    became = np.array([((paints >= a) & (paints < b)).sum() for a, b in zip(wrote, wrote[1:])])
    after = np.array([paints[paints >= w][0] - w for w in wrote if (paints >= w).any()])
    return ['frames %d hot, written: period %s ms, %d off the beat by %.1f ms or more'
            % (len(hot), tails(written * 1e3), int((np.abs(written - beat) > OFF_S).sum()), OFF_S * 1e3),
            'painted by the pseudoconsole: %d paints, period %s ms, %d off the beat'
            % (len(paints), tails(painted * 1e3), int((np.abs(painted - beat) > OFF_S).sum())),
            'each frame became: %s' % ', '.join('%d paint%s %d' % (n, '' if n == 1 else 's', int((became == n).sum()))
                                                 for n in sorted(set(became.tolist()))),
            'a write to its paint: %s ms' % tails(after * 1e3)]


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('page', help="a page of python -m terminal's")
    parser.add_argument('--frames', type=int, default=600)
    parser.add_argument('--size', type=int, nargs=2, default=SIZE, metavar=('COLS', 'ROWS'))
    parser.add_argument('--conpty', help='a conpty.dll to make the pseudoconsole with (OpenConsole beside it)')
    parser.add_argument('--vscode', action='store_true', help="VS Code's own conpty.dll")
    args = parser.parse_args(argv)
    conpty = args.conpty or (vscode_conpty() if args.vscode else None)
    if args.vscode and conpty is None:
        raise SystemExit('conpty_frames: no VS Code conpty.dll found under LOCALAPPDATA')
    print('-- %s in %s, %dx%d' % (args.page, conpty or "the system's pseudoconsole", *args.size))
    print('\n'.join(told(*captured(args.page, args.frames, tuple(args.size), conpty))))
    return 0


if __name__ == '__main__':
    sys.exit(main())
