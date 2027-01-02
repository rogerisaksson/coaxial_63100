"""A drawing's pieces spread over processes, each by its name, as many at once as the machine carries.

The CAD kernel holds Python's lock while it cuts, so pieces of one drawing go side by side only in processes of their
own; each lays what it made in the cache the drawing is read from, and the caller reads it there.
"""
import os
import queue
import subprocess
import sys
import threading

from coaxial import memory
from machine.process import tether

#: What a piece's process takes of memory at the most, bytes: 0.6 to 1.3 GB measured; what is left free beside them.
PIECE_B, SPARE_B = 1.4e9, 2e9


def width(pieces):
    """How many of `pieces` pieces go at once: a processor each, and memory for each; one at least."""
    free = memory.physical()[1]
    room = pieces if free is None else int((free - SPARE_B) // PIECE_B)
    given = getattr(os, 'process_cpu_count', os.cpu_count)() or 1
    return max(1, min(pieces, given, room))


def _stop_active(active, lock):
    """Terminate all active worker subprocesses after a sibling failure."""
    with lock:
        procs = list(active)
    for proc in procs:
        try:
            proc.terminate()
        except OSError:
            pass


def _run_one(code, active, active_lock):
    """Run one drawing worker script in a subprocess, tracking it while active."""
    with subprocess.Popen([sys.executable, '-X', 'utf8', '-c', code], stdin=subprocess.DEVNULL,
                          stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True, encoding='utf-8',
                          errors='replace') as process:
        tether.hold(process)
        with active_lock:
            active.add(process)
        try:
            words = process.communicate()[1]
        finally:
            with active_lock:
                active.discard(process)
        return process.returncode, words


def run(codes, on_done=lambda name: None):
    """Each of `codes` {name: python source} run to its end in a process of its own, in their order, `width` at once;
    `on_done` told each name as it ends, in this thread. The first that failed raised with its last words."""
    if not codes:
        return
    waiting: queue.Queue = queue.Queue(len(codes))
    ended: queue.Queue = queue.Queue(len(codes))
    stop = threading.Event()
    active: set = set()
    active_lock = threading.Lock()
    for item in codes.items():
        waiting.put(item)

    def lane():
        """Pieces one after another till none waits or a sibling fails."""
        while not stop.is_set():
            try:
                name, code = waiting.get_nowait()
            except queue.Empty:
                return
            try:
                returncode, words = _run_one(code, active, active_lock)
                ended.put((name, returncode, words))
            except OSError as fault:
                ended.put((name, 1, str(fault)))

    threads = [threading.Thread(target=lane, name='drawn abreast', daemon=True) for _ in range(width(len(codes)))]
    for thr in threads:
        thr.start()
    try:
        for _ in codes:
            name, code, words = ended.get()
            if code:
                raise RuntimeError('%s was not drawn: %s' % (name, (words or '').strip()[-400:] or 'exit %d' % code))
            on_done(name)
    finally:
        stop.set()
        _stop_active(active, active_lock)
        for thr in threads:
            thr.join(timeout=2.0)
