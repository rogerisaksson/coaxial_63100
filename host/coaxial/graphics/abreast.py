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


def run(codes, on_done=lambda name: None):
    """Each of `codes` {name: python source} run to its end in a process of its own, in their order, `width` at once;
    `on_done` told each name as it ends, in this thread. The first that failed raised with its last words."""
    waiting: queue.Queue = queue.Queue(len(codes))
    ended: queue.Queue = queue.Queue(len(codes))
    for item in codes.items():
        waiting.put(item)

    def lane():
        """Pieces one after another till none waits."""
        while True:
            try:
                name, code = waiting.get_nowait()
            except queue.Empty:
                return
            try:
                with subprocess.Popen([sys.executable, '-X', 'utf8', '-c', code], stdin=subprocess.DEVNULL,
                                      stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True, encoding='utf-8',
                                      errors='replace') as process:
                    tether.hold(process)
                    words = process.communicate()[1]
                ended.put((name, process.returncode, words))
            except OSError as fault:
                ended.put((name, 1, str(fault)))

    for _ in range(width(len(codes))):
        threading.Thread(target=lane, name='drawn abreast', daemon=True).start()
    for _ in codes:
        name, code, words = ended.get()
        if code:
            raise RuntimeError('%s was not drawn: %s' % (name, (words or '').strip()[-400:] or 'exit %d' % code))
        on_done(name)
