"""A held build in a process of its own, booked in the relay's ledger while it runs (`held.batched`).

    got = held_apart.apart(module, 'build', payload, key)   # (the process, its booking), or None
"""
import contextlib
import itertools
import json
import os
import pickle
import subprocess
import sys
import time

from tools.cores import build
from tools.cores.held import let_go

#: The mark of a build under way (key), what a build's process is handed (its maker's process, a count).
MARKER, PAYLOAD = 'building_%s.json', 'payload_%d_%d.pkl'
#: What a build's process runs, its module and its function told: the payload read and let go, its mark after.
APART = ('import os, pickle, sys\nfrom %s import %s as f\nwith open(sys.argv[1], "rb") as g:\n    a = pickle.load(g)\n'
         'os.remove(sys.argv[1])\ntry:\n    f(*a)\nfinally:\n    try:\n        os.remove(sys.argv[2])\n'
         '    except OSError:\n        pass\n')
#: A build apart's commit, booked in the relay's ledger: a first build peaks 1.36 GB, gcc 0.79 of it.
APART_GB = 1.5
_count = itertools.count()


def _building(marker):
    """Whether a live process builds what the file `marker` marks: a dead one's mark is let go."""
    from tools.dev import census
    try:
        with open(marker, encoding='utf-8') as f:
            meta = json.load(f)
        if census.alive_since(meta['pid'], float(meta.get('at', time.time()))):
            return True
        let_go(marker)
        return False
    except (OSError, ValueError, KeyError):
        return False


def _marked(marker, pid, at):
    """The file `marker` told that process `pid` builds since `at`."""
    with open(marker, 'w', encoding='utf-8') as f:
        json.dump({'pid': pid, 'at': at}, f)


def _begun(module, fn, path, marker, log_path):
    """The process that runs `module.fn` on what the file `path` holds, its build marked in `marker`, its words in
    `log_path`."""
    host = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    env = dict(os.environ, OPENBLAS_NUM_THREADS='1',
               PYTHONPATH=os.pathsep.join([host] + [p for p in os.environ.get('PYTHONPATH', '').split(os.pathsep) if p]))
    from machine.process import placed
    _marked(marker, os.getpid(), time.time())
    try:
        with open(log_path, 'w', encoding='utf-8') as log:
            proc = subprocess.Popen([sys.executable, '-c', APART % (module, fn), path, marker], cwd=host, env=env, stdout=log,
                                    stderr=subprocess.STDOUT, creationflags=placed.begun())
    except BaseException:
        let_go(marker, log_path)
        raise
    with contextlib.suppress(OSError):
        _marked(marker, proc.pid, time.time() + 1.0)
    if proc.poll() is not None:
        let_go(marker)
    setattr(proc, '_apart_cleanup', (path, marker, log_path))
    return proc


def apart(module, fn, payload, key):
    """`module.fn(*payload)` in a process of its own - a build's trace holds its own interpreter, not
    the caller's -, `payload` pickled beside the builds, the process booked in the relay's ledger
    (APART_GB) while it runs: begun only where the machine's commit holds it and no live process
    builds `key` (`bookings.admitted`). (the process, running; its booking), or None - its words in
    gen/<its payload>.log."""
    from tools.dev import bookings
    folder = os.path.join(build.OUT, 'gen')
    os.makedirs(folder, exist_ok=True)
    marker = os.path.join(folder, MARKER % key)
    path = os.path.join(folder, PAYLOAD % (os.getpid(), next(_count)))
    with open(path, 'wb') as f:
        pickle.dump(payload, f)
    try:
        got = bookings.admitted(APART_GB, lambda: _begun(module, fn, path, marker, path[:-4] + '.log'), 'apart',
                                lambda: _building(marker))
    except BaseException:
        let_go(path)
        raise
    if got is None:
        let_go(path)
    return got
