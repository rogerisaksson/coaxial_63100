"""The robot's recordings and their writers (test_gate): written whole, let go, up late or dead."""
import functools
import os
import sys
import tempfile
import threading
import time

from tools.dev.job_limit import bounded

#: How long the writers of ended recordings are waited for, s, by hand: in a relay's job what is left of its limit
#: (`job_limit.bounded`).
LET_GO_S = 30.0


def _writers(me):
    """The gate writers process `me` runs (`gate_writer.Writer.begun`): on Windows a venv's python is one that starts another by the same line
    and ends it with itself, and the two are one writer."""
    import psutil
    out = {}
    for child in me.children(recursive=True):
        try:
            out.update({child.pid: (child, child.ppid())} if 'machine.rig.gate' in ' '.join(child.cmdline()) else {})
        except psutil.Error:
            pass
    return [child for child, parent in out.values() if parent not in out]


def test_a_recording_ended_lets_its_writer_go(report):
    """The robot's recordings begun and ended as its page's R does (`watch.recorded`), each a name in recordings as
    the page's are: each written, and each ended let go - its hook off the robot's passes, its writer's process
    ended. Kept, every recording left a process, two threads and a hook a pass for the robot's session."""
    import psutil
    from machine.process import introspect, worker
    me, s = psutil.Process(), worker.session()
    hooks, ran = len(s['each']), len(_writers(me))
    names = ['test_gate_%d_r%d' % (os.getpid(), k) for k in range(3)]
    paths = [os.path.join(introspect.RECORDINGS, name + '.jsonl') for name in names]
    try:
        for name in names:
            worker.apply(s, {'record': name})
            for _ in range(60):
                worker.stepped(s)
            worker.apply(s, {'record': None})
        t0, let_go_s = time.monotonic(), bounded(LET_GO_S)
        while len(_writers(me)) > ran and time.monotonic() - t0 < let_go_s:
            time.sleep(0.05)
        sizes = [os.path.getsize(path) for path in paths if os.path.exists(path)]
    finally:
        for path in paths:
            if os.path.exists(path):
                os.remove(path)
    report.check('three recordings written, each ended let go: its hook off the robot\'s passes, its writer ended',
                 len(sizes) == 3 and all(sizes) and len(s['each']) == hooks and len(_writers(me)) == ran,
                 (sizes, len(s['each']) - hooks, len(_writers(me)) - ran, 'waited %.0f s at the most' % let_go_s))


#: How long after its page is left a held writer begins, s, past the second the page waits unasked; how long the robot's
#: process may take to come up, and how much of it is recorded, s.
LATE_S, UP_S, RECORDED_S = 2.5, 240.0, 0.3
#: A gate writer that begins once a file lies at a path: a Python slow to start on a loaded machine, as slow as told.
HELD = ('import os, runpy, sys, time\nwhile not os.path.exists(%r):\n    time.sleep(0.01)\n'
        "sys.argv = ['gate'] + %r\nrunpy.run_module('machine.rig.gate', run_name='__main__')")


def _ended_held(s, name, let):
    """A recording `name` of the session `s` begun and ended, its writer held till a file lies at `let`: the writers there
    are as the robot's loop goes on."""
    import psutil
    from machine.process import worker
    from machine.rig import gate_writer
    own = gate_writer.writer_argv
    gate_writer.writer_argv = lambda: [sys.executable, '-c', HELD % (let, own()[own().index('machine.rig.gate') + 1:])]
    try:
        worker.apply(s, {'record': name})
        for _ in range(60):
            worker.stepped(s)
        worker.apply(s, {'record': None})
    finally:
        gate_writer.writer_argv = own
    return _writers(psutil.Process())


def _run_held(let, *args, **told):
    """The robot's process (`worker.run`), its recordings' writers held till a file lies at `let`."""
    from machine.process import worker
    from machine.rig import gate_writer
    own = gate_writer.writer_argv
    gate_writer.writer_argv = lambda: [sys.executable, '-c', HELD % (let, own()[own().index('machine.rig.gate') + 1:])]
    worker.run(*args, **told)


def _laid(path):
    """A file of nothing at `path`."""
    with open(path, 'w', encoding='utf-8'):
        pass


def test_the_page_left_waits_for_its_recording(report):
    """The robot's process ended as its page is left, a recording just ended and its writer up LATE_S after: the page waits
    while the process says it writes (`Running.close`), a second past the last it hears - its eyes and its planner closed
    first, it said so too late, and the recording went with it."""
    from machine.process import introspect, worker
    name = 'test_gate_%d_left' % os.getpid()
    path = os.path.join(introspect.RECORDINGS, name + '.jsonl')
    with tempfile.TemporaryDirectory() as folder:
        let, own = os.path.join(folder, 'let'), worker.run
        worker.run = functools.partial(_run_held, let)
        try:
            body = worker.Running()
        finally:
            worker.run = own
        try:
            until = time.monotonic() + bounded(UP_S)
            while body.latest() is None and body.alive() and time.monotonic() < until:
                time.sleep(0.05)
            body.send(record=name)
            began = (body.latest() or {}).get('t', 0.0)
            while body.alive() and (body.latest() or {}).get('t', 0.0) < began + RECORDED_S and time.monotonic() < until:
                time.sleep(0.05)
            body.send(record=None)
        finally:
            late = threading.Timer(LATE_S, _laid, (let,))
            late.start()
            body.close()
            late.join()
        whole = os.path.exists(path) and os.path.getsize(path) > 0
        if whole:
            os.remove(path)
    report.check('the page left waits for its recording, its writer up late', whole, 'its writer up %.1f s late' % LATE_S)


def test_a_recording_waits_for_its_writer(report):
    """A recording ended before its writer is up is written whole, the robot's loop not held for it: let go in the loop the
    robot stood 1.7 s at every recording's end, and a writer up 6 s late was ended first, its recording gone and nothing
    said. One whose writer dies is told on the robot's page."""
    from machine.process import introspect, worker
    from machine.rig import gate, gate_writer
    s, names = worker.session(), ['test_gate_%d_%s' % (os.getpid(), kind) for kind in ('late', 'dead')]
    late, dead = (os.path.join(introspect.RECORDINGS, name + '.jsonl') for name in names)
    let_go_s = bounded(LET_GO_S)
    with tempfile.TemporaryDirectory() as folder:
        lets = [os.path.join(folder, name) for name in names]
        try:
            beside, early = len(_ended_held(s, names[0], lets[0])), os.path.exists(late)
            _laid(lets[0])
            for writer in gate_writer.writing():
                writer.join(let_go_s)
            whole = os.path.exists(late) and gate.read(late)[-1]['trailer'] is not None
            told = s['refused']
            for process in _ended_held(s, names[1], lets[1]):
                process.kill()
            for writer in gate_writer.writing():
                writer.join(let_go_s)
            lost = s['refused']
        finally:
            for path in (late, dead):
                if os.path.exists(path):
                    os.remove(path)
    report.check("a recording ended before its writer is up is written whole, the robot's loop gone on beside it",
                 beside == 1 and not early and whole and not told and not gate_writer.writing(),
                 'writers beside the loop %d, written before one was up %s, whole %s, refused %s' % (beside, early, whole, told))
    report.check("one whose writer dies is told on the robot's page", names[1] in (lost or ''), lost)
