#!/usr/bin/env python3
"""The relay's warm Linux containers sharing this host (`tools.dev.linux_pool`): as many batons as its suites and the
room ask, each waiting its turn in the ledger and giving it up when its pool ends; each let go once the relay's jobs
have all entered it and no longer need it (`Pool.expect`, `Pool._spare`); and an emulated target's C cores built at
this host's own speed, by the cross gcc of the arm64 image's version (`tools.dev.linux_cross`, `build.CROSS`)."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report


def test_a_container_relay_shares_the_machine(report):
    """`linux_pool.wanted`: a container relay asks for BATONS batons unless told, fewer where its suites (a sharded
    one four) or the room ask fewer, one at least; told, as many as the room holds. A baton waiting its turn in the
    ledger (`ledger.reserved`) gives it up when its pool ends (`stop`): no booking, no ticket left."""
    import tempfile
    import threading
    from tools.dev import ledger, linux_pool
    from tools.dev.suites import ORTHO
    many, one = tuple('test_%d.py' % k for k in range(2 * linux_pool.BATONS)), ('test_ci.py',)
    sizes = [linux_pool.wanted(9, many), linux_pool.wanted(4, many), linux_pool.wanted(9, one),
             linux_pool.wanted(9, (ORTHO,) + one), linux_pool.wanted(9, ()), linux_pool.wanted(9, many, 12),
             linux_pool.wanted(9, one, 3)]
    report.check('a container relay: BATONS (8) unless told, fewer for fewer suites or less room; told, the room at most',
                 linux_pool.BATONS == 8 and sizes == [8, 4, 1, 5, 8, 9, 3], str(sizes))
    with tempfile.TemporaryDirectory() as folder:
        stop, got = threading.Event(), []
        with ledger.reserved(2, 0.0, 'linux-3.12-r1', ledger=folder, width=2, free=100.0):
            waiter = ledger.reserved(2, 0.0, 'linux-3.12-r2', ledger=folder, width=2, free=100.0, stop=stop)
            runner = threading.Thread(target=lambda: got.append(waiter.__enter__().path), daemon=True)
            runner.start()
            runner.join(1.5 * ledger.POLL_S)
            queued = [line for line in ledger.said(folder, width=2) if line.startswith('waiting: container linux-3.12-r2')]
            stop.set()
            runner.join(3 * ledger.POLL_S)
            left = [line for line in ledger.said(folder, width=2) if line.startswith('waiting:')]
    report.check('a baton waiting its turn is in the queue; its pool ended, it gives the turn up: no booking, no ticket',
                 len(queued) == 1 and got == [None] and left == [], 'queued %s, got %s, left %s' % (queued, got, left))


class _Box:
    """A container of the tests' own: its job's answer at once, or once `held` is set; removed, gone."""

    def __init__(self, name, held=None):
        self.name, self.held, self.gone, self.inside = name, held, False, __import__('threading').Event()

    def exec_run(self, _cmd, **_kw):
        self.inside.set()
        if self.held is not None:
            self.held.wait(10.0)
        return 0, b'1 passed, 0 failed\n'

    def remove(self, force=False):
        self.gone = force


def test_an_emulated_relay_leaves_as_it_drains(report):
    """`linux_pool.Pool._spare`: once every job of its relay has entered it (`expect`), the batons past the jobs in
    flight let go - a job waiting for a container one in flight, never left without one; and an emulated target's
    cores built crossed (`linux_cross`, `build.CROSS`): a cross compiler builds for COAXIAL_ISA, none set refused, set
    no probe of this processor; the cross gcc's version read as the image's is, its program's loads let go."""
    import threading
    import types
    from tools.dev import focus, linux_pool, linux_cross
    from tools.cores import build
    freed = []

    def pool_of(*boxes):
        pool = linux_pool.Pool('linux')
        pool.env, pool.workdir = {}, '/w'
        for box in boxes:
            pool._slots.append((box, 'nowhere.online', types.SimpleNamespace(__exit__=lambda *a: freed.append(1)), 4, 8))
            pool._free.put(box)
        return pool
    boxes = [_Box('r%d' % k) for k in range(3)]
    pool = pool_of(*boxes)
    pool.expect(2)
    first = pool(focus.Job('a', ['a']))
    kept = [b.gone for b in boxes]
    last = pool(focus.Job('b', ['b']))
    report.check('a drained relay lets each baton go past its jobs in flight: none before its last job entered, all '
                 'after it ended, each booking freed', kept == [False] * 3 and all(b.gone for b in boxes)
                 and len(freed) == 3 and not pool._slots and first[1] == last[1] == 0, '%s %s' % (kept, freed))
    held = threading.Event()
    one = _Box('r9', held)
    pool, got = pool_of(one), []
    pool.expect(2)
    runs = [threading.Thread(target=lambda n=n: got.append(pool(focus.Job(n, [n])))) for n in 'ab']
    runs[0].start()
    one.inside.wait(10.0)
    runs[1].start()
    while pool._entered < 2:
        held.wait(0.01)
    waited = one.gone
    held.set()
    for run in runs:
        run.join(10.0)
    report.check('a job waiting for the last container keeps it: both ran, the container let go after the second',
                 not waited and len(got) == 2 and one.gone, '%s %s' % (waited, got))
    was = {k: os.environ.pop(k, None) for k in (build.CROSS, 'COAXIAL_ISA')}
    try:
        os.environ[build.CROSS] = 'aarch64-linux-gnu-gcc-15'
        try:
            bare = build.native()
        except RuntimeError as exc:
            bare = str(exc)
        os.environ['COAXIAL_ISA'] = 'sve2'
        flags, cc = build.native(), build.find_cc()
    finally:
        for k, v in was.items():
            os.environ.pop(k, None) if v is None else os.environ.__setitem__(k, v)
    said = lambda line: (lambda argv: (0, line))
    program = linux_cross.script(['from tools.cores import se3; se3.library(False); se3.library(True)'])
    compile(program, 'cross', 'exec')
    report.check("a cross compiler: refused with no target, its flags the target's unprobed, it the compiler; its "
                 "version as the image's gcc says it, none where it fails; each library's load let go",
                 'none is set' in str(bare) and flags == ('-ffp-contract=off',) + build.TARGETS['sve2']
                 and cc == 'aarch64-linux-gnu-gcc-15'
                 and linux_cross.version(said(b'aarch64-linux-gnu-gcc-15 (Ubuntu 15.2.0-16ubuntu1) 15.2.0\nC'), 'x')
                 == linux_cross.version(said(b'gcc (Ubuntu 15.2.0-16ubuntu1) 15.2.0'), 'gcc')
                 == '(Ubuntu 15.2.0-16ubuntu1) 15.2.0' and linux_cross.version(lambda argv: (1, b''), 'gcc') is None
                 and program.count('except OSError') == 2, '%s | %s | %s' % (bare, flags, cc))


ROSTER = (test_a_container_relay_shares_the_machine, test_an_emulated_relay_leaves_as_it_drains)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
