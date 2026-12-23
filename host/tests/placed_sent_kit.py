"""A job sent its emulator's cores, a Renode bound to them, live on this host (test_placed)."""
import json
import os
import subprocess
import sys
import tempfile


def a_job_is_sent_its_emulator_s_cores(report, env):
    """`focus.run` and `probes.Cored` on this host's cores, the jobs' processes started with `env`: what
    test_placed's test of the name tells."""
    from machine.process import placed
    from tools.dev import bookings, census, focus, ledger
    from tools.emu.probes import Cored
    cores = [mask for _klass, mask in placed.topology()[0]]
    if len(cores) < 2:
        report.check("a job is sent its emulator's cores (this host tells no two cores to bind to)", True, str(cores))
        return

    def whole(mask):
        """The cores `mask` holds whole; none where it splits one."""
        return [] if any(core & mask not in (0, core) for core in cores) else [c for c in cores if c & mask]

    probe = [sys.executable, '-X', 'utf8', '-c', 'import os; from machine.process import placed; '
             'print("%%x %%s" %% (placed.now(), os.environ["%s"]))' % focus.SENT]
    # The stand-in says its own process once it runs: a virtual environment's python on Windows is a launcher, the
    # interpreter its child, born after the launcher - bound and counted by the launcher's, a late child was neither.
    waits = [sys.executable, '-X', 'utf8', '-c', 'import os, sys; from machine.process import placed; '
             'print(os.getpid(), flush=True); sys.stdin.readline(); print("%x" % placed.now(), flush=True)']
    with tempfile.TemporaryDirectory() as folder:
        paths = [os.path.join(folder, '%d-%d' % (os.getpid(), k)) for k in (1, 2)]
        said = [focus.run(focus.Job(name, probe, cores=n), env, path)[0].split()
                for name, n, path in zip(('asked', 'plain'), (3, 1), paths)]
        booked = []
        for path in paths:
            with open(path, encoding='utf-8') as f:
                booked.append(json.load(f)['cores'])

        def bound(given, port):
            """A stand-in for a Renode of two machines bound as one is, `given` sent it: (its processors, the
            cores it took, whether it lay in the ledger while it ran and is gone after, the processes the ledger
            leaves out of this one's tree, booked as a job, for the cores booked, the view's lines of it)."""
            with subprocess.Popen(waits, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env) as child:
                cored = Cored(int(child.stdout.readline()) if child.stdout is not None else child.pid, 2, port,
                              sent=given, ledger=folder)
                booking, took = cored.booking, len(cored.holds)
                lay = booking is not None and os.path.exists(booking)
                job = os.path.join(folder, '%d-9' % os.getpid())
                focus.booked(job, 0.0, os.getpid())
                left = len(census.Snapshot().tree([os.getpid()])) + 2 * lay - focus.tally(folder)[0]
                os.remove(job)
                view = [line for line in ledger.said(folder) if line.startswith('emulator')]
                mask = int(child.communicate('\n')[0].strip() or '0', 16)
            cored.free()
            return mask, took, lay and booking is not None and not os.path.exists(booking), left, view

        pair = cores[-1] | cores[-2]
        with_sent, with_none = bound(pair, 1), bound(0, 2)
        nest = os.path.join(folder, '%d-1' % os.getpid())
        focus.booked(nest, 0.0, os.getpid())
        nested_ok = bookings.nested(folder)
        os.remove(nest)
        nested_ok = nested_ok and not bookings.nested(folder)
    (mine, sent), (_plain, none) = [(int(mask, 16), int(rest, 16)) for mask, rest in said]
    held = len(whole(mine)) == 1 or mine == placed.now()
    along = sent == 0 or (len(whole(sent)) == 2 and not sent & mine)
    # Short of claims, every processor but the system's (processor 0's core): the operating system keeps one.
    spare = sum(core for core in cores if not core & 1) or sum(cores)
    itself = (with_none[1] == 2 and len(whole(with_none[0])) == 2) or (with_none[1] == 0 and with_none[0] == spare)
    listed = [line for line in with_none[4] if line.startswith('emulator renode-2 (process %d, ' % os.getpid())
              and line.endswith('): 2 cores, 0.0 GB')]
    report.check('a job of three cores held to one, sent two apart from it where they are free and booked as three '
                 'with them; a job of one sent none; a Renode bound to the cores sent it, unbooked; with none sent to '
                 'two it takes itself or any given but the system\'s, booked while it runs, counted by its cores '
                 'alone and listed with the process that started it',
                 held and along and none == 0 and booked == [3 if sent else 0, 0]
                 and with_sent == (pair, 0, False, 0, []) and itself and with_none[2] and with_none[3] >= 1
                 and len(listed) == 1 and nested_ok,
                 'mine %x, sent %x, plain sent %x, booked %s; sent %x: %s; none sent: %s of %x'
                 % (mine, sent, none, booked, pair, with_sent, with_none, sum(cores)))
