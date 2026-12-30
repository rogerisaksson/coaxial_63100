#!/usr/bin/env python3
"""The machine's ledger as the relays ask it (`tools.dev.focus`, `tools.dev.ledger`).

A container's cores are counted, a suite asks the relay for its emulator, an ask reads the machine once and a
wide request keeps its turn. No relay is started: a ledger in a folder of the test's own, its tickets written
there. What CI left red and a run's fit to its host are test_ci's."""
import json
import os
import pathlib
import re
import subprocess
import sys
import tempfile
import time
import types

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from heavy_kit import test_heavy_tools_take_turns
from tools.dev.focus import chosen
from gynoid_kit import Report

#: How long another reader holds a booking open as it ends, s.
READ_S = 0.3


def test_the_ledger_counts_a_container_s_cores(report):
    """`tools.dev.ledger`: a container's booking holds its cores in the ledger while its block runs, waited for while
    the width is taken - a second container of one core finds none left of two, and finds it once the first is gone;
    one that waits is in the queue the view lists, and takes its cores once the first lets go -;
    `focus.tally` tells the cores beside the jobs; `said` lists the machine, its containers with their tree, its
    queue; `clean` removes what a relay that is gone left: its booking, its ticket, its half-written file."""
    import threading
    from tools.dev import census, focus, ledger
    with tempfile.TemporaryDirectory() as folder:
        with ledger.reserved(2, 0.0, 'linux-3.12', ledger=folder, width=2, free=100.0) as first:
            held, cores = first.path is not None, focus.tally(folder)[3]
            with ledger.reserved(1, 0.0, 'linux-3.14', ledger=folder, width=2, wait_s=0, free=100.0) as second:
                refused = second.path is None
            lines = ledger.said(folder, width=2)
        with ledger.reserved(1, 0.0, 'linux-3.14', ledger=folder, width=2, wait_s=0, free=100.0) as third:
            again = third.path is not None
        after = focus.tally(folder)[3]
        queued, got, queue = ledger.reserved(2, 0.0, 'linux-3.14', ledger=folder, width=2, free=100.0), [], []
        with ledger.reserved(2, 0.0, 'linux-3.12', ledger=folder, width=2, free=100.0):
            runner = threading.Thread(target=lambda: got.append(queued.__enter__().path), daemon=True)
            runner.start()
            while not queue and runner.is_alive():      # the ledger's lock: seconds, loaded
                runner.join(ledger.POLL_S)
                queue = [line for line in ledger.said(folder, width=2) if line.startswith('waiting: container linux-3.14')]
        runner.join()
        queued.__exit__(None, None, None)
        dead = next(pid for pid in range(2 ** 22 + 1, 2 ** 22 + 1000) if not census.alive(pid))
        for name in ('.wait-%d-jobs' % dead, '.%d-8.part' % dead):   # 8: booking 7's own part file is consumed by its laying
            with open(os.path.join(folder, name), 'w', encoding='utf-8') as f:
                json.dump({'relay': dead, 'count': 3, 'since': 0.0}, f)
        focus.booked(os.path.join(folder, '%d-7' % dead), 0.3, None, dead)
        swept, left = ledger.clean(folder, client=False), sorted(os.listdir(folder))
    report.check('a container booked holds its cores; a second finds none left of two, finds them once the first is '
                 'gone; the view lists it', held and cores == 2 and refused and again and after == 0
                 and any(line.startswith('container linux-3.12') and '2 cores' in line for line in lines)
                 and lines[0].startswith('machine:') and '2 taken' in lines[0]
                 and len(queue) == 1 and '2 cores' in queue[0] and got and got[0] is not None
                 and any(os.path.basename(str(focus.ROOT.parent)) in line for line in lines if line.startswith('container'))
                 and len(swept) == 2 and left == [],
                 '%s %s %s %s %s | queue %s, got %s | swept %s, left %s' % (cores, refused, again, after, lines, queue, got, swept, left))


def test_a_booking_goes_though_another_reads_it(report):
    """`bookings.removed`: a container's booking and its ticket go once whoever reads them lets go - Windows lets no open
    file go, and one left held its cores while its relay lived: the next container waited on it for ever."""
    import threading
    from tools.dev import ledger
    with tempfile.TemporaryDirectory() as folder:
        reading = threading.Event()

        def read():
            # as another relay's tally has the booking open
            with open(os.path.join(folder, os.listdir(folder)[0]), encoding='utf-8'):
                reading.set()
                time.sleep(READ_S)
        reader = threading.Thread(target=read, daemon=True)
        with ledger.reserved(1, 0.0, 'linux-3.12', ledger=folder, width=1, free=100.0):
            reader.start()
            reading.wait()
        gone = os.listdir(folder)
        reader.join()
    report.check('a booking another reads as it ends goes all the same', gone == [], gone)


def test_a_suite_asks_the_relay_for_its_emulator(report):
    """`suites.asked`: the line a suite asks the relay with, read, not run - the bus suite's test on Renode a limb
    of three machines, the emulator suite's words its groups, a suite that asks none, none -, and `chosen` runs a
    suite's rest without the tests a `--but=` names."""
    from tools.dev import focus, suites
    tests = pathlib.Path(__file__).parent
    buses, emulator = suites.asked(tests / suites.BUSES), suites.asked(tests / suites.EMULATOR)
    one, two = (types.SimpleNamespace(__name__=name) for name in ('test_one', 'test_two'))
    rest = focus.picked([one, two], ['--but=two'])
    # A line that names RENODE and reads as no ask - laid over two lines, say - would send the job no cores.
    unread = [path.name for path in sorted(tests.glob('test_*.py'))
              if re.search(r'^RENODE\b', path.read_text(encoding='utf-8'), re.M) and not suites.asked(path)]
    report.check('the bus suite asks for a limb of three by a word, the emulator suite by its groups, this suite for '
                 "none, every suite's RENODE line read; a suite's rest runs without what --but names",
                 buses == {'renode': 3} and bool(emulator) and set(emulator) <= set(suites.EMULATOR_GROUPS)
                 and suites.asked(__file__) == {} and unread == [] and rest == [one],
                 '%s %s %s, unread %s' % (buses, emulator, rest, unread))


def test_an_ask_of_the_ledger_reads_the_machine_once(report):
    """`focus.tally`: an ask of the ledger reads the machine's processes once (`census.Snapshot`), whatever is
    booked - read a booking, 28 jobs took 467 ms an ask under the ledger's lock -, and a relay asks once a second
    for all its batons that wait and when one of its jobs ends: six jobs one after another on six batons, five of
    them waiting, ask twice a job and once a second at most - a baton each, some six a job."""
    from tools.dev import census, focus
    with tempfile.TemporaryDirectory() as folder:
        for k in range(28):
            focus.booked(os.path.join(folder, '%d-%d' % (os.getpid(), k)), 0.3, os.getpid())
        before = census.Snapshot.count
        running = focus.tally(folder)[2]
        read = census.Snapshot.count - before
    jobs = [focus.Job('one after another %d' % k, [sys.executable, '-c', 'import time; time.sleep(0.5)'], 0.1, 60.0,
                      'one at a time') for k in range(6)]
    # A ledger of its own: asking the machine's from inside a job, this relay waited behind the whole gate's.
    with tempfile.TemporaryDirectory() as folder:
        before, began = census.Snapshot.count, time.monotonic()
        ended = [code for _job, _out, code, _took in focus.relay(jobs, batons=6, ledger=folder)]
        asks, took = census.Snapshot.count - before, time.monotonic() - began
    report.check('28 jobs booked read off one snapshot of the machine; a relay of six batons asks the ledger twice a '
                 'job and once a second at most, not once a baton',
                 read == 1 and running == 28 and ended == [0] * 6 and asks <= 2 * len(jobs) + took + 2,
                 'snapshots an ask %d, %d jobs told; %d asks in %.1f s, exits %s' % (read, running, asks, took, ended))


def test_a_wide_request_keeps_its_turn(report):
    """`focus.queued`: the cores the machine's wide requests wait for - a relay's job of more than one core, a
    container: their tickets, a relay's count of jobs and a dead owner's left out -, those waiting since before a
    given time alone, and without one's own; a container that asks after them takes no room they wait for
    (`ledger.reserved`) and its cores where the width holds both; the view tells how long each has waited."""
    from tools.dev import census, focus, ledger
    now = time.time()
    with tempfile.TemporaryDirectory() as folder:
        wide, box = (os.path.join(folder, '.wait-%d-%s' % (os.getpid(), name)) for name in ('wide', 'linux-3.12'))
        focus.waiting(wide, 4, now - 100.0)
        focus.waiting(box, 2, now - 50.0)
        focus.waiting(os.path.join(folder, '.wait-%d-jobs' % os.getpid()), 30, now - 100.0)
        dead = next(pid for pid in range(2 ** 22 + 1, 2 ** 22 + 1000) if not census.alive(pid))
        with open(os.path.join(folder, '.wait-%d-wide' % dead), 'w', encoding='utf-8') as f:
            json.dump({'relay': dead, 'count': 8, 'since': now - 200.0}, f)
        told = [focus.queued(folder), focus.queued(folder, mine=wide), focus.queued(folder, before=now - 75.0),
                focus.queued(folder, mine=box, before=now - 50.0)]
        with ledger.reserved(2, 0.0, 'linux-3.14', ledger=folder, width=7, wait_s=0, free=100.0) as short:
            passed_by = short.path is not None
        with ledger.reserved(2, 0.0, 'linux-3.14', ledger=folder, width=8, wait_s=0, free=100.0) as fits:
            beside = fits.path is not None
        ages = sorted(float(line.rsplit(', ', 1)[1].split()[0]) for line in ledger.said(folder, width=8)
                      if line.startswith(("waiting: a relay's wide job", 'waiting: container linux-3.12')))
        focus.waiting(box, 2, now - 50.0, 2.5)
        heard = [line for line in ledger.said(folder, width=8, free=3.5) if 'linux-3.12' in line]
        with ledger.reserved(2, 2.5, 'linux-3.14', ledger=folder, width=64, wait_s=0, free=3.5, say=heard.append):
            pass
    report.check('a request the commit holds back says so, in the view and to who waits: 2.5 GB asked, 1.0 free',
                 len(heard) == 2 and all('short of commit (2.5 GB asked, 1.0 free' in line for line in heard), heard)
    report.check("the wide requests' cores told - a relay's count of jobs and a dead owner's out -, one's own and the "
                 'later left out; a container asking after them takes no room they wait for, and its cores where the '
                 'width holds both; the view tells their ages',
                 told == [6, 2, 4, 4] and not passed_by and beside and len(ages) == 2
                 and all(-1 < a - w < time.time() - now + 1 for a, w in zip(ages, (50, 100))),
                 '%s; in a width of 7 %s, of 8 %s; ages %s' % (told, passed_by, beside, ages))


def test_a_generated_file_another_job_lays_is_kept(report):
    """`tools.cores.held._laid`: a file named by its bytes, open in another job's compiler, is kept as it is - Windows
    refuses the move -, nothing left beside it; a move refused where none is there is told."""
    from tools.cores import held
    with tempfile.TemporaryDirectory() as folder:
        path, tmp, none = (os.path.join(folder, n) for n in ('a.c', 'a.c.1', os.path.join('gone', 'b.c')))
        for name in (path, tmp):
            with open(name, 'w', encoding='utf-8') as f:
                f.write('int a;')
        with open(path, encoding='utf-8') as reader:
            held._laid(tmp, path)
            left, said = os.listdir(folder), reader.read()
        try:
            held._laid(path, none)
            told = False
        except OSError:
            told = True
    report.check('read by another, the same bytes stay; a move with nowhere to go raises',
                 left == ['a.c'] and said == 'int a;' and told, (left, said, told))


def test_the_page_file_is_no_room_to_spend(report):
    """`census` counts the commit charge before the page file: 64 GB of RAM and 16 of page file with 20 left hold 4, and none once in
    the page file; a gate's runner, its disk thrown away, counts it all."""
    from tools.dev import census
    gib = int(census.GIB)
    was, gate = census._status, os.environ.pop('GITHUB_ACTIONS', None)
    said = {}
    try:
        for left in (20, 10):
            census._status = lambda left=left: census._Status(phys=64 * gib, commit=80 * gib, commit_free=left * gib)
            said[left] = census.free_commit_gb()
        limit = census.commit_gb()
        os.environ['GITHUB_ACTIONS'] = 'true'
        runner = census.free_commit_gb(), census.commit_gb()
    finally:
        census._status = was
        os.environ.pop('GITHUB_ACTIONS', None)
        if gate is not None:
            os.environ['GITHUB_ACTIONS'] = gate
    report.check('the page file is a cushion: 20 GB left with 16 of it is 4, 10 left is none, the limit the RAM',
                 (said, limit) == ({20: 4.0, 10: 0.0}, 64.0), (said, limit))
    report.check('a gate\'s runner counts it', runner == (10.0, 80.0), runner)


def test_ram_floor_and_aside_parent_watch(report):
    """Physical RAM bounds `bookings.effective_free_gb()` and `background.workers()`, and an aside child exits when the parent dies.
    The child tells its pid once its watch on its parent runs: its start is no part of the wait for its end, each wait
    5 s and 4 by hand, in a relay's job what is left of its limit (`job_limit.bounded`)."""
    import subprocess
    from machine.process import aside
    from tools.dev import background, bookings, census
    from tools.dev.job_limit import bounded
    was_commit, was_ram = census.free_commit_gb, census.free_ram_gb
    try:
        census.free_commit_gb = lambda: 80.0
        census.free_ram_gb = lambda: bookings.ram_floor_gb() + 1.0
        eff = bookings.effective_free_gb()
        cap = background.workers(2.0, asked=64, most=50)
        cap_expected = background.roomy(2.0)
    finally:
        census.free_commit_gb, census.free_ram_gb = was_commit, was_ram
    code = (
        'import os, subprocess, sys, time; '
        'from machine.process import aside; '
        'env = dict(os.environ, %s=str(os.getpid())); '
        'subprocess.Popen([sys.executable, "-c", "import os, time; from machine.process import aside; '
        'aside._watch_parent(); print(os.getpid(), flush=True); time.sleep(30)"], env=env, close_fds=True); '
        'time.sleep(30)' % aside.PARENT_ENV
    )
    parent = subprocess.Popen([sys.executable, '-X', 'utf8', '-c', code],
                              stdout=subprocess.PIPE, text=True, cwd=aside.HOST)
    child_pid, said, wait_s = 0, parent.stdout, 0.0
    assert said is not None
    try:
        child_pid = int(said.readline().strip())
        parent.kill()
        parent.wait(timeout=bounded(5.0))
        wait_s = bounded(4.0)
        deadline = time.monotonic() + wait_s
        while child_pid and aside._pid_alive(child_pid) and time.monotonic() < deadline:
            time.sleep(0.1)
        gone = child_pid > 0 and not aside._pid_alive(child_pid)
    finally:
        if parent.poll() is None:
            parent.kill()
        said.close()
        if child_pid and aside._pid_alive(child_pid):
            os.kill(child_pid, 9)
    report.check('physical RAM caps effective free commit and worker count; aside child exits after parent dies',
                 eff is not None and abs(eff - (bookings.reserve_gb() + 1.0)) < 0.05
                 and 1 <= cap <= cap_expected and gone,
                 'eff=%s reserve+1=%.2f cap=%s roomy=%s child gone %s, waited for %.0f s at the most from its '
                 'parent\'s kill'
                 % (eff, bookings.reserve_gb() + 1.0, cap, cap_expected, gone, wait_s))


def test_a_runner_keeps_no_desk_s_floor(report):
    """A guarded process where 2.8 GB are free, as on GitHub's Mac of 7: ended on a desk, which keeps 6 for its user; on a runner it lives, and
    is ended there past its own bound alone."""
    from tools.dev import background
    code = ('import sys, time\nfrom tools.dev import background\nbackground._free_gb = lambda: 2.8\nbackground._capped = lambda *_a, **_k: True\n'
            'background.guarded(float(sys.argv[1]))\ntime.sleep(5.0 * background.LOOK_S)\nprint("lives")')

    def ended(ci, most_gb):
        """How such a process ends: its exit code and what it said."""
        out = subprocess.run([sys.executable, '-X', 'utf8', '-c', code, str(most_gb)], env={**os.environ, background.RUNNER: ci},
                             capture_output=True, text=True, check=False)
        return out.returncode, out.stdout.strip()
    told = {'desk': ended('', 3.0), 'runner': ended('true', 3.0), 'runner past its own': ended('true', 0.001)}
    report.check('2.8 GB free: a desk ends a guarded process, a runner lets it live but past its own bound',
                 told == {'desk': (3, ''), 'runner': (0, 'lives'), 'runner past its own': (3, '')}, str(told))


def _swollen(gb):
    """What a program that lays `gb` of ones comes to: 'laid', or 'refused' where the system would not give it."""
    import numpy as np
    try:
        return 'laid %d' % np.ones(int(gb * 2 ** 27)).nbytes
    except MemoryError:
        return 'refused'


def test_a_volume_never_takes_the_desk(report):
    """A grid of more voxels than MOST_VOXELS is refused before any memory is asked for it - a box told in mm asked a thousand million
    times its own and took the desk down -, and a process that lays one is refused what is over its cap by the system: alone, with what
    it starts, and as a worker of a pool."""
    from machine.errors import MachineError
    from tools.dev import background
    from tools.render import roomed
    code = ('from tools.dev import background; import numpy as np; held = background.capped(1.0); held = background.capped(50.0) and held\n'
            'try:\n    print(held, np.ones(2 ** 28).nbytes)\nexcept MemoryError:\n    print(held, "refused")')
    try:
        said = 'laid: %s' % (roomed.Grid((0.0, 0.0, 0.0), (300.0, 200.0, 300.0), 0.004).shape,)
    except MachineError as refused:
        said = str(refused)
    report.check('a box told in mm is refused, its voxels told', said.startswith('refused: a grid of 75000 x 50000 x 75000'), said)
    if sys.platform == 'darwin':
        report.skip('a process held to 1 GB is refused 2', 'macOS holds no process to a figure')
        return
    out = subprocess.run([sys.executable, '-X', 'utf8', '-c', code], capture_output=True, text=True, check=False)
    report.check('a process held to 1 GB is refused 2, the first cap its own', out.stdout.split() == ['True', 'refused'], out.stdout + out.stderr[-300:])
    asks = 'import numpy as np\ntry:\n    print("laid", np.ones(2 ** 28).nbytes)\nexcept MemoryError:\n    print("refused")'
    tree = ('import subprocess, sys; from tools.dev import background\n'
            'print(background.held(1.0), background.held(50.0), background.capped(50.0), flush=True)\n'
            'subprocess.run([sys.executable, "-X", "utf8", "-c", %r])' % asks)
    out = subprocess.run([sys.executable, '-X', 'utf8', '-c', tree], capture_output=True, text=True, check=False)
    report.check('what a tool held to 1 GB starts is refused 2 as well, no later word for more heard', out.stdout.split() == ['True', 'True', 'True', 'refused'],
                 out.stdout + out.stderr[-300:])
    with background.pooled(1, 1.0) as pool:
        said = [pool.submit(_swollen, gb).result(timeout=60) for gb in (0.25, 2.0)]
    report.check("a pool's worker held to 1 GB lays a quarter and is refused 2", said == ['laid %d' % 2 ** 28, 'refused'], said)


ROSTER = (test_a_volume_never_takes_the_desk, test_a_runner_keeps_no_desk_s_floor,
          test_a_generated_file_another_job_lays_is_kept, test_the_ledger_counts_a_container_s_cores, test_a_booking_goes_though_another_reads_it,
          test_a_suite_asks_the_relay_for_its_emulator,
          test_an_ask_of_the_ledger_reads_the_machine_once, test_a_wide_request_keeps_its_turn,
          test_ram_floor_and_aside_parent_watch, test_the_page_file_is_no_room_to_spend, test_heavy_tools_take_turns)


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
