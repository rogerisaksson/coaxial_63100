"""Unified Renode unloader teardown counts, BUS TEARDOWN capsule, and craft unlink summaries."""
import io
import sys
import threading
import types

from tools.dev.focus import chosen
from tools.dev.job_limit import bounded
from views_kit import Report

#: How long a page's processes are waited for to end once its shell is gone, and its window's sizes to be told, by
#: hand, s - in a relay's job what is left of its limit (`job_limit.bounded`).
GONE_S, SIZES_S = 30.0, 60.0


def test_unloader_renode_teardown_counts_and_messages(report):
    """Unloader reports monotonic aggregate Renode shutdown counts and BUS TEARDOWN across pages."""
    from rich.console import Console
    from terminal import boards, warmup
    from terminal.ui import chrome, stage
    from terminal.views import show_quad
    from terminal.views.quad import flying
    from tools.emu import body as emu_body, protocol_emulator

    # 1. boot_panel displays BUS TEARDOWN on STOPPING labels and preserves closing ']' on long labels.
    con = Console(file=io.StringIO(), force_terminal=True, width=120, height=30, theme=stage.THEME)
    with con.capture() as cap_td:
        con.print(chrome.Crt(chrome.Chrome(warmup.boot_panel('STOPPING 20 RENODE', 0.65, 1.2, 10.0, width=120),
                                           'COAXIAL 63100', lock=True, tags=True, now=10.0)), end='')
    with con.capture() as cap_long:
        con.print(chrome.Crt(chrome.Chrome(warmup.boot_panel('BOARD 4 OF 4: DRIVE OFF, GATES OFF, EXTRA', 0.9, 1.0,
                                                             10.0, width=80),
                                           'COAXIAL 63100', lock=True, tags=True, now=10.0)), end='')
    with con.capture() as cap_init:
        con.print(chrome.Crt(chrome.Chrome(warmup.boot_panel('LINKING ROTORS', 0.5, 1.0, 10.0, width=120),
                                           'COAXIAL 63100', lock=True, tags=True, now=10.0)), end='')
    td_txt, long_txt, init_txt = cap_td.get(), cap_long.get(), cap_init.get()
    panel_ok = ('BUS TEARDOWN' in td_txt and '[STOPPING 20 RENODE]' in td_txt
                and 'BUS INIT' in init_txt and ']' in next((ln for ln in long_txt.splitlines() if '[BOARD' in ln), ''))

    # 2. protocol_emulator flattens multi-limb Body entries in running_count() and release_all().
    class _DummyEmu:
        def __init__(self, idx, stops):
            self.idx, self._stops, self.process = idx, stops, None

        def stop(self):
            self._stops.append(self.idx)

    class _DummyBody(emu_body.Body):
        def __init__(self, count, stops):
            self.limbs = {'L%d' % k: _DummyEmu(k, stops) for k in range(count)}

    stops, events = [], []
    with protocol_emulator.RUNNING_LOCK:
        saved_running = dict(protocol_emulator.RUNNING)
        protocol_emulator.RUNNING.clear()
        protocol_emulator.RUNNING['emulator://?body=humanoid'] = _DummyBody(5, stops)
    try:
        cnt = protocol_emulator.running_count()
        protocol_emulator.release_all(told=lambda s, w: events.append((s, w)))
    finally:
        with protocol_emulator.RUNNING_LOCK:
            protocol_emulator.RUNNING.clear()
            protocol_emulator.RUNNING.update(saved_running)
    proto_ok = (cnt == 5 and len(stops) == 5
                and [w for _s, w in events] == ['%d OF 5 RENODE STOPPED' % k for k in range(1, 6)])

    # 3. EmulatedBody.close aggregates across all limbs into 1..20 OF 20 RENODE STOPPED (no limb race).
    class _Ended(threading.Thread):
        """A limb's thread that has ended: not alive, joined at once."""

        def is_alive(self):
            return False

        def join(self, timeout=None):
            return None

    class _StubRig:
        def __init__(self):
            self.closed = False
            self.board = types.SimpleNamespace(drive=types.SimpleNamespace(off=lambda: None))
            self.gates = types.SimpleNamespace(off=lambda: None)

        def close(self):
            self.closed = True

    def _make_limb(limb_name, n_rigs, n_urls):
        limb = boards.EmulatedLimb.__new__(boards.EmulatedLimb)
        limb.limb = limb_name
        limb.rigs = [_StubRig() for _ in range(n_rigs)]
        limb.held = []
        limb.urls = tuple('emulator://?limb=%s&u=%d' % (limb_name, u) for u in range(n_urls))
        limb.url = limb.urls[0]
        limb._stop, limb._shown = threading.Event(), threading.Event()
        limb._thread = _Ended()
        limb.unlinked = None
        return limb

    body = boards.EmulatedBody.__new__(boards.EmulatedBody)
    body.limbs = [_make_limb(b, 4, 4) for b in ('LA', 'LL', 'RL', 'RA', 'AX')]
    body.rigs = [rig for lmb in body.limbs for rig in lmb.rigs]
    body.boards, body.renodes = len(body.rigs), 20
    body.limb = ', '.join(lmb.limb for lmb in body.limbs)
    body.unlinked = None
    body_events, body_stops = [], []
    all_urls = [u for lmb in body.limbs for u in lmb.urls]
    with protocol_emulator.RUNNING_LOCK:
        saved_running = dict(protocol_emulator.RUNNING)
        for k, u in enumerate(all_urls):
            protocol_emulator.RUNNING[u] = _DummyEmu(k, body_stops)
    try:
        body.close(told=lambda s, w: body_events.append((s, w)))
    finally:
        with protocol_emulator.RUNNING_LOCK:
            protocol_emulator.RUNNING.clear()
            protocol_emulator.RUNNING.update(saved_running)
    shares = [s for s, _w in body_events]
    body_ok = (len(body_events) == 40 and len(body_stops) == 20
               and shares == sorted(shares) and body_events[-1] == (1.0, '20 OF 20 RENODE STOPPED')
               and all('4 OF 4' not in w and 'Renode stopped' not in w for _s, w in body_events)
               and body.closed_note() == '20 Renode boards (LA, LL, RL, RA, AX) closed, 20 Renode stopped')

    # 4. Craft Flight.close + show_quad.unlinked reports clean completion on both EMU and SIM.
    fl_emu = flying.Flight.__new__(flying.Flight)
    fl_emu.mirror, fl_emu.rotors = None, [{'emu': _StubRig(), 'rig': _StubRig()} for _ in range(4)]
    fl_emu.buses = ['emulator://?nodes=1&first=%d' % u for u in range(1, 5)]
    emu_ev = []
    fl_emu.close(told=lambda s, w: emu_ev.append((s, w)))
    note_emu = show_quad.unlinked(emu_ev[-1], 4, True, 4)

    fl_sim = flying.Flight.__new__(flying.Flight)
    fl_sim.mirror, fl_sim.rotors, fl_sim.buses = None, [{'emu': None, 'rig': _StubRig()} for _ in range(4)], []
    sim_ev = []
    fl_sim.close(told=lambda s, w: sim_ev.append((s, w)))
    note_sim = show_quad.unlinked(sim_ev[-1], 4, False, 0)
    craft_ok = (emu_ev[-1] == (1.0, '4 OF 4 RENODE STOPPED')
                and note_emu == '4 drives off, gates off, 4 Renode boards closed, 4 Renode stopped'
                and sim_ev[-1] == (1.0, '4 OF 4 BOARDS CLOSED')
                and note_sim == '4 drives off, gates off, 4 stand-ins closed')

    report.check('unloader reports unified BUS TEARDOWN and exact monotonic Renode counts across all pages',
                 panel_ok and proto_ok and body_ok and craft_ok,
                 (panel_ok, proto_ok, body_ok, craft_ok, note_emu, note_sim))


def test_warm_spares_excluded_and_trimmed(report):
    """Unclaimed warm spares are excluded from `renodes.counted()` and trimmed when opening a page."""
    import os
    from terminal.ui import renodes
    from tools.emu import warm

    class _FakeProc:
        def __init__(self, pid):
            self.pid = pid

        def poll(self):
            return None

    class _FakeSpare:
        def __init__(self, pid, ready):
            self.process = _FakeProc(pid)
            self.up = threading.Event()
            if ready:
                self.up.set()
            self.ok = ready
            self.stopped = False

        def stop(self):
            self.stopped = True

    spares = [_FakeSpare(90001 + i, i in (1, 3)) for i in range(6)]
    with warm._LOCK:
        saved = list(warm.SPARES)
        warm.SPARES[:] = spares
    try:
        pids_all = warm.spare_pids()
        trimmed = warm.trim(2)
        with warm._LOCK:
            kept = list(warm.SPARES)
        pids_kept = warm.spare_pids()
        trimmed_zero = warm.trim(0)
        pids_zero = warm.spare_pids()
    finally:
        with warm._LOCK:
            warm.SPARES[:] = saved

    class _Child:
        def __init__(self, pid, name):
            self.pid, self._name = pid, name

        def name(self):
            return self._name

    class _FakeMe:
        pid = os.getpid()

        def children(self, recursive=True):
            _ = recursive
            return [_Child(80001 + i, 'Renode.exe') for i in range(4)] + [_Child(90001 + i, 'Renode.exe') for i in range(16)]

    was_own, was_spare = renodes._own_pids, renodes._spare_pids
    try:
        renodes._own_pids = lambda: frozenset()
        renodes._spare_pids = lambda: frozenset(90001 + i for i in range(16))
        cnt_quad = renodes._count(_FakeMe())
        renodes._spare_pids = lambda: frozenset(90001 + i for i in range(16))
        cnt_zero = renodes._count(type('_OnlySpares', (), {
            'pid': os.getpid(),
            'children': lambda self, recursive=True: [_Child(90001 + i, 'Renode.exe') for i in range(16)],
        })())
    finally:
        renodes._own_pids, renodes._spare_pids = was_own, was_spare

    report.check('warm.trim keeps ready spares first and renodes._count excludes unclaimed spares',
                 pids_all == frozenset(90001 + i for i in range(6))
                 and trimmed == 4 and len(kept) == 2 and all(s.ok for s in kept)
                 and pids_kept == frozenset((90002, 90004))
                 and trimmed_zero == 2 and not pids_zero
                 and cnt_quad == 4 and cnt_zero == 0,
                 (trimmed, pids_kept, trimmed_zero, cnt_quad, cnt_zero))


def test_spares_are_taken_whole_and_none_left_behind(report):
    """A Renode up ahead of its machine (`tools.emu.warm`): an emulator takes it and lays its machine there, a
    script's models are loaded once, and neither a spare none took nor a run whose host is gone leaves a Renode or
    its work behind."""
    import os
    import tempfile
    import time

    from tools.emu import emu_monitor, models, warm
    from tools.emu.emulator import ELF, Emulator, find_renode

    # 1. A script's models, compiled or read in, are told apart from its rest: a spare holds them already.
    script = emu_monitor.board_script(types.SimpleNamespace(
        port=1, elf=ELF, boot=False, planted=lambda node: [], guarded=lambda: [], paced=lambda: []))
    source = models.source_of(script)
    rest = models.unmodelled(script)
    told_apart = (source is not None and os.path.exists(source) and models.source_of(rest) is None
                  and len(script) - len(rest) == len(models.loading(source))
                  and all(line in script for line in rest))
    report.check('a script without its models is the script less their loading alone', told_apart,
                 (source, len(script), len(rest)))

    # 2. The work of a run gone is swept, a run's that lives and the models kept are not.
    with tempfile.TemporaryDirectory() as work:
        for name in ('renode_29998.config', 'history_29998', 'run_29998.resc', 'renode_29998.log',
                     'renode_29997.log', 'renode_last.log', 'models_0123456789abcdef.cs'):
            with open(os.path.join(work, name), 'w', encoding='utf-8') as f:
                f.write('left')
            os.utime(os.path.join(work, name), (0, 0))
        os.makedirs(os.path.join(work, 'temp_29998'))
        fresh = os.path.join(work, 'renode_29996.config')
        with open(fresh, 'w', encoding='utf-8') as f:
            f.write('being written')
        warm.ONCE['reaped'] = False
        _ended, runs = warm.reaped(work)
        left = sorted(os.listdir(work))
    report.check('a run gone leaves no work, one starting and the models kept stand', runs == 2 and left == [
        'models_0123456789abcdef.cs', 'renode_29996.config', 'renode_last.log'], (runs, left))

    if find_renode() is None or not os.path.exists(ELF):
        return
    import psutil

    def renodes():
        return {p.pid for p in psutil.Process().children(recursive=True) if 'renode' in p.name().lower()}

    # 3. A spare taken is the emulator's own Renode: its machine laid there, answering, ended with the emulator.
    before = renodes()
    warm.start(2)
    ports = [port for spare in warm.SPARES for port in (spare.port, spare.monitor, spare.console)]
    emu = Emulator()
    spare = emu._spare
    try:
        emu.start()
        # The board's time off the emulation's clock port is the monitor's own, read between two of the monitor's.
        clock = type('Monitor', (), {'command': emu.command})()
        before_s, told, after_s = (emu_monitor.virtual_seconds(clock), emu.virtual_seconds(),
                                   emu_monitor.virtual_seconds(clock))
        timed = emu.clock is not None and before_s <= told <= after_s
        taken = (spare is not None and emu.process is spare.process and emu.port == spare.port
                 and emu.process is not None and emu.process.poll() is None and warm.waiting() == 1)
    finally:
        emu.stop()
    stopped = warm.stop()
    # Theirs alone: the suites beside this one lay their own Renodes' work in the same place.
    work = [name for name in os.listdir(emu_monitor.WORK) if any(str(port) in name for port in ports)]
    report.check('an emulator lays its machine on the Renode it took, and that one answers', taken,
                 (spare is not None, warm.waiting()))
    report.check('the emulation tells the board\'s time on a port of its own, as its monitor does', timed,
                 (before_s, told, after_s))
    report.check('the emulator stopped and the spares ended, no Renode and no work is left',
                 stopped == 1 and renodes() == before and not warm.waiting() and not work,
                 (stopped, renodes() - before, work))

    # 4. A spare ended as it comes up - its Renode started, its monitor not yet answering - ends its thread whole.
    late, raised = warm.Spare(), []

    def came():
        try:
            late.warm()
        except BaseException as exc:    # the thread's own end is what is judged
            raised.append(exc)
    thread = threading.Thread(target=came)
    thread.start()
    while late.process is None and thread.is_alive():
        time.sleep(0.01)
    late.stop()
    joined = bounded(emu_monitor.READY_S)
    thread.join(joined)
    report.check('a spare ended as it comes up stops there: nothing raised in its thread, no Renode left',
                 not raised and not thread.is_alive() and late.up.is_set() and not late.ok and renodes() == before,
                 (raised, thread.is_alive(), late.ok, renodes() - before, 'its thread waited %.0f s' % joined))


#: A process that asks for each port of its line once told to, tells those granted and how many asks raised, and
#: lives on till its input closes: its claims hold while the others ask.
_ASKER = ('import json, sys\n'
          'from tools.emu import probes\n'
          'print("up", flush=True)\n'
          'got, raised = [], 0\n'
          'for port in json.loads(sys.stdin.readline()):\n'
          '    try:\n'
          '        got += [port] * probes._claim_port(port)\n'
          '    except OSError:\n'
          '        raised += 1\n'
          'print(json.dumps([got, raised]), flush=True)\n'
          'sys.stdin.read()\n')


def test_a_dead_owners_port_goes_to_one_process(report):
    """`probes.free_port`'s claims: ports whose owner is gone, asked for by many processes at one instant, go to
    one process each and no ask raises; a live process's claim is not swept by another's."""
    import collections
    import json
    import os
    import subprocess

    from tools.dev import census, focus
    from tools.emu import probes, warm

    askers, asked, taken = 16, 256, 0
    dead = next(pid for pid in range(2 ** 22 + 1, 2 ** 22 + 1000) if not census.alive(pid))
    os.makedirs(focus.LEDGER, exist_ok=True)
    ports = [port for port in range(probes.PORTS[1] - 1, probes.PORTS[0], -1)
             if not os.path.exists(os.path.join(focus.LEDGER, '.port-%d' % port))][:asked]
    for port in ports:
        with open(os.path.join(focus.LEDGER, '.port-%d' % port), 'w', encoding='ascii') as f:
            f.write('%d\n' % dead)
    procs = [subprocess.Popen([sys.executable, '-X', 'utf8', '-c', _ASKER], stdin=subprocess.PIPE,
                              stdout=subprocess.PIPE, text=True) for _ in range(askers)]
    pipes = [(proc.stdin or io.StringIO(), proc.stdout or io.StringIO()) for proc in procs]
    try:
        up = [heard.readline().strip() for _told, heard in pipes]
        for told, _heard in pipes:
            told.write(json.dumps(ports) + '\n')
            told.flush()
        grants, raised = collections.Counter(), 0
        for _told, heard in pipes:
            got, bad = json.loads(heard.readline() or '[[], 1]')
            grants.update(got)
            raised += bad
        # A live asker's claim stays its own where this process sweeps the port; its own it gives back.
        theirs = next(iter(grants), None)
        if theirs is not None:
            probes.unclaimed(theirs)
        kept = theirs is not None and census.alive(probes.claimant(theirs) or dead)
        mine, taken = probes.free_port(), probes.free_port()
        probes.unclaimed(mine)
        back = probes.claimant(mine) is None
        # A claim of this process's that names another since - a tree claiming under no lock wrote over it - is
        # told lost, and no Renode is started on its port.
        with open(os.path.join(focus.LEDGER, probes.CLAIM % taken), 'w', encoding='ascii') as f:
            f.write('%d\n' % procs[0].pid)
        told_lost, refused = probes.lost([mine, taken]), ''
        try:
            warm.spawned(taken, None, os.devnull)[0].kill()
        except RuntimeError as exc:
            refused = str(exc)
    finally:
        for proc, (told, heard) in zip(procs, pipes):
            proc.kill()
            proc.wait()
            told.close()
            heard.close()
        for port in (*ports, taken):
            probes.unclaimed(port)
    left = [port for port in ports if probes.claimant(port) in (dead, *(proc.pid for proc in procs))]
    report.check('%d dead ports asked by %d processes at once: each granted to one at most, no ask raised, none '
                 'left to the dead' % (asked, askers),
                 up == ['up'] * askers and grants and max(grants.values()) == 1 and raised == 0 and not left,
                 'granted %d, to more than one %d, raised %d, left %d'
                 % (len(grants), sum(n > 1 for n in grants.values()), raised, len(left)))
    report.check("a live process's claim is left where another sweeps the port, one's own given back", kept and back,
                 (kept, back))
    report.check("a claim another process has written over is told lost, and no Renode started on its port",
                 told_lost == [taken] and (probes.find_renode() is None or 'another process' in refused),
                 (told_lost, refused[:80]))


#: A page whose console no longer answers, as `machine.process.tether` meets it: a child held, the shell watched,
#: the child's number told, then a wait for good - the console call that never returned. One line: cmd ends
#: a command at its line's end.
_STUCK = ('import subprocess, sys, time; '
          'from machine.process import tether; '
          'child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(120)"]); '
          'tether.hold(child); '
          'tether.watch(); '
          'print(child.pid, flush=True); '
          'time.sleep(120)')
#: In a console of its own: the window as os and as `terminal.ui.window` ask it, and the page's console against
#: rich's own, each as a line.
_SIZES = ('import os, sys\n'
          'from rich.console import Console\n'
          'from terminal.ui import window\n'
          'said = [tuple(os.get_terminal_size()), tuple(window.size())] + [\n'
          '    (tuple(window.Staged(**kw).size), tuple(Console(**kw).size)) for kw in ({}, {"width": 70}, {"height": 9})]\n'
          'open(sys.argv[1], "w").write(repr(said))\n')


def test_a_page_whose_terminal_is_gone_ends(report):
    """`machine.process.tether`: a page whose shell is gone ends, and the processes it started with it, though its
    console never answers - VS Code's stopped reading a page's output, and its flight and four Renodes ran on after
    the terminal was closed. And the page's window asked as rich asks it, with the interpreter let go
    (`terminal.ui.window`): the same columns and rows in a console of its own. Windows' alone: elsewhere the
    terminal's SIGHUP ends the page's process group."""
    import os
    import subprocess
    import tempfile
    import time

    import psutil
    if os.name != 'nt':
        report.skip('a page whose terminal is gone ends', 'the terminal\'s SIGHUP ends the process group here')
        return
    # /s and quotes round the line: cmd /c strips its first and last quote, an interpreter's path with a space cut
    asked = 'cmd /s /c "%s"' % subprocess.list2cmdline([sys.executable, '-X', 'utf8', '-c', _STUCK])
    with subprocess.Popen(asked, stdout=subprocess.PIPE, text=True,
                          env=dict(os.environ, PYTHONPATH=os.pathsep.join(sys.path))) as shell:
        child = int((shell.stdout or io.StringIO()).readline() or 0)
        page = [p for p in psutil.Process(shell.pid).children() if 'python' in p.name().lower()]
        shell.kill()
    waited = bounded(GONE_S)
    until = time.monotonic() + waited
    while time.monotonic() < until and (psutil.pid_exists(child) or any(p.is_running() for p in page)):
        time.sleep(0.1)
    report.check('the shell gone, the page ended and the process it held with it', child and page and not
                 psutil.pid_exists(child) and not any(p.is_running() for p in page),
                 (child, [p.pid for p in page],
                  '%.1f s left of the %.0f s waited' % (until - time.monotonic(), waited)))
    with tempfile.TemporaryDirectory() as folder:
        said = os.path.join(folder, 'said.txt')
        shown = subprocess.STARTUPINFO(dwFlags=subprocess.STARTF_USESHOWWINDOW, wShowWindow=0)
        told = bounded(SIZES_S)
        try:
            subprocess.run([sys.executable, '-X', 'utf8', '-c', _SIZES, said],
                           creationflags=subprocess.CREATE_NEW_CONSOLE, startupinfo=shown,
                           env=dict(os.environ, PYTHONPATH=os.pathsep.join(sys.path)), timeout=told)
        except subprocess.TimeoutExpired:
            report.check("the window as os asks it, and the page's console's as rich's own", False,
                         'no sizes told in the %.0f s waited' % told)
            return
        with open(said, encoding='utf-8') as f:
            sizes = eval(f.read())    # the child's own repr of tuples of ints
    report.check("the window as os asks it, and the page's console's as rich's own",
                 sizes[0] == sizes[1] and all(a == b for a, b in sizes[2:]), sizes)


ROSTER = (test_unloader_renode_teardown_counts_and_messages, test_warm_spares_excluded_and_trimmed,
          test_spares_are_taken_whole_and_none_left_behind,
          test_a_dead_owners_port_goes_to_one_process, test_a_page_whose_terminal_is_gone_ends)


def main(argv=None):
    """Run every unloader test or those selected on the command line."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
