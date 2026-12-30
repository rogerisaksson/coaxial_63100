"""Unified Renode unloader teardown counts, BUS TEARDOWN capsule, and craft unlink summaries."""
import io
import sys
import threading
import types

from tools.dev.focus import chosen
from tools.dev.job_limit import bounded
from unloader_gone_kit import TESTS as GONE
from views_kit import Report


def test_unloader_renode_teardown_counts_and_messages(report):
    """Unloader reports monotonic aggregate Renode shutdown counts and BUS TEARDOWN across pages."""
    from rich.console import Console
    from machine.process.forward import Forward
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
        limb.limb, limb._stands = limb_name, Forward(boards.WAITING)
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
    spare = emu._renode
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


ROSTER = (test_unloader_renode_teardown_counts_and_messages, test_warm_spares_excluded_and_trimmed,
          test_spares_are_taken_whole_and_none_left_behind,
          *GONE)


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
