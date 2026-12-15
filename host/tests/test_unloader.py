"""Unified Renode unloader teardown counts, BUS TEARDOWN capsule, and craft unlink summaries."""
import io
import sys
import threading
import types

from tools.dev.focus import chosen
from views_kit import Report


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
    with protocol_emulator._RUNNING_LOCK:
        saved_running = dict(protocol_emulator._RUNNING)
        protocol_emulator._RUNNING.clear()
        protocol_emulator._RUNNING['emulator://?body=humanoid'] = _DummyBody(5, stops)
    try:
        cnt = protocol_emulator.running_count()
        protocol_emulator.release_all(told=lambda s, w: events.append((s, w)))
    finally:
        with protocol_emulator._RUNNING_LOCK:
            protocol_emulator._RUNNING.clear()
            protocol_emulator._RUNNING.update(saved_running)
    proto_ok = (cnt == 5 and len(stops) == 5
                and [w for _s, w in events] == ['%d OF 5 RENODE STOPPED' % k for k in range(1, 6)])

    # 3. EmulatedBody.close aggregates across all limbs into 1..20 OF 20 RENODE STOPPED (no limb race).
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
        limb._thread = types.SimpleNamespace(is_alive=lambda: False, join=lambda timeout=None: None)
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
    with protocol_emulator._RUNNING_LOCK:
        saved_running = dict(protocol_emulator._RUNNING)
        for k, u in enumerate(all_urls):
            protocol_emulator._RUNNING[u] = _DummyEmu(k, body_stops)
    try:
        body.close(told=lambda s, w: body_events.append((s, w)))
    finally:
        with protocol_emulator._RUNNING_LOCK:
            protocol_emulator._RUNNING.clear()
            protocol_emulator._RUNNING.update(saved_running)
    shares = [s for s, _w in body_events]
    body_ok = (len(body_events) == 40 and len(body_stops) == 20
               and shares == sorted(shares) and body_events[-1] == (1.0, '20 OF 20 RENODE STOPPED')
               and all('4 OF 4' not in w and 'Renode stopped' not in w for _s, w in body_events)
               and body.closed_note() == '20 Renode boards (LA, LL, RL, RA, AX) closed, 20 Renode stopped')

    # 4. Craft Flight.close + show_quad._unlinked reports clean completion on both EMU and SIM.
    fl_emu = flying.Flight.__new__(flying.Flight)
    fl_emu.mirror, fl_emu.rotors = None, [{'emu': _StubRig(), 'rig': _StubRig()} for _ in range(4)]
    fl_emu.buses = ['emulator://?nodes=1&first=%d' % u for u in range(1, 5)]
    emu_ev = []
    fl_emu.close(told=lambda s, w: emu_ev.append((s, w)))
    note_emu = show_quad._unlinked(emu_ev[-1], 4, True, 4)

    fl_sim = flying.Flight.__new__(flying.Flight)
    fl_sim.mirror, fl_sim.rotors, fl_sim.buses = None, [{'emu': None, 'rig': _StubRig()} for _ in range(4)], []
    sim_ev = []
    fl_sim.close(told=lambda s, w: sim_ev.append((s, w)))
    note_sim = show_quad._unlinked(sim_ev[-1], 4, False, 0)
    craft_ok = (emu_ev[-1] == (1.0, '4 OF 4 RENODE STOPPED')
                and note_emu == '4 drives off, gates off, 4 Renode boards closed, 4 Renode stopped'
                and sim_ev[-1] == (1.0, '4 OF 4 BOARDS CLOSED')
                and note_sim == '4 drives off, gates off, 4 stand-ins closed')

    report.check('unloader reports unified BUS TEARDOWN and exact monotonic Renode counts across all pages',
                 panel_ok and proto_ok and body_ok and craft_ok,
                 (panel_ok, proto_ok, body_ok, craft_ok, note_emu, note_sim))


ROSTER = (test_unloader_renode_teardown_counts_and_messages,)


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
