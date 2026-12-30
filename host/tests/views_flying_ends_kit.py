"""A drawing's worker that ends, and what the flight's parts close and bound (test_views_flying)."""


def test_a_drawing_whose_worker_ends_is_told_at_once(report):
    """`Ahead`: a drawing waited for while its worker runs, and a worker that ended without a word told at
    once with its exit code - a dead one was waited out for a fixed bound and said as silence."""
    from terminal.ui.ahead import Ahead
    ahead = Ahead('os', '_exit')
    try:
        ahead.drawn(7)
        said = 'drawn'
    except RuntimeError as e:
        said = str(e)
    finally:
        ahead.close()
    report.check('the worker ended on its drawing: said so with its exit code', 'ended, exit 7' in said, said)
    from terminal.ui import ahead as ahead_mod
    closed = []
    dead = type('D', (), {'alive': lambda self: False, 'close': lambda self: closed.append(1)})()
    key = ('builtins', 'dict')
    ahead_mod.KEPT[key] = dead
    ok_keep = False
    try:
        ahead_mod.keep(*key)
        got_w = ahead_mod.take(*key)
        try:
            ok_keep = closed == [1] and got_w.alive()
        finally:
            got_w.close()
    finally:
        old = ahead_mod.KEPT.pop(key, None)
        if old is not None and old is not dead:
            old.close()
    report.check('ahead.keep closes a dead worker before replacing', ok_keep, closed)
    from rich.color import Color
    from terminal.ui import marquee
    was_styles = dict(marquee.STYLES)
    try:
        marquee.STYLES.clear()
        for k in range(marquee.SGR_KEPT + 100):
            marquee.style_of(Color.from_rgb(k & 255, (k >> 8) & 255, (k >> 16) & 255), None)
        capped = len(marquee.STYLES) <= marquee.SGR_KEPT
    finally:
        marquee.STYLES.clear()
        marquee.STYLES.update(was_styles)
    report.check('marquee.style_of bounds _STYLES at SGR_KEPT across distinct RGB colours',
                 capped, len(marquee.STYLES))
    from coaxial.graphics import crew as crew_mod
    ev = []

    class _FakeProc:
        def join(self, timeout=None):
            ev.append('join')

        def is_alive(self):
            return True

        def terminate(self):
            ev.append('term')

        def close(self):
            ev.append('close')

    class _FakeConn:
        def send(self, _x):
            pass

        def close(self):
            ev.append('conn')

    fake_crew = crew_mod.Crew.__new__(crew_mod.Crew)
    fake_crew.hands = [(_FakeConn(), _FakeProc())]
    fake_crew.close()
    report.check('Crew.close joins and closes terminated workers and closes pipes',
                 ev == ['join', 'term', 'join', 'close', 'conn'], ev)
    from machine.process import apart as apart_mod
    q_extra = apart_mod.CONTEXT.Queue()
    ap_failed = False
    try:
        apart_mod.Apart(lambda *_a: None, kept=(q_extra,))
    except Exception:
        ap_failed = True
    q_closed = False
    try:
        q_extra.put_nowait(1)
    except ValueError:
        q_closed = True
    ah_failed = False
    try:
        ahead_mod.Ahead('builtins', lambda *_a: None)
    except Exception:
        ah_failed = True
    report.check('Apart and Ahead close IPC queues when child spawn fails',
                 ap_failed and q_closed and ah_failed, (ap_failed, q_closed, ah_failed))


def test_a_landed_crafts_rotors_stand_before_it_goes_on(report):
    """A flight's last row waits for its rotors: let go once its seconds are up, they run down, each pass slower and never round the other way, and
    the next flight's ground is laid when they stand. Put there at their idle, they stopped between two pictures and their sound was cut."""
    from coaxial import Coaxial63100
    from machine.aircraft import aerobatics, flightpack
    from machine.rig.modes import SIMULATED
    from terminal.views.quad import drives, flight as view
    ways = {}
    for word in ('', 'held'):                 # a landing of its seconds alone, and one that waits to be held as well
        route = aerobatics.routine((('idle', aerobatics.DOWN, 2.0, 0.0, 'fit'), ('land', aerobatics.DOWN, 1.5, 0.0, word)))
        ways[word] = []
        for now, still, holds in ((0.0, True, ('fit',)), (2.0, True, ('fit',)), (3.0, False, ('held',)), (3.6, False, ()), (4.0, False, ('held',)),
                                  (9.0, False, ()), (9.1, True, ())):
            aerobatics.fly(route, now, holds, still=still)
            ways[word].append((route['row'], 'down' in aerobatics.waited(route)))
    flown = [(0, False), (1, False), (1, False), (1, True), (1, True), (1, True), (0, False)]
    report.check("a flight's last row is left once its rotors stand, let go once its own words hold", ways == {
        '': flown, 'held': flown[:3] + [(1, False)] + flown[4:]}, ways)
    rig, speeds = Coaxial63100(execution_mode=SIMULATED).open(), []
    try:
        rotor, drive = view.arm(rig), rig.board.drive
        rig.board.ctrl.off()
        drive.write(iq_ref=8.0)
        for _ in range(40):
            drives.turned(rotor, view.STEP_S)
        while rotor['run'] != drives.REST and len(speeds) < 500:
            speeds.append(rotor['w'])
            drives.rested(rotor, flightpack.open_volts(1.0), view.STEP_S)
    finally:
        rig.board.drive.off()
        rig.gates.off()
        rig.close()
    down = [a - b for a, b in zip(speeds, speeds[1:])]
    report.check('let go it runs down to a stand and never round the other way', speeds[0] > 50.0 and min(down) > 0.0 and min(speeds) > 0.0 and len(speeds) < 250,
                 '%.0f rad/s, still after %.1f s' % (speeds[0], len(speeds) * view.STEP_S))
