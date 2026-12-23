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
    fake_crew.conns, fake_crew.procs = [_FakeConn()], [_FakeProc()]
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
