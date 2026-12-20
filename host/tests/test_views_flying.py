"""The crafts' flight run apart (`terminal.views.quad.flying`) and played back on their page."""
import sys

from tools.dev.focus import chosen
from sleepers_kit import EVEN_S, LEFT_S, beat_of, slept
from views_kit import Report
from machine import sown


def test_the_flight_apart_keeps_to_what_is_shown(report):
    """The page's flight in its own process (`flying.Flying`): its first state at its start, none
    past LEAD_S of what the page has shown while it shows nothing, a state a STEP_S as the page
    shows it in real time and none ahead of the wall; A begins it again, a new epoch."""
    import time
    from machine.process import apart as world_apart
    from machine.aircraft import quad
    from terminal.views.quad import flight as view
    from terminal.views.quad import flying
    lead = world_apart.LEAD_S
    apart = flying.Flying(quad, view, 4)
    try:
        said = apart.first()
        time.sleep(0.5)
        said += apart.said()
        held = max(s['t'] for s in said)
        report.check('shown nothing, it waits LEAD_S past its start',
                     said[0]['t'] == 0.0 and held <= lead + view.STEP_S + 1e-9,
                     '%d states to %.2f s' % (len(said), held))
        began, ahead, spans, times = time.monotonic(), 0.0, set(), [said[-1]['t']]
        while time.monotonic() - began < 1.5:
            apart.shown(held + time.monotonic() - began)
            time.sleep(0.05)
            for s in apart.said():
                spans.add(round(s['t'] - times[-1], 9))
                times.append(s['t'])
                ahead = max(ahead, s['t'] - (held + time.monotonic() - began))
        ran = times[-1] - held
        report.check('shown in real time, a state a STEP_S, none LEAD_S past it nor ahead of the wall',
                     spans == {view.STEP_S} and ahead <= lead + view.STEP_S
                     and 1.2 <= ran <= 1.5 + lead + view.STEP_S,
                     '%.2f s flown on 1.5 s of the wall, %.3f s at most past the shown, steps %s'
                     % (ran, ahead, sorted(spans)))
        apart.send(reset=True)
        epochs = set()
        until = time.monotonic() + 3.0
        while time.monotonic() < until and 1 not in epochs:
            apart.shown(held + time.monotonic() - began)
            time.sleep(0.05)
            epochs |= {s['epoch'] for s in apart.said()}
        report.check('A begins it again: a new epoch said', 1 in epochs, str(sorted(epochs)))
    finally:
        apart.close(wait=3.0)


def test_the_page_plays_it_back_never_ahead(report):
    """The page's playback of the flight (`blended.blend`, no catch-up): its time on at the wall's
    while a frame comes in STEADY_S, a stall played as STEADY_S, never past the newest state; between
    two states the turn a rotation and a rotor's angle on at its speed."""
    import math
    import numpy as np
    from machine.process.apart import LEAD_S
    from terminal.views.playback import STEADY_S, Playback
    from terminal.views.quad import blended

    def state(t, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        turn = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
        zero = np.zeros(3)
        return {'t': t, 'epoch': 0, 'frame': {'h': t, 'v': 1.0, 'a': 0.0, 'at': zero + t, 'vel': zero,
                                               'spin': zero, 'acc': zero, 'turn': turn},
                'rotors': [{'w': 100.0, 'angle': (100.0 * t) % math.tau}]}
    playback, made = Playback.steady(blended.blend), [0]

    def flown(upto):
        """The states the flight says up to `upto`: LEAD_S past what is shown, as it is held."""
        while 0.02 * made[0] <= upto + 1e-9:
            playback.push([state(0.02 * made[0], 0.5 * made[0])])
            made[0] += 1
    flown(LEAD_S)
    shown, wall, past = [], 0.0, 0.0
    for gap in [0.05] * 6 + [0.6] + [0.05] * 4:
        wall += gap
        shown.append(playback.at(wall))
        past = max(past, shown[-1]['t'] - 0.02 * (made[0] - 1))
        flown(shown[-1]['t'] + LEAD_S)
    steps = [b['t'] - a['t'] for a, b in zip(shown, shown[1:])]
    report.check('on at the wall\'s, a stall played as STEADY_S, never past the newest',
                 all(abs(d - 0.05) < 1e-9 for d in steps[:5] + steps[6:])
                 and abs(steps[5] - STEADY_S) < 1e-9 and past <= 0.0,
                 ' '.join('%.3f' % d for d in steps))
    one = shown[3]
    turn = one['frame']['turn']
    report.check('between two states the turn a rotation, a rotor on at its speed',
                 np.allclose(turn @ turn.T, np.eye(3)) and abs(np.linalg.det(turn) - 1.0) < 1e-9
                 and abs((one['rotors'][0]['angle'] - 100.0 * one['t'] + math.pi) % math.tau - math.pi) < 1e-6,
                 't %.3f, angle %.4f' % (one['t'], one['rotors'][0]['angle']))


def test_the_frames_leave_on_their_beat(report):
    """`screen.run_view`'s beat: a frame's draw 20 to 45 ms at random, yet each frame's bytes
    leave at the instant it drew (`beat.drawn_at`) and the frames leave on an even beat - a
    page playing a flight back shows it as it is seen -, as near as this host wakes a bare sleeper
    on that beat just before and after (`slept`) and the draw's own sleeps as the view runs - each
    one's lateness laid on its frame's slot, no process added beside it -: a host's load its own, not
    the view's. Bare sleepers before and after alone read 1.1 and 0.7 ms on a busy desk's relay as a
    frame left 38.8 ms from its instant, a stall between them."""
    import io
    import random
    import time
    import rich.console
    from rich.text import Text
    from terminal.ui import beat as beats, refresh, screen
    writes, drawn, dice = [], [], random.Random(3)
    before = slept(random.Random(5), 40, 0.05)

    class Sink(io.StringIO):
        def write(self, s):
            writes.append((time.perf_counter(), len(s)))
            return len(s)

        def isatty(self):
            return True

    def draw():
        drawn.append(beats.drawn_at())
        asked = sown.uniform(dice, 0.02, 0.045)
        began = time.perf_counter()
        time.sleep(asked)
        ended = time.perf_counter()
        late.append(ended - began - asked)
        spans.append((began, ended))
        return Text('%.6f' % drawn[-1])
    late, spans = [], []
    screen.run_view(rich.console.Console(file=Sink(), force_terminal=True, width=80, height=10,
                                         color_system='truecolor'), False, 0.05, 40, draw)
    after = slept(random.Random(7), 40, 0.05)
    sent = [t for t, n in writes if n > 200][:len(drawn)]
    worst, apart, even = beat_of(list(zip(sent, drawn)))
    beside = [(0.05 * k + lag, 0.05 * k) for k, lag in enumerate(late)]
    bare = [beat_of(each) for each in (before, beside, after)]
    host_worst, host_even = max(b[0] for b in bare), max(b[2] for b in bare)
    beat = beats.Beat(0.05)
    beat.wrote(1.0)
    cold_wait = beat.wait(1.0)
    beat.took(0.035)
    beat.took(0.025)
    warm_lead = beat.lead()
    warm_wait = beat.wait(1.0)
    beat_spike = beats.Beat(0.05)
    beat_spike.took(10.0)
    beat_ok = (cold_wait == 0.0 and warm_lead >= 0.035 + beats.LEAD_MARGIN_S - 1e-9
               and abs(warm_wait - max(0.0, refresh.laid(max(0.05, warm_lead)) - warm_lead
                                       - 2.0 * beats.LEAD_MARGIN_S)) < 1e-9
               and beat_spike.lead() <= beats.LEAD_MAX_S + 1e-9)
    name = 'each frame leaves at the instant it drew, on an even beat, and cold spikes cap Beat.lead'
    said = ('left %.1f ms from its instant at most, %.1f ms apart, gap to gap %.1f ms at p90; a bare sleeper here %.1f '
            'and %.1f, before, beside and after' % (1e3 * worst, 1e3 * apart, 1e3 * even, 1e3 * host_worst,
                                                    1e3 * host_even))
    if sent and len(spans) >= len(sent) > 5:     # where the latest frame's time went: its slot, its draw, its write
        k = max(range(5, len(sent)), key=lambda i: abs(sent[i] - drawn[i]))
        said += ('; the latest laid %.1f ms ahead of its draw, drawn in %.1f, written %.1f after'
                 % (1e3 * (drawn[k] - spans[k][0]), 1e3 * (spans[k][1] - spans[k][0]), 1e3 * (sent[k] - spans[k][1])))
    if len(sent) == len(drawn) and beat_ok and (host_worst >= LEFT_S or host_even >= EVEN_S):
        report.skip(name, 'the host holds a bare sleeper past what the view may add, %.0f and %.0f ms: %s'
                    % (1e3 * LEFT_S, 1e3 * EVEN_S, said))
        return
    report.check(name, len(sent) == len(drawn) and worst <= LEFT_S + host_worst and even <= EVEN_S + host_even
                 and beat_ok, said)


def _spilling(commands, states, shown):
    """A world that says states bigger than its pipe, one after another, and never stops."""
    import time
    while True:
        states.put(b'.' * (1 << 22))
        time.sleep(0.01)


def test_a_world_ended_mid_state_is_left_unread(report):
    """`apart.Apart.close` on a world that never stops, each state bigger than its pipe: ended at
    its wait with a state half written, it is not read after - read, a POSIX pipe's half message
    waits for its rest for ever (the robot's page hung so in close on CI's runner)."""
    import threading
    import time
    from machine.process import apart as world_apart
    apart = world_apart.Apart(_spilling)
    time.sleep(0.5)
    began = time.monotonic()
    closing = threading.Thread(target=apart.close, kwargs={'wait': 0.5}, daemon=True)
    closing.start()
    closing.join(5.0)
    took = time.monotonic() - began
    report.check('closed within its wait and ended, its pipe not read after',
                 not closing.is_alive() and not apart.alive(), '%.2f s' % took)


def test_the_drawing_is_a_frame_ahead(report):
    """`ahead.Ahead`: a render in a process of its own, each frame given what the frame before
    asked - the first its own."""
    from terminal.ui.ahead import Ahead
    ahead = Ahead('builtins', 'dict')
    try:
        got = [ahead.drawn(k=k) for k in range(4)]
    finally:
        ahead.close()
    report.check('each frame the drawing the frame before asked, the first its own',
                 got == [{'k': 0}, {'k': 0}, {'k': 1}, {'k': 2}], str(got))


def test_a_live_drawing_is_never_waited_for(report):
    """`Ahead.waits` False, a live page's: the newest drawing done, never waited for - none before the
    first -, the next asked only once the one asked is drawn; `behind` the calls since it was asked."""
    import time
    from terminal.ui.ahead import Ahead
    ahead = Ahead('builtins', 'dict', waits=False)
    try:
        card, got, began = ahead.name, [], time.monotonic()
        while (not got or got[-1] is None) and time.monotonic() - began < 30.0:
            got.append(ahead.drawn(k=len(got)))
        behind = ahead.behind
        after = ahead.drawn(k=len(got))
    finally:
        ahead.close()
    report.check('none before the first, then the first asked, as many calls behind as were made since',
                 got[0] is None and got[-1] == {'k': 0} and behind == len(got) - 1
                 and after in ({'k': 0}, {'k': len(got) - 1}),
                 '%d calls, behind %d, then %r (%s)' % (len(got), behind, after, card))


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



def test_a_wing_flapping_past_a_frame_is_not_smeared(report):
    """The ornithopter's motion blur draws its carapace alone while its wings flap past BLADES_RAD_S
    (`ornithopter._posed`, `render_craft`): the indices the blur is handed are the carapace's, every one, and none
    a wing's - a wingbeat moves 28-80 degrees of its stroke between two frames, as a rotor that fast is drawn as
    its ring -; wings standing, every index as before. On a card, the blur's history holds those alone, and its
    samples, what the mesh's surge is read off, lie in the carapace: a wingbeat surges none."""
    import numpy as np
    from coaxial.graphics import card, craft_view, gpu, gpu_motion, ornithopter as og
    pose = {'at': (0.0, 1.2, 0.0), 'turn': np.eye(3), 'vel': (0.0, 0.0, 0.0), 'controls': (0.45, 0.0, 0.0, 0.0)}
    flap = og._posed(pose, [(0.3, 150.0, 30.0, 30.0, 30.0)] * 2, False)
    still = og._posed(pose, [(0.3, 5.0, 30.0, 30.0, 30.0)] * 2, False)
    idx, frame = np.asarray(flap[4]).ravel(), len(og.orni_mesh('frame', 'shell').corners)
    cut = list(flap)[5] if len(flap) > 5 else None
    report.check("flapping, the blur handed the carapace's indices alone; standing, every index",
                 len(flap) == 6 and len(still) == 5 and idx[:cut].max() < frame and idx[cut:].min() >= frame,
                 (len(flap), len(still), cut, idx.size))
    found = card.adapter()
    if found is None:
        report.skip("the blur's history the carapace's alone", 'no card here')
        return
    lit = gpu.LitRaster(found=found)
    gpu_motion.reset_motion()
    for k in range(3):
        rotors = [(150.0 * k / 30.0, 150.0, 30.0, 30.0, 30.0)] * 2
        craft_view.render_craft(pose, rotors, 120, 36, 30.0, 18.0, og.REACH, sight=og.SIGHT, base_reach=og.REACH, centre=None, colour=True, lit=lit, world=True,
                                gate=None, thrusts=None, line_=False, inset=None, see='shell', lens=1.0, posed_fn=og._posed, discs_fn=og.stroke_arcs,
                                arrows_fn=lambda *_a: [], clock=k / 30.0)
    held = lit._mesh_hist[-1][4] if lit._mesh_hist else None
    shell = np.asarray(og._posed(pose, rotors, False)[0], np.float32).reshape(-1, 3)[:frame]
    smp = lit._mesh_hist[-1][10] if lit._mesh_hist else np.full((1, 3), np.inf, np.float32)
    inside = bool(((smp >= shell.min(0)) & (smp <= shell.max(0))).all())
    report.check("the blur's history the carapace's indices alone, its samples in the carapace",
                 held == cut and inside, (held, cut, inside))


def test_a_craft_s_flight_is_kept_as_its_page_lays_it(report):
    """Each craft's page names the craft and flight modules its view flies (FLIGHT: what the front page's hover keeps
    ready for it, `terminal.ui.worlds`), and a flight's arguments carry Renode's port on the EMU tier alone
    (`flying.flight_spec`): none simulated, none on the native tier."""
    import importlib
    import types
    from terminal import loader
    from terminal.views.quad import flying
    views = {'quad': 'show_quad', 'helicopter': 'show_helicopter', 'ornithopter': 'show_ornithopter',
             'aerobat': 'show_aerobat'}
    apart = []
    for name, view in views.items():
        flight = getattr(loader.by_name(name)[0], 'FLIGHT', None)
        held = {getattr(v, '__name__', None) for v in vars(importlib.import_module('terminal.views.' + view)).values()}
        if not flight or not set(flight) <= held:
            apart.append((name, flight))
    ports = [flying.flight_spec('c', 'f', 4, types.SimpleNamespace(port=port, simulated=simulated))[3]
             for port, simulated in (('emulator://kept', False), ('emulator://kept', True), ('native://', False))]
    report.check("each craft's page names what its view flies; Renode's port on the EMU tier alone",
                 not apart and ports == ['emulator://kept', None, None], (apart, ports))


def test_a_flight_still_linking_is_waited_for(report):
    """`Flying.first` waits while the flight says its linking's steps and calls a silence of `wait_s` a stall: a
    total cap of 120 s cut Renode's loaded starts still under way (20.8 s from its start to its board on the bus
    under two busy processes a core, more beside a relay's jobs)."""
    import time
    from terminal.views.quad import flying

    class Linking(flying.Flying):
        """A flight saying a step each 0.05 s for `steps`, then its first state - or nothing more, `silent`."""
        def __init__(self, steps, silent=False):    # no process: what `first` reads, laid in place
            self.begun, self.steps, self.silent = time.monotonic(), steps, silent

        def said(self, told=None):
            k = int((time.monotonic() - self.begun) / 0.05)
            if k < self.steps:
                if told is not None:
                    told(k / self.steps, 'STEP %d' % k)
                return []
            return [] if self.silent else [{'t': 0.0}]

        def alive(self):
            return True
    got = Linking(10).first(wait_s=0.2)
    try:
        Linking(2, silent=True).first(wait_s=0.2)
        stalled = None
    except RuntimeError as e:
        stalled = str(e)
    report.check('a flight linking 0.5 s past a 0.2 s bound is waited for; one silent 0.2 s is a stall',
                 got == [{'t': 0.0}] and stalled is not None and 'silent' in stalled, (got, stalled))


def test_boards_armed_side_by_side_wait_for_those_armed(report):
    """`armed.armed` holds its boards at a barrier for the boards it arms, a pair of a board and a drive each, and a
    flight refuses a board count its craft's drives are not: two boards on the helicopter's one drive armed one and
    held it at the barrier for the other, silent, for good."""
    import threading
    import machine.aircraft.helicopter as helicopter
    import terminal.views.helicopter.flight as flown
    from terminal.views.quad import armed, flying

    class Rig:
        """A board on its bus, piloted once its bus's boards are armed."""
        def __init__(self, port):
            self.port = port

        def pilot(self, _volts):
            return None

    class Stub:
        """A flight's arming that waits at both barriers, as Renode's boards do."""
        @staticmethod
        def arm(rig, rotor_m=None, go=lambda: None, stood=lambda: None):
            stood()
            go()
            return {'rig': rig}
    got = []
    worker = threading.Thread(target=lambda: got.append(armed.armed(Stub, [Rig(1), Rig(1), Rig(2)], ['m', 'm'], True,
                                                                     lambda _k, _n: None)), daemon=True)
    worker.start()
    worker.join(10.0)
    try:
        flying.Flight(helicopter, flown, 2)
        refused = ''
    except ValueError as e:
        refused = str(e)
    report.check('three boards on two drives arm two, none held; two on the helicopter refused by name',
                 not worker.is_alive() and got and len(got[0][0]) == 2 and 'MAIN' in refused, (got, refused))


ROSTER = (test_the_flight_apart_keeps_to_what_is_shown, test_the_page_plays_it_back_never_ahead,
          test_the_frames_leave_on_their_beat, test_a_world_ended_mid_state_is_left_unread,
          test_the_drawing_is_a_frame_ahead, test_a_live_drawing_is_never_waited_for,
          test_a_drawing_whose_worker_ends_is_told_at_once, test_a_wing_flapping_past_a_frame_is_not_smeared,
          test_a_craft_s_flight_is_kept_as_its_page_lays_it, test_a_flight_still_linking_is_waited_for,
          test_boards_armed_side_by_side_wait_for_those_armed)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped'
          % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
