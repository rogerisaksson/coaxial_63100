"""Faults under FuSa's supervisors for `test_fusta`: frames stopped, a round lost, the world gone.

Each ends in its safe state within its watchdog's time - every drive and its gates off - and says why in words; the
world gone or failed too."""
import threading
import time
import types

#: The watchdog the faults run under, s: short, so a suite's wait is a fraction of a second; and how long a fault
#: is given to reach its safe state, in watchdogs: one to trip, one more for a loaded desk's wake.
_WD_S, _WAIT_WD = 0.3, 2.0
#: How long a dial that nobody answers is given, s: a refusal comes at once where the system tells of it.
DIAL_S = 1.0
#: The share of a lease past which this host held a start's frames back, and the starts made at the most.
STARVED, TRIES = 0.95, 5
#: How often a suite looks at what a fault has done, s, and the boards on the faulted bus.
_LOOK_S, _N = 0.01, 3


def _log():
    """A count of the calls the fake boards were made."""
    return {'writes': 0, 'offs': 0, 'ctrl_offs': 0, 'gates': 0, 'leases': 0, 'arms': 0, 'lock': threading.Lock()}


def _rig(log, cut=False, broken=False):
    """A fake board whose writes count into `log`, or raise as a cut line does (`cut`); its offs count, its drive's
    raising a fault not the link's where `broken`, and so do its arming's calls - the gates' lease and on, the
    drivers' and the drive's configuring, its hold."""
    def call(name, raises=False, fault: Exception = OSError('the line is cut')):
        def done(*_a, **_k):
            if raises:
                raise fault
            if name is not None:
                with log['lock']:
                    log[name] += 1
        return done
    drive = types.SimpleNamespace(write=call('writes', cut), off=call('offs', broken, RuntimeError('the off broke')),
                                  configure=call(None), hold=call(None))
    ctrl = types.SimpleNamespace(rows=call('writes', cut), off=call('ctrl_offs'))
    board = types.SimpleNamespace(drive=drive, ctrl=ctrl, gate_drivers=types.SimpleNamespace(configure=call(None)))
    return types.SimpleNamespace(board=board, simulated=False,
                                 gates=types.SimpleNamespace(off=call('gates'), lease=call('leases'), on=call('arms')))


def _awaited(log, key, count):
    """Seconds until `log[key]` reached `count`, or None past `_WAIT_WD` watchdogs."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < _WD_S * _WAIT_WD:
        if log[key] >= count:
            return time.monotonic() - t0
        time.sleep(_LOOK_S)
    return None


def _limb(rigs):
    """A live `EmulatedLimb` on fake boards, none of Renode's processes started, its FuSa watchdog `_WD_S`."""
    from machine.process import fusa_bridge
    from machine.process.forward import Forward
    from terminal.boards import WAITING, EmulatedLimb

    limb = EmulatedLimb.__new__(EmulatedLimb)
    limb._stands = Forward(WAITING)
    limb.limb, limb.rigs = 'LA', list(rigs)
    limb.held = [(rig, 'left_knee') for rig in rigs]
    limb.fusa = fusa_bridge.for_joints(['left_knee'] * len(rigs), watchdog_s=_WD_S)
    limb.write_lost, limb.shutdown, limb._now = 0, None, {}
    limb._bus_lock = threading.Lock()
    limb._shown, limb._stop = threading.Event(), threading.Event()
    limb._thread = threading.Thread(target=limb._run, daemon=True)
    limb._thread.start()
    return limb


def test_a_limb_left_without_frames_turns_its_drives_off(report):
    """The robot's limb on Renode framed once, then left: within its FuSa watchdog's time every drive and its gates
    are off, and the limb says why - a pump stalled or a page gone held the boards on their last angle for ever."""
    log = _log()
    limb = _limb([_rig(log) for _ in range(_N)])
    try:
        time.sleep(_WD_S * _WAIT_WD)
        waited_ok = log['offs'] == 0 and log['arms'] == 0 and limb.shutdown is None
        limb.sync({'angles': {'left_knee': 10.0}})
        took = _awaited(log, 'gates', _N)
    finally:
        limb._stop.set()
        limb._shown.set()
        limb._thread.join(_WD_S * _WAIT_WD)
    said = limb.shutdown or ''
    report.check('a limb framed once then left turns every drive off within its watchdog, and says why',
                 waited_ok and took is not None and log['offs'] == _N and log['writes'] == _N
                 and log['arms'] == _N and log['leases'] == _N and 'FuSa STO' in said and 'silent' in said,
                 'boot gap held, none armed %s, off after %s s of %.1f, %d arms, %d leases, %d offs and %d writes '
                 'of %d each in %d passes, %r' % (waited_ok, took and round(took, 3), _WD_S, log['arms'], log['leases'],
                                                  log['offs'], log['writes'], _N, limb.fusa.rtu_frames, said))


def _stood(n):
    """`n` stand-in boards on the bus's pilot, their stage's lease twinned (`SimulatedGateDrivers`), none armed."""
    from coaxial import Coaxial63100
    from coaxial.node import stood
    from machine.rig.modes import SIMULATED

    rigs = [Coaxial63100(execution_mode=SIMULATED, power_afe=True).open() for _ in range(n)]
    stood(rigs)
    return rigs


def _stages(rigs):
    """[(MOE, lapsed)] of each board's stage as it reads now."""
    return [(st['pwm_enabled'], bool(st.get('lapsed'))) for st in (rig.board.gate_drivers.state() for rig in rigs)]


def _renewed(rigs):
    """Each of `rigs`' leases watched: the wall's times it was stated (`gates.lease`) or renewed by a write
    (`drive.write`), a list a board."""
    seen = []
    for rig in rigs:
        stamps: list = []
        for owner, name in ((rig.gates, 'lease'), (rig.board.drive, 'write')):
            def timed(*args, _call=getattr(owner, name), _stamps=stamps, **kwargs):
                _stamps.append(time.perf_counter())
                return _call(*args, **kwargs)
            setattr(owner, name, timed)
        seen.append(stamps)
    return seen


def _started_slowly():
    """One start of a limb on stand-in boards: (their stages before the first frame, framed, and left; what the limb
    said; its arms refused; the longest a lease went unrenewed while framed, s)."""
    rigs = _stood(_N)
    renewed = _renewed(rigs)
    limb = _limb(rigs)
    try:
        time.sleep(3 * _WD_S)
        before = _stages(rigs)
        until = time.perf_counter() + 3 * _WD_S
        while time.perf_counter() < until:
            limb.sync({'angles': {'left_knee': 10.0}})
            time.sleep(_WD_S / 3)
        framed, read = _stages(rigs), time.perf_counter()
        gap = max((b - a for stamps in renewed for a, b in zip(stamps, stamps[1:] + [read])), default=0.0)
        # its words come before its offs: each board's read till all are off, the watchdog's time over
        until, left = time.perf_counter() + _WD_S * _WAIT_WD, _stages(rigs)
        while (limb.shutdown is None or any(moe for moe, _lapsed in left)) and time.perf_counter() < until:
            time.sleep(_LOOK_S)
            left = _stages(rigs)
    finally:
        limb._stop.set()
        limb._shown.set()
        limb._thread.join(_WD_S * _WAIT_WD)
        for rig in rigs:
            rig.close()
    return before, framed, left, limb.shutdown or '', limb.arm_refused, gap


def test_a_limb_started_slowly_lapses_no_lease(report):
    """The robot's limb on stand-in boards whose stage keeps a lease of its FuSa watchdog: three leases without a frame
    - a page or a world starting slowly - arm none and lapse none; the first frame arms every board, the frames after
    keep each stage, and their stopping turns every drive off within the watchdog. Armed at the end of the limb's
    opening and leased there, every stage lapsed before its first write. A start whose frames this host itself held
    back past a lease - its longest unrenewed gap measured, STARVED of the lease or more - shows nothing of the limb
    and is made again, TRIES at the most: on a starved runner the frames' 0.1 s came 0.8 s apart, and the board
    dropped its stage as it must."""
    starts = []
    for _ in range(TRIES):
        starts.append(_started_slowly())
        if starts[-1][-1] < STARVED * _WD_S:
            break
    before, framed, left, said, refused, gap = starts[-1]
    report.check('a limb started three leases slowly arms on its first frame, lapses none, and drops at its watchdog',
                 gap < STARVED * _WD_S and before == [(False, False)] * _N and framed == [(True, False)] * _N
                 and refused == 0 and all(not moe for moe, _lapsed in left) and 'silent' in said,
                 'before the first frame %s; framed %s, %d refused; left %s, %r; the longest a lease went unrenewed '
                 '%.3f s of %.1f, start %d of %d at the most (the gaps of all: %s)'
                 % (before, framed, refused, left, said, gap, _WD_S, len(starts), TRIES,
                    ', '.join('%.3f' % start[-1] for start in starts)))


def test_a_flight_left_without_asks_turns_its_rotors_off(report):
    """A flight's emulated rotors asked once, then left: within the FuSa watchdog's time every board's loop, drive
    and gates are off, and the mirror says why - a stalled flight kept the rotors on their last speed for ever."""
    from terminal.views.quad import drives
    from terminal.views.quad.emulated import Mirrored

    log = _log()
    mirror = Mirrored([_rig(log) for _ in range(_N)], watchdog_s=_WD_S)
    try:
        time.sleep(_WD_S * _WAIT_WD)
        waited_ok = log['offs'] == 0 and mirror.shutdown is None
        mirror.asked([{'emu': rig, 'ask': 300.0, 'run': drives.DRIVEN} for rig in mirror.rigs])
        took = _awaited(log, 'gates', _N)
    finally:
        mirror.close()
    said = mirror.shutdown or ''
    report.check('a flight asked once then left turns every rotor off within its watchdog, and says why',
                 waited_ok and took is not None and log['offs'] == _N and log['ctrl_offs'] == _N
                 and 'FuSa STO' in said and 'silent' in said,
                 'before the first ask held %s, off after %s s of %.1f, %d drives and %d loops off of %d each in %d '
                 'passes, %r' % (waited_ok, took and round(took, 3), _WD_S, log['offs'], log['ctrl_offs'], _N,
                                 mirror.fusa.rtu_frames, said))


def test_a_flight_whose_round_is_lost_turns_its_rotors_off(report):
    """A flight's emulated boards on a cut line: a whole round's writes lost turns every board's loop, drive and gates
    off, and the mirror says how many - the thread ended and left every rotor armed on its last speed."""
    from terminal.views.quad import drives
    from terminal.views.quad.emulated import Mirrored

    log = _log()
    mirror = Mirrored([_rig(log, cut=True) for _ in range(_N)], watchdog_s=_WD_S)
    try:
        mirror.asked([{'emu': rig, 'ask': 300.0, 'run': drives.DRIVEN} for rig in mirror.rigs])
        took = _awaited(log, 'gates', _N)
    finally:
        mirror.close()
    said = mirror.shutdown or ''
    report.check('a flight whose round of writes is lost turns every rotor off, and says why',
                 took is not None and mirror.lost == _N and log['offs'] == _N and log['ctrl_offs'] == _N
                 and ('%d writes lost' % _N) in said,
                 'lost %d, %d drives and %d loops off of %d each, off after %s s, %r'
                 % (mirror.lost, log['offs'], log['ctrl_offs'], _N, took and round(took, 3), said))


def test_a_pass_that_raises_turns_the_drives_off(report):
    """A limb's frame and a flight's ask its pass cannot read - a frame with no angles, an ask that is no number -:
    the thread's edge turns every drive and its gates off and says what raised, where the thread died on it and left
    the boards armed on their last angle or speed."""
    from terminal.views.quad import drives
    from terminal.views.quad.emulated import Mirrored

    log_limb, log_mirror = _log(), _log()
    limb = _limb([_rig(log_limb) for _ in range(_N)])
    mirror = Mirrored([_rig(log_mirror) for _ in range(_N)], watchdog_s=_WD_S)
    try:
        limb.sync({'estop': False})
        mirror.asked([{'emu': rig, 'ask': 'fast', 'run': drives.DRIVEN} for rig in mirror.rigs])
        took = (_awaited(log_limb, 'gates', _N), _awaited(log_mirror, 'gates', _N))
    finally:
        limb._stop.set()
        limb._shown.set()
        limb._thread.join(_WD_S * _WAIT_WD)
        mirror.close()
    said = (limb.shutdown or '', mirror.shutdown or '')
    report.check('a pass that raises turns every drive off and says what raised, the limb\'s and the mirror\'s',
                 None not in took and log_limb['offs'] == _N and log_mirror['ctrl_offs'] == _N
                 and 'KeyError' in said[0] and 'ValueError' in said[1],
                 'off after %s s, gates %d and %d of %d, %r' % (took, log_limb['gates'], log_mirror['gates'], _N, said))


def test_an_off_that_raises_leaves_no_gate_on(report):
    """The first board's drive raising a fault not the link's from its off: every board's drive, loop and gates off
    still, the limb's and the mirror's - one raise skipped every off after it, the other boards' gates left on."""
    from terminal.views.quad import drives
    from terminal.views.quad.emulated import Mirrored

    log_limb, log_mirror = _log(), _log()
    limb = _limb([_rig(log_limb, broken=k == 0) for k in range(_N)])
    mirror = Mirrored([_rig(log_mirror, broken=k == 0) for k in range(_N)], watchdog_s=_WD_S)
    try:
        limb.sync({'angles': {'left_knee': 10.0}})
        mirror.asked([{'emu': rig, 'ask': 300.0, 'run': drives.DRIVEN} for rig in mirror.rigs])
        took = (_awaited(log_limb, 'gates', _N), _awaited(log_mirror, 'gates', _N))
    finally:
        limb._stop.set()
        limb._shown.set()
        limb._thread.join(_WD_S * _WAIT_WD)
        mirror.close()
    report.check('an off that raises leaves no gate on: every board\'s gates off, and every other drive',
                 None not in took and log_limb['gates'] == _N and log_mirror['gates'] == _N
                 and log_limb['offs'] == _N - 1 and log_mirror['offs'] == _N - 1 and log_mirror['ctrl_offs'] == _N,
                 'off after %s s: gates %d and %d of %d, drives %d and %d of %d, %r'
                 % (took, log_limb['gates'], log_mirror['gates'], _N, log_limb['offs'], log_mirror['offs'], _N - 1,
                    (limb.shutdown, mirror.shutdown)))


def test_a_chain_gone_quiet_shows_no_sto_on(report):
    """The STO chip off a board whose reads are refused from some moment: the chip says nothing once they are,
    where the last read's STO ON stood for a board gone quiet (`terminal.ui.sto.watch`)."""
    from coaxial.errors import NoReplyError
    from terminal.ui import sto

    quiet = threading.Event()

    def state():
        if quiet.is_set():
            raise NoReplyError('the board said nothing')
        return {'nfault': True, 'afe_on': False, 'vgate_mv': None}
    rig = types.SimpleNamespace(session=object(), _on_close=[],
                                board=types.SimpleNamespace(gate_drivers=types.SimpleNamespace(state=state)))
    halt = sto.watch(rig)
    try:
        time.sleep(sto.EVERY_S * 1.5)
        lit = sto.chip()
        quiet.set()
        time.sleep(sto.EVERY_S * 2.5)
        left = sto.chip()
    finally:
        halt()
    report.check('a chain whose reads are refused shows no STO ON past the next read',
                 lit is not None and 'STO ON' in lit.plain and left is None,
                 'read %r; refused %r' % (lit and lit.plain, left and left.plain))


class _Ending:
    """A world that streams safe frames until told to end (`alive` False) or to fail (`latest` raises)."""

    def __init__(self, _spec):
        self.end, self.fail, self.n = threading.Event(), threading.Event(), 0

    def send(self, **_cmd):
        pass

    def latest(self, into=None):
        if self.fail.is_set():
            raise RuntimeError('the world process broke its pipe')
        self.n += 1
        st = {'t': 0.01 * self.n, 'angles': {'left_knee': 5.0}}
        if into is not None:
            into.append(st)
        return st

    def heard(self):
        return []

    def shown(self, _t):
        pass

    def alive(self):
        return not self.end.is_set()

    def close(self):
        self.end.set()


def _stood_down(how):
    """(the emu's disarms, the server's fault, the shutdown a client was sent) after the world is made to `how`."""
    from machine.process import fusta_net

    disarms = [0]
    emu = types.SimpleNamespace(rigs=[object()], asked=1, renodes=1, limb='LA', failed=[],
                                origin=types.SimpleNamespace(port='emulator://'), sync=lambda _st: None,
                                disarm=lambda: disarms.__setitem__(0, disarms[0] + 1), close=lambda: None)
    srv = fusta_net.FuStaServer('127.0.0.1', 0, world_factory=_Ending, emu=emu)
    cli = fusta_net.FuStaClient('127.0.0.1:%d' % srv.address[1], spawn_local=False)
    told = None
    try:
        until = time.monotonic() + _WD_S * _WAIT_WD * 10
        while cli.link_stats()['udp_rx'] + cli.link_stats()['tcp_rx'] < 3 and time.monotonic() < until:
            time.sleep(_LOOK_S)
        getattr(srv.world, how).set()
        until = time.monotonic() + _WD_S * _WAIT_WD * 10
        while told is None and time.monotonic() < until:
            said: list = []
            cli.latest(into=said)
            told = next((st['shutdown'] for st in said if isinstance(st, dict) and st.get('shutdown')), None)
            time.sleep(_LOOK_S)
        sto = bool((cli.fusa or {}).get('sto'))
    finally:
        cli.close()
        srv.close()
    return disarms[0], srv.fault, told, sto


class _Quieting(_Ending):
    """A world that streams safe frames until told to go quiet (`quiet`): alive, saying nothing - as one paced by a
    terminal that is gone."""

    def __init__(self, spec):
        super().__init__(spec)
        self.quiet = threading.Event()

    def latest(self, into=None):
        return None if self.quiet.is_set() else super().latest(into)


def test_a_terminal_gone_with_its_world_quiet_stands_the_buses_down(report):
    """The terminal gone and the world it paces quiet with it: the pump's FuSa link watchdog runs on all the same and
    disarms the server's buses once within its time - stepped on the world's states alone, it never ran, and only the
    emulated limbs' own watchdogs stood the boards down."""
    from machine.process import fusta_net

    disarms = [0]
    emu = types.SimpleNamespace(rigs=[object()], asked=1, renodes=1, limb='LA', failed=[],
                                origin=types.SimpleNamespace(port='emulator://'), sync=lambda _st: None,
                                disarm=lambda: disarms.__setitem__(0, disarms[0] + 1), close=lambda: None)
    srv = fusta_net.FuStaServer('127.0.0.1', 0, world_factory=_Quieting, emu=emu)
    cli = fusta_net.FuStaClient('127.0.0.1:%d' % srv.address[1], spawn_local=False)
    watchdog_s, took = float(srv.fusa.sup.raw.watchdog_s), None
    try:
        until = time.perf_counter() + watchdog_s * _WAIT_WD * 5
        while cli.link_stats()['udp_rx'] + cli.link_stats()['tcp_rx'] < 3 and time.perf_counter() < until:
            time.sleep(_LOOK_S)
        streamed = disarms[0] == 0
        srv.world.quiet.set()
        cli.close()
        gone = time.perf_counter()
        while disarms[0] == 0 and time.perf_counter() - gone < watchdog_s * _WAIT_WD * 2:
            time.sleep(_LOOK_S)
        took = time.perf_counter() - gone if disarms[0] else None
        time.sleep(watchdog_s / 2)
    finally:
        srv.close()
    report.check('a terminal gone with its world quiet disarms the buses once within the link watchdog',
                 streamed and disarms[0] == 1 and took is not None and took < watchdog_s * _WAIT_WD,
                 'armed while streaming %s; %d disarms, after %s s of a %.1f s watchdog'
                 % (streamed, disarms[0], took and round(took, 2), watchdog_s))


def test_a_world_gone_or_failed_stands_the_buses_down(report):
    """The FuSta world ended, or its pass raising: the pump disarms the server's buses once, puts its FuSa
    supervisor in STO, and sends the terminal the last state with why - the pump ended or died with a traceback,
    the buses armed on their last frame and nobody told."""
    for how, cause in (('end', 'ended'), ('fail', 'RuntimeError')):
        disarms, fault, told, sto = _stood_down(how)
        report.check('a world that %ss disarms the buses once, STO on, and tells the terminal why' % how,
                     disarms == 1 and sto and fault is not None and cause in fault and told == fault,
                     'disarms %d, STO %s, %r told %r' % (disarms, sto, fault, told))


def test_a_late_chunk_costs_no_frame(report):
    """Two frames of two chunks each, their datagrams in every order and each told twice: the newer is handed out whole in
    every one, once, and nothing older after it. A chunk of the older frame come amid the newer's took its place before,
    and both were lost."""
    import itertools

    from machine.process.fusta_wire import Reassembler
    chunks = {'a0': (5, 0, 2, b'a'), 'a1': (5, 1, 2, b'A'), 'b0': (6, 0, 2, b'b'), 'b1': (6, 1, 2, b'B')}
    wrong = []
    for order in itertools.permutations(chunks):
        for again in (False, True):
            wire, out = Reassembler(), []
            for name in order:
                out += [wire.push(*chunks[name]) for _ in range(1 + again)]
            got = [frame for frame in out if frame is not None]
            if got not in ([b'bB'], [b'aA', b'bB']):
                wrong.append((' '.join(order), again, got))
    report.check("two frames' chunks in any order, each once or twice: the newer handed out whole, once, none older after",
                 not wrong, wrong[:4])


def test_a_client_whose_own_server_is_deaf_closes_it(report):
    """A client that starts a server of its own and cannot reach it closes that server and says so: the dial stood
    outside what the opening undoes, and the server ran on with nobody to close it."""
    import socket

    from machine.process import fusta_client
    from machine.rig import links
    with socket.socket() as deaf:                  # closed again: nobody listens there
        deaf.bind((links.LOOPBACK, 0))
        port = deaf.getsockname()[1]
    made = []

    class Server:
        """A server whose address nobody answers on."""

        def __init__(self, **_spec):
            self.address, self.closed = (links.LOOPBACK, port), False
            made.append(self)

        def close(self):
            self.closed = True

    refused = None
    try:
        fusta_client.FuStaClient('%s:%d' % (links.LOOPBACK, port), timeout=DIAL_S, server_cls=Server).close()
    except OSError as exc:
        refused = exc
    report.check('a client that cannot reach the server it began is refused, and the server closed',
                 refused is not None and [server.closed for server in made] == [True],
                 (refused, [server.closed for server in made]))


TESTS = (test_a_late_chunk_costs_no_frame, test_a_client_whose_own_server_is_deaf_closes_it,
         test_a_limb_left_without_frames_turns_its_drives_off, test_a_limb_started_slowly_lapses_no_lease,
         test_a_flight_left_without_asks_turns_its_rotors_off, test_a_flight_whose_round_is_lost_turns_its_rotors_off,
         test_a_pass_that_raises_turns_the_drives_off, test_an_off_that_raises_leaves_no_gate_on,
         test_a_terminal_gone_with_its_world_quiet_stands_the_buses_down,
         test_a_world_gone_or_failed_stands_the_buses_down, test_a_chain_gone_quiet_shows_no_sto_on)
