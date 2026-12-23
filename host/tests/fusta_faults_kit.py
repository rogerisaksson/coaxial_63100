"""Faults under FuSa's supervisors for `test_fusta`: frames stopped, a round lost, the world gone.

Each ends in its safe state within its watchdog's time - every drive and its gates off - and says why in words; the
world gone or failed too."""
import threading
import time
import types

#: The watchdog the faults run under, s: short, so a suite's wait is a fraction of a second; and how long a fault
#: is given to reach its safe state, in watchdogs: one to trip, one more for a loaded desk's wake.
_WD_S, _WAIT_WD = 0.3, 2.0
#: How often a suite looks at what a fault has done, s, and the boards on the faulted bus.
_LOOK_S, _N = 0.01, 3


def _log():
    """A count of the calls the fake boards were made."""
    return {'writes': 0, 'offs': 0, 'ctrl_offs': 0, 'gates': 0, 'leases': 0, 'lock': threading.Lock()}


def _rig(log, cut=False):
    """A fake board whose writes count into `log`, or raise as a cut line does (`cut`); its offs always count."""
    def call(name, raises=False):
        def done(*_a, **_k):
            if raises:
                raise OSError('the line is cut')
            with log['lock']:
                log[name] += 1
        return done
    drive = types.SimpleNamespace(write=call('writes', cut), off=call('offs'))
    ctrl = types.SimpleNamespace(rows=call('writes', cut), off=call('ctrl_offs'))
    return types.SimpleNamespace(board=types.SimpleNamespace(drive=drive, ctrl=ctrl),
                                 gates=types.SimpleNamespace(off=call('gates'), lease=call('leases')))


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
    from terminal.boards import EmulatedLimb

    limb = EmulatedLimb.__new__(EmulatedLimb)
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
        waited_ok = log['offs'] == 0 and limb.shutdown is None
        limb.sync({'angles': {'left_knee': 10.0}})
        took = _awaited(log, 'gates', _N)
    finally:
        limb._stop.set()
        limb._shown.set()
        limb._thread.join(_WD_S * _WAIT_WD)
    said = limb.shutdown or ''
    report.check('a limb framed once then left turns every drive off within its watchdog, and says why',
                 waited_ok and took is not None and log['offs'] == _N and log['writes'] == _N
                 and 'FuSa STO' in said and 'silent' in said,
                 'boot gap held %s, off after %s s of %.1f, %d offs and %d writes of %d each in %d passes, %r'
                 % (waited_ok, took and round(took, 3), _WD_S, log['offs'], log['writes'], _N, limb.fusa.rtu_frames,
                    said))


def test_a_flight_left_without_asks_turns_its_rotors_off(report):
    """A flight's emulated rotors asked once, then left: within the FuSa watchdog's time every board's loop, drive
    and gates are off, and the mirror says why - a stalled flight kept the rotors on their last speed for ever."""
    from terminal.views.quad.emulated import Mirrored

    log = _log()
    mirror = Mirrored([_rig(log) for _ in range(_N)], watchdog_s=_WD_S)
    try:
        time.sleep(_WD_S * _WAIT_WD)
        waited_ok = log['offs'] == 0 and mirror.shutdown is None
        mirror.asked([{'emu': rig, 'ask': 300.0, 'cut': False} for rig in mirror.rigs])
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
    from terminal.views.quad.emulated import Mirrored

    log = _log()
    mirror = Mirrored([_rig(log, cut=True) for _ in range(_N)], watchdog_s=_WD_S)
    try:
        mirror.asked([{'emu': rig, 'ask': 300.0, 'cut': False} for rig in mirror.rigs])
        took = _awaited(log, 'gates', _N)
    finally:
        mirror.close()
    said = mirror.shutdown or ''
    report.check('a flight whose round of writes is lost turns every rotor off, and says why',
                 took is not None and mirror.lost == _N and log['offs'] == _N and log['ctrl_offs'] == _N
                 and ('%d writes lost' % _N) in said,
                 'lost %d, %d drives and %d loops off of %d each, off after %s s, %r'
                 % (mirror.lost, log['offs'], log['ctrl_offs'], _N, took and round(took, 3), said))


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


def test_a_world_gone_or_failed_stands_the_buses_down(report):
    """The FuSta world ended, or its pass raising: the pump disarms the server's buses once, puts its FuSa
    supervisor in STO, and sends the terminal the last state with why - the pump ended or died with a traceback,
    the buses armed on their last frame and nobody told."""
    for how, cause in (('end', 'ended'), ('fail', 'RuntimeError')):
        disarms, fault, told, sto = _stood_down(how)
        report.check('a world that %ss disarms the buses once, STO on, and tells the terminal why' % how,
                     disarms == 1 and sto and fault is not None and cause in fault and told == fault,
                     'disarms %d, STO %s, %r told %r' % (disarms, sto, fault, told))


TESTS = (test_a_limb_left_without_frames_turns_its_drives_off, test_a_flight_left_without_asks_turns_its_rotors_off,
         test_a_flight_whose_round_is_lost_turns_its_rotors_off, test_a_world_gone_or_failed_stands_the_buses_down)
