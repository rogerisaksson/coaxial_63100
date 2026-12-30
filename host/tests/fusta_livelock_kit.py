"""Closed-loop anti-livelock, non-blocking EMU, and structural FuSa loop guards for `test_fusta`."""
import ast
import os
import queue
import threading
import time
import types

from tools.dev.job_limit import bounded

#: Thresholds for paced FuSta loop progress and slow rig I/O (s).
_WARMUP_S = 1.00
_WD_S = 0.85
_BOOT_SLEEP_S = 0.95
_DISARM_SLEEP_S = 0.40
_RIG_IO_S = 0.035
#: The closed loop's span and its keys' release, s of the world's told time since the loop's first state: the wall's
#: 0.95 s and 0.35 to 0.45 s of it at the world's pace - a page shows 0.1 s of it a frame at the most
#: (`playback.STEADY_S`), so a frame falls in the release. How long the span and the bus thread's end are waited for
#: by hand, s - in a relay's job what is left of its limit (`job_limit.bounded`). The rigs' writes are waited for
#: till they are made or their limb stands down by its own watchdog: 2 s of the test's own ended the wait before a
#: Mac's four slow boards were written, one run in ten.
_LOOP_S, _RELEASE_S, _LOOP_WAIT_S = 0.95, (0.35, 0.45), 30.0
_JOIN_S = 2.0


class _PacedWorld:
    """Kinematic world stepped by `apart._Pace` with real `shown + LEAD_S` backpressure."""

    def __init__(self, _spec):
        self._alive = True
        self._lock = threading.Lock()
        self._cmds: queue.Queue = queue.Queue()
        self._states: queue.Queue = queue.Queue(maxsize=8)
        self._shown = types.SimpleNamespace(value=0.0)
        self.t = 0.0
        self.z = 0.0
        self.vx = 0.0
        self.epoch = 0
        self.passes = 0
        self.mj = (1000.0, 1.0, 2.0, 0.0)
        self.twist_log: list[tuple[int, tuple]] = []
        self._thr = threading.Thread(target=self._loop, daemon=True)
        self._thr.start()

    def _loop(self):
        from machine.process import apart
        pace = apart._Pace(self, self._states, self._shown, lead_s=apart.LEAD_S,
                           realtime=True, say_s=0.017, slice_s=apart.SLICE_S)
        while self._alive:
            while not self._cmds.empty():
                cmd = self._cmds.get_nowait()
                if 'twist' in cmd:
                    tw = tuple(cmd['twist'])
                    self.vx = float(tw[0])
                    with self._lock:
                        self.twist_log.append((self.passes, tw))
            began = time.perf_counter()
            pace.run(pace.due(began), began, self.epoch)
            time.sleep(0.004)

    def step(self):
        dt = 0.005
        self.t += dt
        self.z += self.vx * dt
        self.passes += 1
        return 0.0

    def said(self, ratio, headroom=1.0):
        return {'t': self.t, 'epoch': self.epoch, 'stage': 'walk' if self.vx > 0.1 else 'stand',
                'angles': {'j0': 0.0}, 'where': (0.0, 0.9, self.z), 'turn': (1.0, 0.0, 0.0, 0.0),
                'heading': 0.0, 'velocity': (0.0, self.vx), 'speed': self.vx,
                'ratio': 1.0 if ratio is None else ratio, 'headroom': headroom}

    def send(self, **cmd):
        self._cmds.put(cmd)

    def latest(self, into=None):
        last = None
        while True:
            try:
                last = self._states.get_nowait()
                if into is not None:
                    into.append(last)
            except queue.Empty:
                return last

    def heard(self):
        return []

    def shown(self, t):
        self._shown.value = float(t)

    def alive(self):
        return self._alive

    def close(self):
        self._alive = False
        if self._thr.is_alive():
            self._thr.join(timeout=1.0)


def test_fusta_paced_closed_loop_never_pins_at_lead(report):
    """Paced `FuStaServer` + `FuStaClient` + `Playback.steady()` advances freely past `LEAD_S` after slow boot."""
    from machine.process import apart, fusa_bridge, fusta_net
    from terminal.views import humanoid_keys, playback, show_humanoid, viewpoint

    disarms = [0]

    def _slow_disarm():
        disarms[0] += 1
        time.sleep(_DISARM_SLEEP_S)

    def _slow_factory(port, told=None, sim_running=False):
        time.sleep(_BOOT_SLEEP_S)
        return types.SimpleNamespace(
            rigs=[object()], asked=1, renodes=1, limb='LA', failed=[],
            origin=types.SimpleNamespace(port=str(port)),
            sync=lambda _st: None, disarm=_slow_disarm, close=lambda: None)

    bridge = fusa_bridge.FuSaBridge(1, watchdog_s=_WD_S, slew_max=[1000.0])
    srv = fusta_net.FuStaServer('127.0.0.1', 0, world_factory=_PacedWorld, fusa_bridge=bridge,
                                emu_port='emulator://', emu_factory=_slow_factory)
    cli = fusta_net.FuStaClient('127.0.0.1:%d' % srv.address[1], spawn_local=False)
    ui = {'body': cli, 'recording': None, 'playback': playback.Playback.steady(),
          'pad': humanoid_keys.pad(), 'keyboard': lambda: {'w'}, 'tour': None, 'now': None, 'log': [],
          **viewpoint.HOME}
    try:
        time.sleep(_WARMUP_S)
        # The loop's span and its keys on the world's told seconds: on the wall's a starved loop told too little of it.
        waited, began, told = bounded(_LOOP_WAIT_S), None, 0.0
        end = time.monotonic() + waited
        while told < _LOOP_S and time.monotonic() < end:
            if _RELEASE_S[0] <= told <= _RELEASE_S[1]:
                ui['keyboard'] = lambda: set()
            else:
                ui['keyboard'] = lambda: {'w'}
            now = show_humanoid._told(ui)
            if now is not None:
                began = now['t'] if began is None else began
                told = now['t'] - began
            humanoid_keys.steered(ui, time.monotonic(), 0.0)
            time.sleep(1.0 / 30.0)
        now = ui['now']
        with srv.world._lock:
            passes = [p for p, _tw in srv.world.twist_log]
        ok = (now is not None and now['t'] >= 0.55 and now['t'] > 3.5 * apart.LEAD_S
              and now['where'][2] >= 0.35 and len(set(passes)) >= 2
              and disarms[0] == 0 and isinstance(cli.fusa, dict) and not cli.fusa.get('sto'))
        report.check('paced FuSta closed loop advances past LEAD_S with distinct twist passes and zero false STO',
                     ok, (None if now is None else (round(now['t'], 3), round(now['where'][2], 3)),
                          '%.2f s of %.2f told in the %.0f s waited' % (told, _LOOP_S, waited),
                          passes, disarms[0], cli.fusa))
    finally:
        cli.close()
        srv.close()


def _slow_rig(tracker):
    """Build a fake STM32 rig whose blocking UART calls enforce single-flight serialization, each call's thread kept
    (`on`)."""
    def _call(tag, fn):
        with tracker['lock']:
            tracker['active'] += 1
            tracker['peak'] = max(tracker['peak'], tracker['active'])
            tracker['on'].append(threading.get_ident())
        try:
            time.sleep(_RIG_IO_S)
            fn()
        finally:
            with tracker['lock']:
                tracker['active'] -= 1

    def _rec(name):
        tracker[name] += 1

    drive = types.SimpleNamespace(
        write=lambda theta=0.0: _call('write', lambda: _rec('writes')),
        off=lambda: _call('drive_off', lambda: _rec('offs')),
        configure=lambda **_kw: _call('drive_configure', lambda: None),
        hold=lambda: _call('hold', lambda: None))
    gates = types.SimpleNamespace(off=lambda: _call('gate_off', lambda: _rec('gates')),
                                  lease=lambda seconds: _call('lease', lambda: tracker['leased'].append(seconds)),
                                  on=lambda **_kw: _call('gate_on', lambda: _rec('arms')))
    ctrl = types.SimpleNamespace(
        rows=lambda _rows: _call('rows', lambda: _rec('writes')),
        off=lambda: _call('ctrl_off', lambda: _rec('offs')))
    gate_drivers = types.SimpleNamespace(configure=lambda **_kw: _call('drivers_configure', lambda: None))
    return types.SimpleNamespace(board=types.SimpleNamespace(drive=drive, ctrl=ctrl, gate_drivers=gate_drivers),
                                 gates=gates, simulated=False)


def _new_limb(rigs):
    """Construct a live `EmulatedLimb` around fake rigs without spawning Renode subprocesses."""
    from machine.process.forward import Forward
    from machine.process import fusa_bridge
    from terminal import boards

    limb = boards.EmulatedLimb.__new__(boards.EmulatedLimb)
    limb.limb, limb.rigs = 'LA', list(rigs)
    limb.held = [(rig, 'left_knee') for rig in rigs]
    limb.fusa = fusa_bridge.for_joints(['left_knee'] * len(rigs), watchdog_s=fusa_bridge.DEFAULT_NODE_WATCHDOG_S)
    limb.write_lost, limb.shutdown, limb._now = 0, None, {'angles': {'left_knee': 0.0}}
    limb._bus_lock = threading.Lock()
    limb._stands = Forward(boards.WAITING)
    limb._shown, limb._stop = threading.Event(), threading.Event()
    limb._thread = threading.Thread(target=limb._run, daemon=True)
    limb._thread.start()
    return limb


def test_emulated_limb_and_mirror_nonblocking_and_serialized(report):
    """`EmulatedLimb` and `Mirrored` survive idle boot gaps, return fast from `disarm()`, and serialize bus I/O."""
    from machine.process import fusa_bridge
    from terminal.views.quad import drives
    from terminal.views.quad.emulated import Mirrored

    tr_limb = {'lock': threading.Lock(), 'active': 0, 'peak': 0, 'writes': 0, 'offs': 0, 'gates': 0, 'leased': [], 'on': [],
               'arms': 0}
    tr_mir = {'lock': threading.Lock(), 'active': 0, 'peak': 0, 'writes': 0, 'offs': 0, 'gates': 0, 'leased': [], 'on': [],
               'arms': 0}
    limb = _new_limb([_slow_rig(tr_limb) for _ in range(4)])
    mirror = Mirrored([_slow_rig(tr_mir) for _ in range(4)])
    # Neither the sync nor the disarm blocks its caller: no rig call of the limb's runs on this thread, each on the
    # bus thread - timed on the wall, a starved host's 50 ms read as the call's.
    caller, inline, ended = threading.get_ident(), -1, False
    try:
        limb.fusa._step_t -= 6.0
        limb.fusa._hb_fresh = False
        mirror.fusa._step_t -= 6.0
        mirror.fusa._hb_fresh = False
        limb.sync({'angles': {'left_knee': 0.0}})
        mirror.asked([{'emu': r, 'ask': 100.0, 'run': drives.DRIVEN} for r in mirror.rigs])
        waited = bounded(2.0 * fusa_bridge.DEFAULT_NODE_WATCHDOG_S)
        until = time.monotonic() + waited
        while ((tr_limb['writes'] < 4 or tr_mir['writes'] < 4) and limb.shutdown is None and mirror.shutdown is None
               and time.monotonic() < until):
            time.sleep(0.01)
        idle_ok = (limb.shutdown is None and mirror.lost == 0
                   and tr_limb['writes'] >= 4 and tr_mir['writes'] >= 4)
        limb.disarm()
        joined = bounded(_JOIN_S)
        limb._thread.join(timeout=joined)
        inline, ended = sum(ident == caller for ident in tr_limb['on']), not limb._thread.is_alive()
        off_ok = (inline == 0
                  and tr_limb['offs'] == 4 and tr_limb['gates'] == 4 and tr_limb['peak'] == 1)
    finally:
        limb._stop.set()
        limb._shown.set()
        limb._thread.join(timeout=bounded(_JOIN_S))
        mirror.close()
    report.check('EmulatedLimb and Mirrored survive boot gaps, disarm without blocking, and serialize rig I/O',
                 idle_ok and off_ok,
                 (idle_ok, off_ok, '%d rig calls on the caller\'s thread; writes waited %.0f s, the bus thread %s in '
                  'the %.0f s waited' % (inline, waited, 'ended' if ended else 'running', joined),
                  {k: v for k, v in tr_limb.items() if k != 'on'},
                  {k: v for k, v in tr_mir.items() if k != 'on'}))
    report.check('Mirrored leases each board\'s stage to the bridge\'s watchdog',
                 tr_mir['leased'] == [fusa_bridge.DEFAULT_NODE_WATCHDOG_S] * 4, tr_mir['leased'])
    report.check('the limb arms each board once, on its first frame, its stage leased to the watchdog first',
                 tr_limb['arms'] == 4 and tr_limb['leased'] == [fusa_bridge.DEFAULT_NODE_WATCHDOG_S] * 4,
                 (tr_limb['arms'], tr_limb['leased']))


def _calls_in_method(path, cls_name, method_name):
    """Return attribute names called inside `cls_name.method_name` in source file `path`."""
    with open(path, encoding='utf-8') as handle:
        tree = ast.parse(handle.read(), filename=path)
    methods = [item for node in tree.body if isinstance(node, ast.ClassDef) and node.name == cls_name
               for item in node.body if isinstance(item, ast.FunctionDef) and item.name == method_name]
    return {c.func.attr for item in methods[:1] for c in ast.walk(item)
            if isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute)}


def test_fusa_realtime_loops_structural_guard(report):
    """Real-time FuSa pump/bus loops call `wall_dt()`, each limb's and mirror's thread has an edge that turns its
    drives off, the watchdog's every clock read is time.perf_counter, and `EmulatedLimb.disarm` never calls `_off()`
    inline."""
    from tools import REPO
    boards = os.path.join(REPO, 'host', 'terminal', 'boards.py')
    mirrored = os.path.join(REPO, 'host', 'terminal', 'views', 'quad', 'emulated.py')
    server = os.path.join(REPO, 'host', 'machine', 'process', 'fusta_net.py')
    pumped = '_pumped' in _calls_in_method(server, 'FuStaServer', '_pump_loop')
    pump_calls = _calls_in_method(server, 'FuStaServer', '_pumped') if pumped else set()
    limb_calls = _calls_in_method(boards, 'EmulatedLimb', '_passes')
    mir_calls = _calls_in_method(mirrored, 'Mirrored', '_passes')
    disarm_calls = _calls_in_method(boards, 'EmulatedLimb', 'disarm')
    ok = ('wall_dt' in pump_calls and 'wall_dt' in limb_calls and 'wall_dt' in mir_calls
          and '_off' not in disarm_calls and 'off' not in disarm_calls)
    report.check('FuSa real-time loops use wall_dt() and EmulatedLimb.disarm stays non-blocking',
                 ok, ('wall_dt' in pump_calls, 'wall_dt' in limb_calls, 'wall_dt' in mir_calls, sorted(disarm_calls)))
    edges = {'limb': _calls_in_method(boards, 'EmulatedLimb', '_run') >= {'_passes', '_off'},
             'mirror': _calls_in_method(mirrored, 'Mirrored', '_run') >= {'_passes', '_disarm'}}
    report.check("each emulated bus's thread runs its passes inside an edge that turns its drives off",
                 all(edges.values()), edges)
    bridge = os.path.join(REPO, 'host', 'machine', 'process', 'fusa_bridge.py')
    timed = {name: _calls_in_method(bridge, 'FuSaBridge', name) for name in ('__init__', 'heartbeat', 'wall_dt')}
    stepped = sorted(name for name, calls in dict(timed, _pump_loop=pump_calls).items()
                     if 'perf_counter' not in calls or 'monotonic' in calls)
    report.check("FuSa's watchdog reads time.perf_counter, not time.monotonic: 15.6 ms steps on Windows before 3.13",
                 stepped == [], stepped)
