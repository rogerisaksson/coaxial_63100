"""End-to-end paced FuSta + Playback + WASD walking test for `test_turn_entry`."""
import math
import queue
import threading
import time
import types

_WD_S = 0.85
_WARMUP_S = 0.95
_SIM_GOAL_S = 2.2
_WALL_MAX_S = 8.0


def _humanoid_paced_world(s):
    """Wrap an in-process MuJoCo humanoid session behind `apart._Pace` and `shown` backpressure."""
    from machine.process import apart, sprung, worker

    class _World:
        def __init__(self, _spec):
            self._alive = True
            self._cmds: queue.Queue = queue.Queue()
            self._states: queue.Queue = queue.Queue(maxsize=8)
            self._shown = types.SimpleNamespace(value=0.0)
            self._robot = worker.Robot(s)
            self.mj = (1000.0, 1.0, 2.0, 0.0)
            self._thr = threading.Thread(target=self._loop, daemon=True)
            self._thr.start()

        def _loop(self):
            pace = apart._Pace(self._robot, self._states, self._shown, lead_s=apart.LEAD_S,
                               realtime=True, say_s=sprung.SAY_S, slice_s=sprung.SLICE_S)
            while self._alive:
                while not self._cmds.empty():
                    self._robot.apply(self._cmds.get_nowait())
                began = time.perf_counter()
                pace.run(pace.due(began), began, self._robot.epoch)
                time.sleep(0.004)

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
                self._thr.join(timeout=2.0)

    return _World


def test_humanoid_fusta_playback_wasd_moves_robot(report):
    """Real MuJoCo humanoid walks physically on `'w'` through `FuStaServer`, `FuStaClient`, and `Playback.steady()`."""
    from machine.process import apart, fusa_bridge, fusta_net, worker
    from machine.world import physics
    from terminal.views import humanoid_keys, playback, show_humanoid, viewpoint

    prev = physics.ROOM, physics.CAMERA, physics.SIGHT
    physics.ROOM, physics.CAMERA, physics.SIGHT = 1.0, 0.0, 0.0
    s = worker.session()
    disarms = [0]
    emu = types.SimpleNamespace(
        rigs=[object()], asked=1, renodes=1, limb='LA', failed=[],
        origin=types.SimpleNamespace(port='emulator://'),
        sync=lambda _st: None,
        disarm=lambda: disarms.__setitem__(0, disarms[0] + 1),
        close=lambda: None)
    bridge = fusa_bridge.for_buses(watchdog_s=_WD_S)
    srv = fusta_net.FuStaServer('127.0.0.1', 0, world_factory=_humanoid_paced_world(s),
                                fusa_bridge=bridge, emu_port='emulator://',
                                emu_factory=lambda *a, **kw: emu)
    cli = fusta_net.FuStaClient('127.0.0.1:%d' % srv.address[1], spawn_local=False)
    ui = {'body': cli, 'recording': None, 'playback': playback.Playback.steady(),
          'pad': humanoid_keys.pad(), 'keyboard': lambda: {'w'}, 'tour': None, 'now': None, 'log': [],
          **viewpoint.HOME}
    try:
        x0, z0 = float(s['g']['world'].data.qpos[0]), float(s['g']['world'].data.qpos[2])
        time.sleep(_WARMUP_S)
        t0 = time.monotonic()
        while time.monotonic() - t0 < _WALL_MAX_S:
            now = show_humanoid._told(ui)
            heading = float(now.get('heading', 0.0)) if now is not None else 0.0
            humanoid_keys.steered(ui, time.monotonic(), heading)
            if now is not None and now['t'] >= _SIM_GOAL_S:
                break
            time.sleep(1.0 / 30.0)
        now = ui['now']
        dist = 0.0 if now is None else math.hypot(float(now['where'][0]) - x0, float(now['where'][2]) - z0)
        ok = (now is not None and now['t'] >= 1.8 and now['t'] > 10.0 * apart.LEAD_S
              and now['stage'] == 'walk' and not now['fallen'] and s['fallen_at'] is None
              and dist >= 0.40 and disarms[0] == 0
              and isinstance(cli.fusa, dict) and not cli.fusa.get('sto'))
        report.check('humanoid walks physically under FuStaServer + Playback.steady() + held W after warmup',
                     ok, (None if now is None else (round(now['t'], 3), now['stage'], now['fallen']),
                          round(dist, 3), s['fallen_at'], disarms[0], cli.fusa))
    finally:
        cli.close()
        srv.close()
        worker.close_session(s)
        physics.ROOM, physics.CAMERA, physics.SIGHT = prev
