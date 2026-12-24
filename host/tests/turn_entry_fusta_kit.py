"""End-to-end paced FuSta + Playback + WASD walking test for `test_turn_entry`."""
import math
import queue
import threading
import time
import types

from tools.dev.job_limit import bounded

#: The link's watchdog and the warmup in the client's longest keepalive gaps (`fusta_client._KEEPALIVE_S`, sent at
#: its read loop's next poll, `_POLL_S` on at the most): a keepalive a whole gap late holds, the warmup a gap past the
#: watchdog - at 0.85 s and 0.95 the robot's world, slow on the loaded desk, said its first states into the warmup
#: and the link's age read 0.47 s of the 0.85 between keepalives.
_WD_GAPS, _WARMUP_GAPS = 2.0, 3.0
_SIM_GOAL_S = 2.2
#: How long the walk's told goal is waited for by hand, s - in a relay's job what is left of its limit
#: (`job_limit.bounded`): the world, the pump, the client and the page in one process, 8 s of the wall asked a quarter
#: of real time of them.
_WALL_MAX_S = 60.0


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
    from machine.process import apart, fusa_bridge, fusta_client, fusta_net, worker
    from machine.world import physics
    from terminal.views import humanoid_keys, playback, show_humanoid, viewpoint

    gap = fusta_client._KEEPALIVE_S + fusta_client._POLL_S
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
    bridge = fusa_bridge.for_buses(watchdog_s=_WD_GAPS * gap)
    srv = fusta_net.FuStaServer('127.0.0.1', 0, world_factory=_humanoid_paced_world(s),
                                fusa_bridge=bridge, emu_port='emulator://',
                                emu_factory=lambda *a, **kw: emu)
    cli = fusta_net.FuStaClient('127.0.0.1:%d' % srv.address[1], spawn_local=False)
    ui = {'body': cli, 'recording': None, 'playback': playback.Playback.steady(),
          'pad': humanoid_keys.pad(), 'keyboard': lambda: {'w'}, 'tour': None, 'now': None, 'log': [],
          **viewpoint.HOME}
    try:
        x0, z0 = float(s['g']['world'].data.qpos[0]), float(s['g']['world'].data.qpos[2])
        time.sleep(_WARMUP_GAPS * gap)
        waited = bounded(_WALL_MAX_S)
        t0 = time.monotonic()
        while time.monotonic() - t0 < waited:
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
                          't=%.1f the goal, %.0f s waited' % (_SIM_GOAL_S, waited),
                          round(dist, 3), s['fallen_at'], disarms[0], cli.fusa))
    finally:
        cli.close()
        srv.close()
        worker.close_session(s)
        physics.ROOM, physics.CAMERA, physics.SIGHT = prev


#: The starts a straight walk is judged over, the robot's lay turned so much, rad: one start is one draw of its stride.
STARTS_RAD = (-2e-4, -1e-4, 0.0, 1e-4, 2e-4)


def _straight(wobble):
    """(the shoulders' fastest swing, deg/s, the torso's yaw off the heading at its least and its most from 3 s on, deg,
    when it fell) of 7 s of straight walk from a lay turned `wobble` rad."""
    from machine.law import se2
    from machine.process import worker
    from tools.sim.engram_scenes import apply_wobble
    s = worker.session()
    apply_wobble(s['g']['world'], wobble)
    g, m, d = s['g'], s['g']['world'].model, s['g']['world'].data
    arms, torso = [int(m.jnt_dofadr[m.joint(jn).id]) for jn in ('left_shoulder', 'right_shoulder')], m.body('torso').id
    for _ in range(round(0.8 / worker.DT)):
        worker.stepped(s)
    worker.apply(s, {'twist': (se2.WALK_SPEED, 0.0, 0.0)})
    fast, lo, hi = 0.0, math.inf, -math.inf
    for k in range(round(7.0 / worker.DT)):
        worker.stepped(s)
        fast = max(fast, *(abs(math.degrees(float(d.qvel[a]))) for a in arms))
        if k >= round(3.0 / worker.DT):
            tm = d.xmat[torso].reshape(3, 3)
            yaw = math.degrees(se2.wrap_angle(math.atan2(tm[0, 2], tm[2, 2]) - float(g['heading'])))
            lo, hi = min(lo, yaw), max(hi, yaw)
    return fast, lo, hi, s['fallen_at']


def test_walk_and_spin_transitions_stay_smooth(report):
    """Straight forward walk keeps shoulder rate bounded and torso yaw symmetric - its least and its most summed, the
    mean of STARTS_RAD's walks: over 41 starts the sum is -2.2 deg at the mean and past 4 from 4 of them, by where the
    walk's first full stride falls -, and spin-to-walk avoids false `_w_back` waist twists."""
    from machine.law import se2
    from machine.process import worker
    from machine.world import physics
    prev_room, prev_sight = physics.ROOM, physics.SIGHT
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    try:
        walks = [_straight(w) for w in STARTS_RAD]
        skew = sum(lo + hi for _f, lo, hi, _fell in walks) / len(walks)
        report.check('straight walk keeps shoulder rate under 200 deg/s and steady torso yaw symmetric',
                     max(w[0] for w in walks) < 200.0 and abs(skew) < 4.0 and all(w[3] is None for w in walks),
                     'summed %+.1f deg at the mean of %d starts; each its shoulders\' deg/s, its yaw\'s ends, its fall: %s'
                     % (skew, len(walks), ' '.join('%.0f [%.1f, %.1f] %s' % w for w in walks)))

        s2 = worker.session()
        g2, m2, d2 = s2['g'], s2['g']['world'].model, s2['g']['world'].data
        w_ad = int(m2.jnt_dofadr[m2.joint('waist').id])
        for _ in range(round(0.8 / worker.DT)):
            worker.stepped(s2)
        worker.apply(s2, {'twist': (0.0, 0.0, -0.7)})
        wb_spin = 0.0
        for _ in range(round(2.0 / worker.DT)):
            worker.stepped(s2)
            wb_spin = max(wb_spin, abs(float(g2.get('_w_back', 0.0))))
        worker.apply(s2, {'twist': (se2.WALK_SPEED, 0.0, 0.0)})
        pk_w = 0.0
        for _ in range(round(2.0 / worker.DT)):
            worker.stepped(s2)
            pk_w = max(pk_w, abs(math.degrees(float(d2.qvel[w_ad]))))
        report.check('spin right into forward walk keeps _w_back zero during spin and waist rate under 120 deg/s',
                     s2['fallen_at'] is None and wb_spin == 0.0 and pk_w < 120.0,
                     'wb_spin=%.2f pk_waist=%.1f deg/s fell=%s' % (wb_spin, pk_w, s2['fallen_at']))
    finally:
        physics.ROOM, physics.SIGHT = prev_room, prev_sight
