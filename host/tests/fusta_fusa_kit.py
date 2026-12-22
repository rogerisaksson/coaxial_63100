"""Server-side EMU ownership, FuSa clamping, and boot-gap livelock checks for `test_fusta`."""
import math
import time
import types


def _overdrive_world():
    """Return a fake world emitting out-of-range joint angles and an eventual estop."""
    class _OverdriveWorld:
        def __init__(self, _spec):
            self._alive = True
            self._n = 0

        def send(self, **_cmd):
            pass

        def latest(self, into=None):
            self._n += 1
            st = {'t': 0.01 * self._n, 'angles': {'j0': 500.0, 'j1': -500.0}, 'estop': self._n >= 4}
            if into is not None:
                into.append(st)
            return st

        def heard(self):
            return []

        def shown(self, _t):
            pass

        def alive(self):
            return self._alive

        def close(self):
            self._alive = False

    return _OverdriveWorld


def _boot_gap_world():
    """Return a fake world emitting steady safe frames until `estop` is toggled."""
    class _StreamWorld:
        def __init__(self, _spec):
            self._alive = True
            self._n = 0
            self.estop = False

        def send(self, **_cmd):
            pass

        def latest(self, into=None):
            self._n += 1
            st = {'t': 0.017 * self._n, 'angles': {'j0': 0.0}, 'estop': self.estop}
            if into is not None:
                into.append(st)
            return st

        def heard(self):
            return []

        def shown(self, _t):
            pass

        def alive(self):
            return self._alive

        def close(self):
            self._alive = False

    return _StreamWorld


def _check_bus_mapping(report, fusa_bridge):
    """Verify `FuSaBridge.for_buses` maps 20 node slots to `SIMULATED_BUSES` joints with anatomical bounds."""
    from coaxial.simulated.link import SIMULATED_BUSES
    from machine.body import drives, figure
    from terminal import boards as _boards

    expected_bus_names = tuple(
        _boards._JOINT_NAMES.get(raw, raw)
        for bus in _boards.ORDER
        for unit in sorted(SIMULATED_BUSES[bus][1])
        for raw in (SIMULATED_BUSES[bus][1][unit][2].replace(' ', '_'),)
    )
    bus_bridge = fusa_bridge.for_buses(watchdog_s=2.0, slew_max=[1000.0] * 20)
    names = fusa_bridge.bus_joint_names()
    stand = figure.stand()
    raw_angles = {'extra_%d' % i: 400.0 for i in range(10)}
    for joint in names:
        raw_angles[joint] = float(stand.get(joint, 0.0))
    raw_angles['spine'] = 500.0
    raw_angles['head'] = -500.0
    raw_angles['left_knee'] = float('nan')
    _snap, sup_st = bus_bridge.supervise_state({'t': 0.1, 'angles': raw_angles}, 0.01)
    sp_span, hd_span = drives.travel('spine'), drives.travel('head')
    sp_hi = float(sp_span[1]) if sp_span is not None else 180.0
    hd_lo = float(hd_span[0]) if hd_span is not None else -180.0
    lk_home = float(stand.get('left_knee', 0.0))
    bus_map_ok = (bus_bridge.n_nodes == 20 and names == expected_bus_names
                  and abs(sup_st['angles']['spine'] - sp_hi) < 1e-6
                  and abs(sup_st['angles']['head'] - hd_lo) < 1e-6
                  and abs(sup_st['angles']['left_knee'] - lk_home) < 1e-6
                  and sup_st['angles']['extra_0'] == 400.0)
    report.check('FuSaBridge.for_buses maps n_nodes=20 to SIMULATED_BUSES joints with anatomical travel and stand pose',
                 bus_map_ok, (bus_bridge.n_nodes, names == expected_bus_names,
                              sup_st['angles']['spine'], sp_hi, sup_st['angles']['head'], hd_lo,
                              sup_st['angles']['left_knee'], lk_home))


def test_fusta_server_emu_and_fusa_clamp(report):
    """Verify FuStaServer opens/owns RS-485/Renode buses server-side and feeds only FuSa-clamped/STO states to emu."""
    from machine.process import fusa_bridge, fusta_net

    opened_ports: list[str] = []
    synced: list[dict] = []
    disarms = [0]
    closed = [False]

    def _factory(port, told=None, sim_running=False):
        opened_ports.append(str(port))
        return types.SimpleNamespace(
            rigs=[object(), object()], asked=2, renodes=2, limb='LA', failed=[],
            origin=types.SimpleNamespace(port=str(port)),
            sync=lambda st: synced.append(dict(st)),
            disarm=lambda: disarms.__setitem__(0, disarms[0] + 1),
            close=lambda: closed.__setitem__(0, True),
        )

    bridge = fusa_bridge.FuSaBridge(2, watchdog_s=2.0, pos_lo=[-math.pi / 2, -math.pi / 2],
                                    pos_hi=[math.pi / 2, math.pi / 2], slew_max=[1000.0, 1000.0])
    bridge.heartbeat()
    srv = fusta_net.FuStaServer('127.0.0.1', 0, world_factory=_overdrive_world(), fusa_bridge=bridge,
                                emu_port='emulator://', emu_factory=_factory)
    cli = fusta_net.FuStaClient('127.0.0.1:%d' % srv.address[1], spawn_local=False)
    try:
        until = time.monotonic() + 3.0
        while (len(synced) < 5 or cli.emu_info is None) and time.monotonic() < until:
            time.sleep(0.01)
        remote_info_ok = (not cli.local_spawned and isinstance(cli.emu_info, dict)
                          and cli.emu_info.get('rigs') == 2 and cli.emu_info.get('port') == 'emulator://')
        clamped_ok = bool(synced) and all(abs(st['angles']['j0']) <= 90.001 and abs(st['angles']['j1']) <= 90.001
                                          for st in synced)
        sto_ok = disarms[0] >= 1 and any(st.get('fusa_sto') and st.get('estop') for st in synced)
    finally:
        cli.close()
        srv.close()
    report.check('FuStaServer opens server-side emu, clamps angles through FuSa, and disarms on STO',
                 opened_ports == ['emulator://'] and remote_info_ok and clamped_ok and sto_ok and closed[0],
                 (opened_ports, cli.emu_info, len(synced), disarms[0], closed[0]))
    _check_bus_mapping(report, fusa_bridge)


def test_fusta_emu_boot_gap_no_false_sto_livelock(report):
    """Slow EMU boot and post-connect shader warmup never trip false FuSa STO or disarm livelocks."""
    from machine.process import fusa_bridge, fusta_net

    disarms = [0]

    def _slow_disarm():
        disarms[0] += 1
        time.sleep(0.15)

    def _slow_factory(port, told=None, sim_running=False):
        time.sleep(0.80)
        return types.SimpleNamespace(
            rigs=[object()], asked=1, renodes=1, limb='LA', failed=[],
            origin=types.SimpleNamespace(port=str(port)),
            sync=lambda _st: None, disarm=_slow_disarm, close=lambda: None,
        )

    bridge = fusa_bridge.FuSaBridge(1, watchdog_s=0.70, slew_max=[1000.0])
    # Pre-heartbeat idle gap must collapse cleanly once heartbeat refreshes.
    bridge._step_t -= 0.20
    bridge.heartbeat()
    bounded_ok = bridge.wall_dt() <= 0.05
    srv = fusta_net.FuStaServer('127.0.0.1', 0, world_factory=_boot_gap_world(), fusa_bridge=bridge,
                                emu_port='emulator://', emu_factory=_slow_factory)
    cli = fusta_net.FuStaClient('127.0.0.1:%d' % srv.address[1], spawn_local=False)
    try:
        # Simulate GPU shader warmup longer than watchdog_s with no shown() call yet.
        time.sleep(0.95)
        said: list = []
        cli.latest(into=said)
        warm_ok = (len(said) >= 3 and disarms[0] == 0
                   and isinstance(cli.fusa, dict) and not cli.fusa.get('sto'))
        srv.world.estop = True
        until = time.monotonic() + 2.0
        while disarms[0] < 1 and time.monotonic() < until:
            time.sleep(0.01)
        time.sleep(0.30)
        edge_ok = disarms[0] == 1 and isinstance(cli.fusa, dict) and bool(cli.fusa.get('sto'))
    finally:
        cli.close()
        srv.close()
    report.check('slow EMU boot and shader warmup stay live without false STO or disarm livelock',
                 bounded_ok and warm_ok and edge_ok, (bounded_ok, warm_ok, edge_ok, disarms[0], cli.fusa))
