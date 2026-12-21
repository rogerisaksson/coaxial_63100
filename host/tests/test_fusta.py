"""Ethernet FuSta TCP transport (`fusta_net`) and saved-IP dialog (`fusta_link`)."""
import io
import os
import queue
import sys
import tempfile
import time

from tools.dev.focus import chosen
from views_kit import Report


def test_fusta_ethernet_and_saved_ip_dialog(report):
    """Verify FuStaServer/FuStaClient TCP framing, numpy/tuple fidelity, and front-page IP list."""
    import numpy as np
    from rich.console import Console
    from machine.process import fusta_net
    from terminal import fusta_link, menu, menu_diagram, menu_nodes
    from terminal.ui import bindings, stage

    class _FakeWorld:
        def __init__(self, _spec):
            self.mj = (1000.0, 1.0, 2.5, 0.0)
            self._alive = True
            self._shown = 0.0
            self._q = queue.Queue()
            self._heard = []
            self._q.put({'t': 0.1, 'tuple_v': (1.0, 2.0), 'arr': np.array([[1, 2], [3, 4]], dtype=np.int16),
                         'mj': (1000.0, 1.0, 2.5)})

        def send(self, **cmd):
            self._heard.append((0, 1, self._shown, cmd))

        def latest(self, into=None):
            last = None
            while not self._q.empty():
                last = self._q.get_nowait()
                if into is not None:
                    into.append(last)
            return last

        def heard(self):
            out, self._heard = list(self._heard), []
            return out

        def shown(self, t):
            self._shown = float(t)

        def alive(self):
            return self._alive

        def close(self):
            self._alive = False

    srv = fusta_net.FuStaServer('127.0.0.1', 0, world_factory=_FakeWorld)
    cli = fusta_net.FuStaClient('127.0.0.1:%d' % srv.address[1], spawn_local=False)
    try:
        until = time.monotonic() + 3.0
        said = []
        while not said and time.monotonic() < until:
            cli.latest(into=said)
            time.sleep(0.01)
        cli.send(walk=True)
        cli.shown(0.25)
        heard = []
        until = time.monotonic() + 3.0
        while not heard and time.monotonic() < until:
            heard.extend(cli.heard())
            time.sleep(0.01)
        st = said[-1] if said else {}
        net_ok = (st.get('tuple_v') == (1.0, 2.0) and isinstance(st.get('arr'), np.ndarray)
                  and st['arr'].tolist() == [[1, 2], [3, 4]]
                  and cli.mj is not None and cli.mj[:3] == (1000.0, 1.0, 2.5)
                  and isinstance(cli.fusa, dict) and int(cli.fusa.get('rtu_frames', 0)) >= 1
                  and bool(heard) and heard[0][3] == {'walk': True} and abs(srv.world._shown - 0.25) < 1e-6)
    finally:
        cli.close()
        srv.close()

    was_kept = fusta_link.KEPT
    picked_log: list[str] = []
    try:
        with tempfile.TemporaryDirectory() as home:
            fusta_link.KEPT = os.path.join(home, 'fusta.json')
            fusta_link.invalidate()
            d_cur, d_rec = fusta_link.kept()
            nav = {'picked': menu.PAGE_NAMES.index('humanoid'), 'who': None, 'fusta': None,
                   'set_fusta': lambda h: picked_log.append(h)}
            for ch in 'i' + '192.168.1.50\r':
                bindings.act_on(menu.FRONT, [ch], nav)
            after_add = fusta_link.kept()
            plan = menu_nodes.plan_of('humanoid', 'native://', free=20, has_renode=True)
            diag = '\n'.join(r.plain for r in menu_diagram.diagram_lines(plan, 136, now=0.0, art_h=17, allow_3d=False))
            bindings.act_on(menu.FRONT, ['I'], nav)
            buf = io.StringIO()
            con = Console(file=buf, width=150, height=46, theme=stage.THEME, force_terminal=True)
            con.print(menu.compose('native://', nav['picked'], {}, size=con.size, fusta=after_add[0], dlg=nav['fusta']))
            dlg_text = buf.getvalue()
            for ch in ['down', '\r']:
                bindings.act_on(menu.FRONT, [ch], nav)
            back_local = fusta_link.kept()
            for ch in ['i', 'down', 'delete', '\x1b']:
                bindings.act_on(menu.FRONT, [ch], nav)
            after_del = fusta_link.kept()
    finally:
        fusta_link.KEPT = was_kept
        fusta_link.invalidate()

    report.check('Ethernet FuStaServer/FuStaClient streams state+ndarray+commands and menu I saves/selects IPs',
                 net_ok and (d_cur, d_rec) == ('localhost', ['localhost'])
                 and after_add == ('192.168.1.50', ['192.168.1.50', 'localhost'])
                 and picked_log == ['192.168.1.50', 'localhost']
                 and '192.168.1.50' in diag and 'Soft RT FuSta' in diag
                 and 'FUSTA CONTROLLER ETHERNET' in dlg_text and '192.168.1.50' in dlg_text
                 and back_local == ('localhost', ['localhost', '192.168.1.50'])
                 and after_del == ('localhost', ['localhost']) and nav['fusta'] is None,
                 (net_ok, after_add, back_local, after_del, picked_log))


def test_node_topology_single_board_centering(report):
    """Single-node 3-PH 63100 BLDC panel stays horizontally symmetric, untruncated, and vertically balanced."""
    from rich.console import Console
    from rich.text import Text
    from terminal import menu, menu_diagram, menu_nodes, menu_thumbs
    from terminal.ui import stage

    sess_emu = menu_nodes.plan_of('session', 'emulator://', free=20, has_renode=True)
    ok = True
    details = []
    for pw, ph in ((90, 23), (116, 23), (156, 23)):
        menu_diagram.warm_for('session', sess_emu.total, pw, ph - 2)
        panel = menu.topology_panel(sess_emu, 'SESSION', pw, ph, 0.0)
        con = Console(file=io.StringIO(), width=pw + 2, height=ph, theme=stage.THEME, force_terminal=True)
        with con.capture() as cap:
            con.print(panel, end='')
        rows = [Text.from_ansi(ln).plain for ln in cap.get().splitlines()][1:-1]
        inner = [ln[1:-1] for ln in rows if ln[1:-1].strip()]
        ml = min(len(ln) - len(ln.lstrip(' ')) for ln in inner)
        mr = min(len(ln) - len(ln.rstrip(' ')) for ln in inner)
        joined = '\n'.join(inner)
        one = abs(ml - mr) <= 1 and '3-PH 63100 BLDC' in joined and 'MODBUS' in joined and '\u2026' not in joined
        ok = ok and one
        details.append((pw, ml, mr, one))
    pcb = menu_thumbs.warm_sync('board', 34, 16)
    lit = [r for r, row in enumerate(pcb) if any(0x2801 <= ord(ch) <= 0x28FF for ch in row.plain)]
    pcb_ok = bool(lit) and abs(lit[0] - (len(pcb) - 1 - lit[-1])) <= 1
    report.check('3-PH 63100 BLDC Node Topology box is centred horizontally and vertically without truncation',
                 ok and pcb_ok, (details, pcb_ok))


def test_wbc_fusa_parity_and_crc32(report):
    """Verify bit-exact C11 `wbc_fusa` vs Python reference for CRC-32, seq wrap, NaN/Inf, slew, and STO."""
    import math
    import random
    import zlib
    from machine import sown
    from tools.cores import fusa

    rng = random.Random(42)
    crc_ok = True
    for length in (0, 1, 7, 16, 64, 512, 1400):
        sample = rng.randbytes(length)
        crc_ok = crc_ok and fusa.crc32(sample) == (zlib.crc32(sample) & 0xFFFFFFFF)
    pkt = fusa.pack_chunk(fusa.KIND_STATE, 0x12345678, 99, 0, 1, b'coaxial63100')
    got_ok = fusa.unpack_chunk(pkt)
    bad = bytearray(pkt)
    bad[-1] ^= 0x01
    crc_ok = crc_ok and got_ok is not None and got_ok[:6] == (fusa.KIND_STATE, 0, 0x12345678, 99, 0, 1)
    crc_ok = crc_ok and got_ok is not None and got_ok[6] == b'coaxial63100'
    crc_ok = crc_ok and fusa.unpack_chunk(bytes(bad)) is None

    # Modular uint32 sequence freshness and wraparound.
    sup = fusa.FuSaSupervisor(20, watchdog_s=0.25, max_stale=4)
    seq_ok = (sup.ingest_seq(0xFFFFFFFE) and sup.ingest_seq(0xFFFFFFFF)
              and not sup.ingest_seq(0xFFFFFFFF) and sup.ingest_seq(0x00000000)
              and sup.ingest_seq(0x00000005) and not sup.ingest_seq(0x00000003))

    # Bit-exact SoA supervision parity across random valid, NaN, Inf, out-of-range, slew, stale, and watchdog steps.
    n = 20
    sup = fusa.FuSaSupervisor(n, watchdog_s=0.05, max_stale=3)
    py_st = {
        'n_nodes': n, 'link_age_s': 0.0, 'watchdog_s': 0.05, 'max_stale': 3,
        'bus_stale': 0, 'estop_flag': 0, 'sto_active': 0,
        'pos_lo': [-1.2] * n, 'pos_hi': [1.4] * n, 'slew_max': [8.0] * n,
        'kp_max': [500.0] * n, 'lim_max': [80.0] * n, 'safe_pos': [0.1] * n,
        'cmd_pos': [0.0] * n, 'cmd_feed': [0.0] * n, 'cmd_kp': [0.0] * n, 'cmd_lim': [0.0] * n,
        'out_pos': [0.0] * n, 'out_feed': [0.0] * n, 'out_kp': [0.0] * n, 'out_lim': [0.0] * n,
        'rtu_pos': [0] * n, 'rtu_kp': [0] * n, 'rtu_feed': [0] * n, 'rtu_lim': [0] * n,
    }
    raw = sup.raw
    for i in range(n):
        raw.pos_lo[i], raw.pos_hi[i], raw.slew_max[i] = -1.2, 1.4, 8.0
        raw.kp_max[i], raw.lim_max[i], raw.safe_pos[i] = 500.0, 80.0, 0.1
    parity_ok = True
    specials = (math.nan, math.inf, -math.inf, 9.9, -9.9)
    for step_idx in range(80):
        if step_idx in (0, 20):
            sup.heartbeat()
            py_st['link_age_s'] = 0.0
        for i in range(n):
            p = specials[i] if (step_idx == 5 and i < 5) else sown.uniform(rng, -2.0, 2.0)
            f_v = math.nan if (step_idx == 6 and i == 3) else sown.uniform(rng, -120.0, 120.0)
            k_v = math.inf if (step_idx == 6 and i == 4) else sown.uniform(rng, -10.0, 700.0)
            l_v = -1.0 if (step_idx == 6 and i == 5) else sown.uniform(rng, -5.0, 110.0)
            raw.cmd_pos[i], raw.cmd_feed[i], raw.cmd_kp[i], raw.cmd_lim[i] = p, f_v, k_v, l_v
            py_st['cmd_pos'][i], py_st['cmd_feed'][i], py_st['cmd_kp'][i], py_st['cmd_lim'][i] = p, f_v, k_v, l_v
        stale = 4 if step_idx == 10 else 0
        estop = 1 if step_idx == 12 else 0
        sto_c = sup.step(0.002, bus_stale=stale, estop=estop)
        sto_p = fusa.step_py(py_st, 0.002, bus_stale=stale, estop=estop)
        if sto_c != sto_p:
            parity_ok = False
        for i in range(n):
            same = (raw.out_pos[i] == py_st['out_pos'][i] and raw.out_feed[i] == py_st['out_feed'][i]
                    and raw.out_kp[i] == py_st['out_kp'][i] and raw.out_lim[i] == py_st['out_lim'][i]
                    and raw.rtu_pos[i] == py_st['rtu_pos'][i] and raw.rtu_kp[i] == py_st['rtu_kp'][i]
                    and raw.rtu_feed[i] == py_st['rtu_feed'][i] and raw.rtu_lim[i] == py_st['rtu_lim'][i])
            if not same:
                parity_ok = False
    # After 60 ticks * 2 ms without heartbeat (> 50 ms watchdog), STO must be tripped and torque outputs zero.
    sto_wd = bool(sup.raw.sto_active) and all(sup.raw.out_lim[i] == 0.0 and sup.raw.out_kp[i] == 0.0 for i in range(n))
    report.check('C11 wbc_fusa matches Python reference bit-for-bit with valid CRC-32, seq wrap, and STO',
                 crc_ok and seq_ok and parity_ok and sto_wd, (crc_ok, seq_ok, parity_ok, sto_wd))


def test_fusta_udp_fusa_sto_end_to_end(report):
    """Verify dual-stack TCP+UDP streaming, bad-CRC/stale-seq rejection, and FuSa STO rig disarm."""
    import math
    import socket
    import types
    import numpy as np
    from machine.body import drives
    from machine.process import fusa_bridge, fusta_net
    from tools.cores import fusa

    class _CyclicWorld:
        def __init__(self, _spec):
            self.mj = (1000.0, 1.0, 2.0, 0.0)
            self._alive = True
            self._shown = 0.0
            self._heard = []
            self._seq = 0

        def send(self, **cmd):
            self._heard.append((0, 1, self._shown, cmd))

        def latest(self, into=None):
            self._seq += 1
            st = {'t': self._seq * 0.01, 'arr': np.array([1.0, 2.0, 3.0], dtype=np.float32),
                  'mj': (1000.0, 1.0, 2.0)}
            if into is not None:
                into.append(st)
            return st

        def heard(self):
            out, self._heard = list(self._heard), []
            return out

        def shown(self, t):
            self._shown = float(t)

        def alive(self):
            return self._alive

        def close(self):
            self._alive = False

    bridge = fusa_bridge.FuSaBridge(4, watchdog_s=0.05, max_stale=2)
    emu_syncs: list[float] = []
    emu_closed = [False]
    fake_emu = types.SimpleNamespace(
        sync=lambda st: emu_syncs.append(float(st.get('t', 0.0))),
        close=lambda: emu_closed.__setitem__(0, True),
    )
    srv = fusta_net.FuStaServer('127.0.0.1', 0, world_factory=_CyclicWorld, fusa_bridge=bridge, emu=fake_emu)
    cli = fusta_net.FuStaClient('127.0.0.1:%d' % srv.address[1], spawn_local=False)
    try:
        until = time.monotonic() + 3.0
        while cli.link_stats()['udp_rx'] < 3 and time.monotonic() < until:
            time.sleep(0.01)
        cli.shown(0.75)
        until = time.monotonic() + 2.0
        while abs(srv.world._shown - 0.75) > 1e-6 and time.monotonic() < until:
            time.sleep(0.01)
        sid = int(cli.link_stats()['session_id'])
        # Inject one bad-CRC datagram and one stale-sequence datagram onto client UDP socket.
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as injector:
            bad = bytearray(fusa.pack_chunk(fusa.KIND_STATE, 99999, sid, 0, 1, b'corrupt'))
            bad[-1] ^= 0xFF
            injector.sendto(bytes(bad), ('127.0.0.1', cli.udp_port))
            stale = fusa.pack_chunk(fusa.KIND_STATE, 1, sid, 0, 1, b'stale')
            injector.sendto(stale, ('127.0.0.1', cli.udp_port))
        until = time.monotonic() + 2.0
        while (cli.link_stats()['crc_errors'] < 1 or cli.link_stats()['udp_drops'] < 1) and time.monotonic() < until:
            time.sleep(0.01)
        stats = cli.link_stats()
        udp_ok = (bool(stats['udp_bound']) and int(stats['udp_rx']) >= 3
                  and int(stats['crc_errors']) >= 1 and int(stats['udp_drops']) >= 1
                  and abs(srv.world._shown - 0.75) < 1e-6 and cli.fusa is not None
                  and len(emu_syncs) >= 3)
    finally:
        cli.close()
        srv.close()
    from terminal import loader
    common_ok = ('--fusta' in loader.common(types.SimpleNamespace(port='native://', simulated=False, frames=0,
                                                                  fusta='192.168.1.50'), fusta=True)
                 and emu_closed[0])

    # Verify FuSaBridge disarms attached Coaxial 63100 rigs immediately when watchdog trips STO.
    events = []
    def _rig(idx):
        return types.SimpleNamespace(
            board=types.SimpleNamespace(drive=types.SimpleNamespace(
                write=lambda theta=0.0: events.append(('w', idx, theta)),
                off=lambda: events.append(('off', idx)))),
            gates=types.SimpleNamespace(off=lambda: events.append(('gate_off', idx))))

    rigs = [_rig(i) for i in range(4)]
    bridge.heartbeat()
    sto0 = bridge.step(0.002, [0.1, 0.2, 0.3, 0.4])
    faults0 = bridge.apply_rigs(rigs, sto0)
    sto1 = bridge.step(0.100, [0.5, 0.6, 0.7, 0.8])
    faults1 = bridge.apply_rigs(rigs, sto1)
    regs = bridge.rtu_registers()
    sto_ok = (sto0 == 0 and faults0 == 0 and sto1 == 1 and faults1 == 0
              and sum(1 for e in events if e[0] == 'w') == 4
              and sum(1 for e in events if e[0] == 'off') == 4
              and sum(1 for e in events if e[0] == 'gate_off') == 4
              and all(v == 0 for v in regs[3]))
    from terminal import boards
    jb = boards.limb_fusa(['left_knee', 'right_knee'])
    jb_sto = jb.step(1.0, [float('nan'), 99.0])
    span = drives.travel('right_knee')
    hi_rad = math.radians(float(span[1])) if span is not None else math.pi
    jb_ok = (jb_sto == 0 and abs(float(jb.sup.raw.out_pos[0]) - float(jb.sup.raw.safe_pos[0])) < 1e-12
             and abs(float(jb.sup.raw.out_pos[1]) - hi_rad) < 1e-9)
    report.check('dual-stack TCP+UDP streams state, drops bad CRC/stale seq, and disarms 63100 rigs on STO',
                 udp_ok and sto_ok and jb_ok and common_ok,
                 (stats, sto0, sto1, faults0, faults1, len(events), jb_ok, common_ok))


def test_fusta_server_emu_and_fusa_clamp(report):
    """Verify FuStaServer opens/owns RS-485/Renode buses server-side and feeds only FuSa-clamped/STO states to emu."""
    import math
    import types
    from machine.process import fusa_bridge, fusta_net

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
    srv = fusta_net.FuStaServer('127.0.0.1', 0, world_factory=_OverdriveWorld, fusa_bridge=bridge,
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

    # Verify default bus-mapped FuSaBridge keeps n_nodes=20, maps slots explicitly to LA/LL/RL/RA/AX joints
    # from SIMULATED_BUSES, enforces per-joint drives.travel anatomical bounds, and freezes at figure.stand on NaN/STO.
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
    for j in names:
        raw_angles[j] = float(stand.get(j, 0.0))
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


ROSTER = (test_fusta_ethernet_and_saved_ip_dialog, test_node_topology_single_board_centering,
          test_wbc_fusa_parity_and_crc32, test_fusta_udp_fusa_sto_end_to_end,
          test_fusta_server_emu_and_fusa_clamp)


def main(argv=None):
    """Run every test in this module or those selected by command-line substrings."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
