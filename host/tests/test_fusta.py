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


ROSTER = (test_fusta_ethernet_and_saved_ip_dialog, test_node_topology_single_board_centering)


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
