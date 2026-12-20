"""The terminal's tier, SIM, EMU or NAT (`terminal.tier`): kept, stepped by L, lit in its band.

Kept from run to run, stepped by the front page's L, lit in its masthead (`terminal.menu_link.tag_of`)
and in every page's band (`terminal.ui.stage.chip`).
"""
import os
import sys

from tools.dev.focus import chosen
from views_kit import Report


def _counted():
    import time
    from terminal.ui import renodes
    until = time.monotonic() + 5.0
    while renodes.counted() is None and time.monotonic() < until:
        time.sleep(0.01)


def test_the_tier_is_kept_and_stepped(report):
    """SIM, EMU and NAT (`terminal.tier`), L key steps, and masthead lights."""
    import tempfile
    from terminal import menu, menu_link, tier
    _counted()
    was = tier.KEPT
    try:
        with tempfile.TemporaryDirectory() as home:
            tier.KEPT = os.path.join(home, 'tier.json')
            first = tier.kept()
            tier.keep('EMU', 'emulator://')
            again = tier.kept()
            with open(tier.KEPT, 'w', encoding='utf-8') as f:
                f.write('{not json')
            unread = tier.kept()
    finally:
        tier.KEPT = was
    report.check('a first run on SIM, the last run\'s kept, an unreadable keep SIM\'s',
                 first == ('SIM', 'native://') and again == ('EMU', 'emulator://')
                 and unread == ('SIM', 'native://'), str((first, again, unread)))
    report.check('L steps SIM EMU NAT and round, the stand-in onto SIM; each port names its tier',
                 [tier.next_of(n) for n in (None, 'SIM', 'EMU', 'NAT')] == ['SIM', 'EMU', 'NAT', 'SIM']
                 and [tier.of(p) for p in ('native://?world=bench', 'emulator://', 'COM4')]
                 == ['SIM', 'EMU', 'NAT'])
    moved = []
    nav = {'picked': 0, 'who': None, 'retier': lambda: moved.append(True)}
    for key in 'lL':
        menu.bindings.act_on(menu.FRONT, [key], nav)
    real = dict(menu_link.BROKER)

    def lit(port, board, simulated=False):
        menu_link.BROKER.update(held=0, board=board)
        tag = menu_link.tag_of(port, simulated, page='session', free=6, has_renode=True)
        return [tag.plain[s.start:s.end].strip() for s in tag.spans if s.style != 'bar.dim']
    try:
        lights = [lit('native://', True), lit('emulator://', True), lit('COM4', True),
                  lit('COM4', 'emulated'), lit('native://', False, simulated=True)]
    finally:
        menu_link.BROKER.clear()
        menu_link.BROKER.update(real)
    report.check('the front page\'s L moves the pages, l and L alike', moved == [True, True], str(moved))
    report.check('the masthead lights the pages\' tier and draws the unified Braille meter, never RENODE 0',
                 lights == [['SIM', '\u28c0'], ['EMU', '\u28c0', '\u28ff\u28c0'], ['NAT', '\u28c0'],
                            ['NAT', '\u28c0'], ['STAND-IN', '\u28c0']], str(lights))


def test_the_band_lights_the_tier(report):
    """A page's band (`terminal.ui.stage.chip`): LIVE and its sessions on a board, NAT lit before it; SIM EMU
    NAT with the page's own lit, none and STAND-IN on the stand-in; a Live passes the rest on."""
    _counted()
    import types
    from coaxial.comm.session import Origin
    from terminal.ui import stage
    live = stage.Tube(types.SimpleNamespace(console='the console'))
    real_clients = stage.broker.clients
    stage.broker.clients = lambda: 2
    try:
        chips = [stage.live(1).plain, stage.live(0).plain,
                 stage.chip(Origin(True, 'COM4', 115200, 'serial', 'RS485 at COM4', 'RS485',
                                   1)).plain]

        def lit(port, kind, real):
            # The band's modes, and the one in its chip's colours.
            tag = stage.chip(Origin(real, port, 115200, kind, 'x', 'x', 1))
            return tag.plain, [tag.plain[s.start:s.end].strip() for s in tag.spans
                               if s.style != 'bar.dim']
        modes = [lit('emulator://', 'emulator', True), lit('native://', 'emulator', True),
                 lit('Simulated', 'simulated', False)]
    finally:
        stage.broker.clients = real_clients
    report.check('the band: LIVE with sessions, NAT before it, Live passes the rest',
                 chips == [' LIVE 1 SESSION ', ' LIVE ', ' SIM  EMU  NAT  LIVE 2 SESSIONS ']
                 and live.console == 'the console', str(chips))
    report.check('and SIM EMU NAT: SIM native, EMU on Renode, STAND-IN on the stand-in',
                 modes == [(' SIM  EMU  NAT  RENODE 0 ', ['EMU', 'RENODE 0']), (' SIM  EMU  NAT ', ['SIM']),
                           (' SIM  EMU  NAT  STAND-IN ', ['STAND-IN'])], str(modes))


def test_the_front_page_node_plan_and_graphics(report):
    """Planned node allocation (`terminal.menu_nodes`) and Braille scaling across core counts."""
    from terminal import boards, loader, menu_nodes
    from terminal.ui import renodes

    pages = [p.NAME for p in loader.pages()]
    conserved = widths_ok = True
    for name in pages:
        for port, sim_flag, board in (('native://', False, True), ('emulator://', False, True),
                                      ('COM4', False, True), ('COM4', False, 'emulated'),
                                      ('native://', True, False)):
            for free, has_renode in ((2, True), (6, True), (12, True), (30, True), (6, False)):
                plan = menu_nodes.plan_of(name, port, sim_flag, board=board, free=free, has_renode=has_renode)
                conserved = conserved and (plan.emu + plan.sim + plan.nat == plan.total)
                widths_ok = widths_ok and all(
                    len(menu_nodes.row_rack(plan, picked=p).plain) == menu_nodes.ROW_CELLS for p in (False, True))
    report.check('every page and tier conserves total boards and keeps fixed 5-cell inline row racks',
                 conserved and widths_ok, (conserved, widths_ok))

    sess_emu = menu_nodes.plan_of('session', 'emulator://', free=6, has_renode=True)
    imu_emu = menu_nodes.plan_of('imu', 'emulator://', free=6, has_renode=True)
    quad_emu = menu_nodes.plan_of('quad', 'emulator://', free=6, has_renode=True)
    quad_2c = menu_nodes.plan_of('quad', 'emulator://', free=2, has_renode=True)
    hum_6c = menu_nodes.plan_of('humanoid', 'emulator://', free=6, has_renode=True)
    hum_12c = menu_nodes.plan_of('humanoid', 'emulator://', free=12, has_renode=True)
    hum_30c = menu_nodes.plan_of('humanoid', 'emulator://', free=30, has_renode=True)
    hum_sim = menu_nodes.plan_of('humanoid', 'native://', free=30, has_renode=True)
    hum_nor = menu_nodes.plan_of('humanoid', 'emulator://', free=30, has_renode=False)
    atlas_emu = menu_nodes.plan_of('atlas', 'emulator://', free=6, has_renode=True)
    la_u, ra_u = boards.limb_urls('emulator://', 'LA'), boards.limb_urls('emulator://', 'RA')
    from tools.emu import probes
    far = [3] + [3 << (256 + 2 * k) for k in range(1, 4)]      # cores no relay's job holds
    found2, caches2 = [(0, m) for m in far[:2]], [sum(far[:2])]
    found4, caches4 = [(0, m) for m in far], [sum(far)]
    res2 = probes.renode_cores(host=(found2, caches2), sim_running=False)
    res4_noloop = probes.renode_cores(host=(found4, caches4), sim_running=False)
    res4_sim = probes.renode_cores(host=(found4, caches4), sim_running=True)
    report.check('EMU scales Renode vs SIM cover by free cores while keeping Windows + SIM free',
                 (sess_emu.emu, sess_emu.sim, imu_emu.emu, quad_emu.emu, quad_emu.renodes, quad_2c.renodes)
                 == (1, 0, 1, 4, 4, 2)
                 and (hum_6c.emu, hum_6c.sim, hum_12c.emu, hum_12c.sim, hum_30c.emu, hum_30c.sim)
                 == (6, 14, 12, 8, 20, 0)
                 and (hum_6c.renodes, hum_12c.renodes, hum_30c.renodes) == (6, 12, 20)
                 and (res2, res4_noloop, res4_sim) == (0, 2, 3)
                 and len(set(la_u)) == 4 and set(la_u).isdisjoint(ra_u)
                 and (hum_sim.emu, hum_sim.sim, hum_nor.emu, hum_nor.sim, atlas_emu.total) == (0, 20, 0, 20, 0),
                 (hum_6c.emu, hum_12c.emu, hum_30c.emu, res2, res4_noloop, res4_sim))

    # Unified Braille meter colour separation across single-board, craft, and 20-board humanoid rows.
    r1 = menu_nodes.row_rack(sess_emu)
    r2 = menu_nodes.row_rack(menu_nodes.plan_of('ornithopter', 'emulator://', free=6, has_renode=True))
    r4 = menu_nodes.row_rack(quad_emu)
    r6 = menu_nodes.row_rack(hum_6c)
    r30 = menu_nodes.row_rack(hum_30c)
    rsim = menu_nodes.row_rack(hum_sim)
    styles6 = [(r6.plain[s.start:s.end], s.style) for s in r6.spans]
    styles30 = [(r30.plain[s.start:s.end], s.style) for s in r30.spans]
    styles_sim = [(rsim.plain[s.start:s.end], s.style) for s in rsim.spans]
    b6 = menu_nodes.band_rack(hum_6c)
    b30 = menu_nodes.band_rack(hum_30c)
    lines_narrow = menu_nodes.allocation_lines(hum_30c, 44, 'HUMANOID')
    lines_wide = menu_nodes.allocation_lines(hum_6c, 84, 'HUMANOID')
    report.check('row, band, and footer use one unified Braille meter coloured for EMU, SIM, and NAT',
                 r1.plain.strip() == '\u28c0' and r2.plain.strip() == '\u28e4' and r4.plain.strip() == '\u28ff'
                 and styles6 == [('\u28ff\u28e4', 'node.emu'), ('\u28ff' * 3, 'node.sim')]
                 and styles30 == [('\u28ff' * 5, 'node.emu')]
                 and styles_sim == [('\u28ff' * 5, 'node.sim')]
                 and len(b6.plain) <= 14 and len(b30.plain) <= 14
                 and len(lines_narrow) == 3 and len(lines_wide) == 3
                 and 'RENODE + SIM' in lines_wide[2].plain
                 and isinstance(renodes.walk_renodes(os.getpid()), int),
                 (r1.plain, r2.plain, r4.plain, styles6, styles30, b6.plain, b30.plain))

    # HoverWarmer starts no Renode on EMU hover; non-world rows release kept worlds.
    import threading
    import time
    import types
    from terminal import menu_hover
    from terminal.ui import worlds

    class _World:
        def __init__(self):
            self.closed = False

        def alive(self):
            return not self.closed

        def close(self):
            self.closed = True

    worlds.let_go()
    emu_args = types.SimpleNamespace(port='emulator://', simulated=False)
    menu_hover.craft_flight('quad', emu_args)
    no_emu_hover = worlds.take('quad', ('machine.aircraft.quad', 'terminal.views.quad.flight', 4, 'emulator://')) is None
    kept_quad = worlds.keep('quad', 1, _World)
    warmer = menu_hover.HoverWarmer(threading.Event(), emu_args)
    warmer.maybe_start(None, 'session')
    until = time.monotonic() + 2.0
    while not kept_quad.closed and time.monotonic() < until:
        time.sleep(0.01)
    worlds.let_go()
    report.check('EMU hover starts no Renode flight, and hovering a board row lets any kept world go',
                 no_emu_hover and kept_quad.closed, (no_emu_hover, kept_quad.closed))


def test_the_signal_path_diagram_and_threadripper_full_emu(report):
    """Boxed 3D signal-path schematic (`terminal.menu_diagram`) and Threadripper 20/20 EMU placement."""
    from machine.process import placed
    from terminal import boards, menu, menu_diagram, menu_nodes, menu_thumbs
    from terminal.ui.marquee import HAS_WIDE

    cases = (('humanoid', 'emulator://', 29, 'emulated'), ('humanoid', 'emulator://', 5, 'emulated'),
             ('humanoid', 'native://', 29, False), ('quad', 'emulator://', 5, 'emulated'),
             ('helicopter', 'emulator://', 5, 'emulated'), ('ornithopter', 'emulator://', 5, 'emulated'),
             ('aerobat', 'emulator://', 5, 'emulated'), ('session', 'emulator://', 5, 'emulated'),
             ('session', 'COM4', 5, True), ('session', 'COM4', 5, 'emulated'), ('atlas', 'emulator://', 5, 'emulated'))
    fast_ok = True
    for name, port, free, board in cases:
        plan = menu_nodes.plan_of(name, port, board=board, free=free, has_renode=True)
        for width in (92, 58):
            rows = menu_diagram.diagram_lines(plan, width, now=1.25, art_h=9, allow_3d=False)
            rows_nh = menu_diagram.diagram_lines(plan, width, now=1.25, include_header=False, art_h=4, allow_3d=False)
            fast_ok = fast_ok and len(rows) == 11 and len(rows_nh) == 5 and all(
                HAS_WIDE(r.plain) is None for r in rows + rows_nh)
        fast_ok = fast_ok and HAS_WIDE(menu_diagram.compact_line(plan, 58, now=1.25).plain) is None

    thumbs_ok = True
    for kind in ('board', 'quad', 'helicopter', 'ornithopter', 'aerobat', 'humanoid', 'atlas'):
        frame = menu_thumbs.warm_sync(kind, 34, 16)
        dots = sum(1 for row in frame for ch in row.plain if 0x2801 <= ord(ch) <= 0x28FF)
        clipped = (any(0x2801 <= ord(ch) <= 0x28FF for ch in frame[0].plain + frame[-1].plain)
                   or any(0x2801 <= ord(r.plain[0]) <= 0x28FF or 0x2801 <= ord(r.plain[-1]) <= 0x28FF for r in frame))
        thumbs_ok = thumbs_ok and (len(frame) == 16 and all(len(r.plain) == 34 for r in frame)
                                   and all(HAS_WIDE(r.plain) is None for r in frame) and dots >= 12 and not clipped)
    menu_thumbs.warm_sync('atlas', 34, 16, steps=menu_thumbs.N_FRAMES)
    smooth_ok = len(menu_thumbs.CACHE[('atlas', 34, 16)]) == menu_thumbs.N_FRAMES
    spin_ok = 'LOADING 3D' in '\n'.join(r.plain for r in menu_diagram.diagram_lines(
        menu_nodes.plan_of('quad', 'emulator://', free=5, has_renode=True), 108, now=0.5, art_h=17, allow_3d=False))

    hum_tr = menu_nodes.plan_of('humanoid', 'emulator://', free=21, has_renode=True)
    hum_desk = menu_nodes.plan_of('humanoid', 'emulator://', free=5, has_renode=True)
    quad_emu = menu_nodes.plan_of('quad', 'emulator://', free=5, has_renode=True)
    sess_hw = menu_nodes.plan_of('session', 'COM4', board=True, free=5, has_renode=True)
    tr_rows = menu_diagram.diagram_lines(hum_tr, 128, now=0.0, art_h=17, allow_3d=True)
    desk_rows = menu_diagram.diagram_lines(hum_desk, 108, now=0.0, art_h=17, allow_3d=True)
    quad_rows = menu_diagram.diagram_lines(quad_emu, 112, now=0.0, art_h=17, allow_3d=True)
    hw_stack = menu_diagram.diagram_lines(sess_hw, 108, now=0.0, art_h=17, allow_3d=True)
    hw_wide = menu_diagram.diagram_lines(sess_hw, 136, now=0.0, art_h=17, allow_3d=True)
    tr_txt = '\n'.join(r.plain for r in tr_rows)
    desk_txt = '\n'.join(r.plain for r in desk_rows)
    quad_txt = '\n'.join(r.plain for r in quad_rows)
    hw_s_txt = '\n'.join(r.plain for r in hw_stack)
    hw_w_txt = '\n'.join(r.plain for r in hw_wide)
    tr_all_emu = ('Terminal (this PC)' in tr_txt and '+ Soft RT FuSta' in tr_txt and 'ISO 25785-1' in tr_txt
                  and 'Hard RT FuSa' in tr_txt and 'ISO 13849' in tr_txt and '20x ARM C-M7' in tr_txt
                  and ' EMU ' in tr_txt and all(b in tr_txt for b in ('LA', 'LL', 'RL', 'RA', 'AX'))
                  and tr_txt.count('>\u2502') == 7
                  and ' SW' not in '\n'.join(r.plain for r in tr_rows[1:18]))
    desk_hybrid = ('HYBRID RS485' in desk_rows[0].plain and ' EMU / SIM ' in desk_rows[1].plain
                   and 'LA' in desk_rows[3].plain and 'RENODE' in desk_rows[3].plain
                   and '1E+3S' in desk_txt and 'SW' in desk_rows[9].plain
                   and any(s.style == 'node.emu' for s in desk_rows[3].spans)
                   and any(s.style == 'node.sim' for s in desk_rows[9].spans))
    quad_ok = ('1kHz AERO + STO' in quad_txt and '4x ARM C-M7' in quad_txt and ' EMU ' in quad_txt
               and quad_txt.count('>\u2502') == 6 and all(n in quad_txt for n in ('FL', 'FR', 'RR', 'RL')))
    hw_ok = all(('Terminal (this PC)' in txt and 'Soft RT FuSta' in txt and 'ISO 25785-1' in txt
                 and 'Hard RT FuSa' in txt and 'ISO 13849' in txt and 'USB-RS485' in txt
                 and ' NAT ' in txt and 'HW' in txt and txt.count('>\u2502') == want_a
                 and any(s.style == 'node.nat' for r in rows for s in r.spans))
                for txt, rows, want_a in ((hw_s_txt, hw_stack, 2), (hw_w_txt, hw_wide, 4)))
    panel = menu.topology_panel(hum_tr, 'HUMANOID', 108, 25, 0.0)
    panel_ok = (panel.box is menu.box.HEAVY and panel.title is not None and 'NODE TOPOLOGY' in str(panel.title)
                and panel.subtitle is not None and 'Terminal' in str(panel.subtitle))
    bz_hyb = menu_nodes.bezel_title(hum_desk, 108, 'HUMANOID')
    bz_hw = menu_nodes.bezel_title(sess_hw, 86, 'SESSION')
    bz_sub = menu_diagram.bezel_subtitle(hum_desk)
    hdr_ok = (all(HAS_WIDE(r.plain) is None for r in (bz_hyb, bz_hw, bz_sub))
              and any(s.style == 'chip.emu' for s in bz_hyb.spans)
              and any(s.style == 'chip.nat' for s in bz_hw.spans)
              and any(s.style == 'chip.live' for s in bz_hw.spans))
    report.check('PC -> Soft RT FuSta -> Hard RT FuSa RS485 fan-out, spinner fallback, and 3D thumbs pass',
                 fast_ok and thumbs_ok and smooth_ok and spin_ok and tr_all_emu and desk_hybrid and quad_ok
                 and hw_ok and panel_ok and hdr_ok,
                 (fast_ok, thumbs_ok, smooth_ok, spin_ok, tr_all_emu, desk_hybrid, quad_ok, hw_ok, panel_ok, hdr_ok))

    # 32-core Threadripper (4x8 CCD, 8x4 CCX) keeps >=20 free cores with body+UI+Ahead -> 5/5 EMU.
    tr_full = []
    for groups in ([range(i * 8, (i + 1) * 8) for i in range(4)],
                   [range(i * 4, (i + 1) * 4) for i in range(8)]):
        found = [(0, 3 << (2 * k)) for k in range(32)]
        caches = [sum(found[k][1] for k in grp) for grp in groups]
        own, fast = placed.apart(found)
        body_mask = placed.chosen(caches, own, lambda _g: True, fast)
        body_cache = next(c for c in caches if (c & own) == body_mask)
        rest = placed.left(caches, own, lambda g: g == body_cache)
        claimed: set[int] = set()
        for _ in range(3):
            mk = placed.core(found, caches, rest, lambda mask: mask not in claimed)
            if mk:
                claimed.add(mk)
        free = 0
        while True:
            mk = placed.core(found, caches, rest, lambda mask: mask not in claimed)
            if not mk:
                break
            claimed.add(mk)
            free += 1
        tr_full.append((free, len(boards.granted(free))))
    report.check('32-core Threadripper holds >=20 free cores -> 20/20 EMU',
                 all(free >= 20 and buses == 5 for free, buses in tr_full), str(tr_full))
    import subprocess
    import sys as _sys
    from machine.process import aside
    s_a, s_b = object(), object()
    env_a, env_b = aside.shared_env(s_a), aside.shared_env(s_b)
    shared = int((env_a or {}).get(placed.ASIDE, '0'), 16)
    try:
        cmd = 'import sys; from machine.process import aside, placed; o, a = aside._place_aside(); print(int(o), int(a), f"{placed.now():x}", flush=True); sys.stdin.read()'
        env = dict(os.environ, PYTHONPATH=os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                   **{placed.ASIDE: '%x' % shared}) if shared else None
        with subprocess.Popen([_sys.executable, '-X', 'utf8', '-c', cmd],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env) as ch:
            said_s = ch.stdout.readline() if ch.stdout is not None else ''
            ch.communicate('')
    finally:
        aside.release_shared(s_a)
        aside.release_shared(s_b)
    ok_s, alone_s, now_s = ([int(x, 16 if i == 2 else 10) for i, x in enumerate(said_s.split())] + [0, 0, 0])[:3]
    report.check('sibling Aside helpers share one helper core and release cleanly',
                 not shared or (env_a == env_b and aside.CLAIMED[1] is None and not placed.taken(shared, 'core')
                                and ok_s and not alone_s and (now_s & shared == now_s) and now_s != 0),
                 '%x (%s %s %x)' % (shared, ok_s, alone_s, now_s))


def test_l_tier_parity_across_nat_sim_and_standin(report):
    """Pressing L keeps NAT cobalt HW, SIM yellow SIL, EMU cyan Renode, and STAND-IN grey everywhere."""
    from terminal import menu_diagram, menu_nodes
    from terminal.ui.marquee import HAS_WIDE

    hum_nat_nb = menu_nodes.plan_of('humanoid', 'COM4', board='emulated', free=5, has_renode=True)
    hum_nat_pr = menu_nodes.plan_of('humanoid', 'COM4', board=None, free=5, has_renode=True)
    hum_sim = menu_nodes.plan_of('humanoid', 'native://', board=True, free=5, has_renode=True)
    hum_stand = menu_nodes.plan_of('humanoid', 'native://', simulated=True, board=False, free=5, has_renode=True)
    quad_nat = menu_nodes.plan_of('quad', 'COM4', board='emulated', free=5, has_renode=True)
    sess_nb = menu_nodes.plan_of('session', 'COM4', board='emulated', free=5, has_renode=True)

    nat_rows = menu_diagram.diagram_lines(hum_nat_nb, 108, now=0.0, art_h=17, allow_3d=False)
    nat_compact = menu_diagram.diagram_lines(hum_nat_nb, 58, now=0.0, include_header=False, art_h=4, allow_3d=False)
    sim_rows = menu_diagram.diagram_lines(hum_sim, 108, now=0.0, art_h=17, allow_3d=False)
    nat_txt = '\n'.join(r.plain for r in nat_rows)
    sim_txt = '\n'.join(r.plain for r in sim_rows)

    bz_nb = menu_nodes.bezel_title(hum_nat_nb, 108, 'HUMANOID')
    bz_pr = menu_nodes.bezel_title(hum_nat_pr, 108, 'HUMANOID')
    bz_sim = menu_nodes.bezel_title(hum_sim, 108, 'HUMANOID')
    bz_stand = menu_nodes.bezel_title(hum_stand, 108, 'HUMANOID')
    sub_nb = menu_diagram.bezel_subtitle(hum_nat_nb)
    sub_pr = menu_diagram.bezel_subtitle(hum_nat_pr)
    sub_stand = menu_diagram.bezel_subtitle(hum_stand)

    nat_ok = ((hum_nat_nb.nat, hum_nat_nb.sim, quad_nat.nat, sess_nb.nat) == (20, 0, 4, 1)
              and 'USB-RS485' in nat_txt and 'NATIVE SIL' in sim_txt
              and ' SW' not in '\n'.join(r.plain for r in nat_rows[1:18])
              and ' SW' not in '\n'.join(r.plain for r in nat_compact[:4])
              and all(b in nat_txt for b in ('LA', 'LL', 'RL', 'RA', 'AX'))
              and any(s.style == 'node.nat' for r in nat_rows[1:18] for s in r.spans)
              and not any(s.style == 'node.sim' for r in nat_rows[1:18] for s in r.spans)
              and menu_nodes.row_rack(hum_nat_nb).spans[0].style == 'node.nat'
              and menu_nodes.band_rack(sess_nb).spans[1].style == 'node.nat.bar')
    bezel_ok = (all(HAS_WIDE(t.plain) is None for t in (bz_nb, bz_pr, bz_sim, bz_stand, sub_nb, sub_pr, sub_stand))
                and any(s.style == 'chip.nat' for s in bz_nb.spans)
                and not any(s.style == 'chip.sim' for s in bz_nb.spans)
                and 'NO BOARD' in bz_nb.plain and 'NO BOARD' not in bz_pr.plain
                and '20 HW (NO BOARD)' in sub_nb.plain and '20 HW ->' in sub_pr.plain
                and any(s.style == 'chip.sim' for s in bz_sim.spans)
                and any(s.style == 'chip.stand' for s in bz_stand.spans)
                and 'STAND-IN' in sub_stand.plain)
    from terminal import compiling, menu
    compiling.note('board', 'X')
    try:
        comp_rows, _cp, _cn = menu.roster_rows(0, 'emulator://', now=0.0)
    finally:
        compiling.done('board')
    comp_ok = menu_nodes.METER_ONE in comp_rows[1].plain.split('COMPILING')[0]
    report.check('L -> NAT keeps cobalt HW across masthead, rows, bezels, and all nodes',
                 nat_ok and bezel_ok and comp_ok, (nat_ok, bezel_ok, comp_ok))


ROSTER = (test_the_tier_is_kept_and_stepped, test_the_band_lights_the_tier,
          test_the_front_page_node_plan_and_graphics, test_the_signal_path_diagram_and_threadripper_full_emu,
          test_l_tier_parity_across_nat_sim_and_standin)


def main(argv=None):
    """Every test, or those the command line's words name (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
