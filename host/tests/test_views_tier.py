"""The terminal's tier, SIM, EMU or NAT (`terminal.tier`): kept, stepped by L, lit in its band.

Kept from run to run, stepped by the front page's L, lit in its masthead (`terminal.menu_link.tag_of`)
and in every page's band (`terminal.ui.stage.chip`).
"""
import os
import sys

from tools.dev.focus import chosen
from views_kit import Report


def _counted():
    """The band's Renode count known before a band is read (`terminal.ui.renodes`): a braille spinner till then."""
    import time
    from terminal.ui import renodes
    until = time.monotonic() + 5.0
    while renodes.counted() is None and time.monotonic() < until:
        time.sleep(0.01)


def test_the_tier_is_kept_and_stepped(report):
    """SIM, EMU and NAT (`terminal.tier`): the port each names and back, L's steps through them, a
    first run's SIM, the last run's kept, an unreadable keep SIM's; the front page's L moves the
    pages and the masthead lights where they run."""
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
    report.check('the masthead lights the pages\' tier and draws the graphic node rack, never RENODE 0',
                 lights == [['SIM', '\u25a3'], ['EMU', '\u25c6', '\u25c7' * 5], ['NAT', '\u25c6'],
                            ['NAT', '\u25a3'], ['STAND-IN', '\u25a3']], str(lights))


def test_the_band_lights_the_tier(report):
    """A page's band (`terminal.ui.stage.chip`): LIVE and its sessions on a board, NAT lit before it; SIM EMU
    NAT with the page's own lit, none and STAND-IN on the stand-in; a Live passes the rest on."""
    _counted()
    import types
    from coaxial.comm.session import Origin
    from terminal.ui import stage
    live = stage._Tube(types.SimpleNamespace(console='the console'))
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
    report.check('the band: LIVE with the sessions on the port, NAT lit before it on a board, a Live '
                 'passes the rest on',
                 chips == [' LIVE 1 SESSION ', ' LIVE ', ' SIM  EMU  NAT  LIVE 2 SESSIONS ']
                 and live.console == 'the console', str(chips))
    report.check('and SIM EMU NAT, the page\'s own lit: SIM native, EMU on Renode; none lit and '
                 'STAND-IN on the stand-in',
                 modes == [(' SIM  EMU  NAT  RENODE 0 ', ['EMU', 'RENODE 0']), (' SIM  EMU  NAT ', ['SIM']),
                           (' SIM  EMU  NAT  STAND-IN ', ['STAND-IN'])], str(modes))


def test_the_front_page_node_plan_and_graphics(report):
    """Planned node allocation (`terminal.menu_nodes`) across tiers and core counts: zero Renodes
    launched on the front page, exact EMU/SIM/NAT conservation, fixed row-rack width, and Braille
    quad scaling from a 6-core desk to a 32-core Threadripper."""
    from terminal import loader, menu_nodes
    from terminal.ui import renodes

    pages = [p.NAME for p in loader.pages()]
    conserved = True
    widths_ok = True
    for name in pages:
        for port, sim_flag, board in (('native://', False, True), ('emulator://', False, True),
                                      ('COM4', False, True), ('COM4', False, 'emulated'),
                                      ('native://', True, False)):
            for free, has_renode in ((2, True), (6, True), (12, True), (30, True), (6, False)):
                plan = menu_nodes.plan_of(name, port, sim_flag, board=board, free=free, has_renode=has_renode)
                if plan.emu + plan.sim + plan.nat != plan.total:
                    conserved = False
                for picked in (False, True):
                    if len(menu_nodes.row_rack(plan, picked=picked).plain) != menu_nodes.ROW_CELLS:
                        widths_ok = False
    report.check('every page and tier conserves total boards and keeps fixed 5-cell inline row racks',
                 conserved and widths_ok, (conserved, widths_ok))

    # Board pages on EMU show 1 Renode (never 0); crafts show their boards; humanoid splits by free cores.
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
    report.check('EMU scales Renode vs SIM cover by host free cores; SIM is pure simulated; atlas needs none',
                 (sess_emu.emu, sess_emu.sim, imu_emu.emu, quad_emu.emu, quad_emu.renodes, quad_2c.renodes)
                 == (1, 0, 1, 4, 4, 2)
                 and (hum_6c.emu, hum_6c.sim, hum_12c.emu, hum_12c.sim, hum_30c.emu, hum_30c.sim)
                 == (4, 16, 12, 8, 20, 0)
                 and (hum_sim.emu, hum_sim.sim, hum_nor.emu, hum_nor.sim, atlas_emu.total)
                 == (0, 20, 0, 20, 0),
                 (sess_emu, hum_6c, hum_12c, hum_30c, hum_sim, hum_nor))

    # Colour separation and Threadripper Braille packing in row, band, and footer allocation matrix.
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
    report.check('row, band, and footer racks colour EMU teal vs SIM yellow and pack cleanly on 30+ cores',
                 styles6 == [('\u2836', 'node.emu'), ('\u2836' * 4, 'node.sim')]
                 and styles30 == [('\u2836' * 5, 'node.emu')]
                 and styles_sim == [('\u2836' * 5, 'node.sim')]
                 and len(b6.plain) <= 12 and len(b30.plain) <= 12
                 and len(lines_narrow) == 3 and all(len(ln.plain) <= 44 for ln in lines_narrow)
                 and len(lines_wide) == 3 and 'RENODE + SIM' in lines_wide[2].plain
                 and isinstance(renodes._walk_renodes(os.getpid()), int),
                 (styles6, styles30, b6.plain, b30.plain, [len(ln.plain) for ln in lines_narrow]))

    # HoverWarmer must never start Renode on EMU hover, and moving to a non-world row releases kept worlds.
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
    menu_hover._flight('quad', emu_args)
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


ROSTER = (test_the_tier_is_kept_and_stepped, test_the_band_lights_the_tier,
          test_the_front_page_node_plan_and_graphics)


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
