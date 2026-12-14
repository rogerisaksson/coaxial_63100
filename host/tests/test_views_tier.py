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
        tag = menu_link.tag_of(port, simulated)
        return [tag.plain[s.start:s.end].strip() for s in tag.spans if s.style != 'bar.dim']
    try:
        lights = [lit('native://', True), lit('emulator://', True), lit('COM4', True),
                  lit('COM4', 'emulated'), lit('native://', False, simulated=True)]
    finally:
        menu_link.BROKER.clear()
        menu_link.BROKER.update(real)
    report.check('the front page\'s L moves the pages, l and L alike', moved == [True, True], str(moved))
    report.check('the masthead lights the pages\' tier: SIM native, EMU Renode, NAT a board\'s port '
                 'answered or not; on the stand-in none, STAND-IN',
                 lights == [['SIM'], ['EMU', 'RENODE 0'], ['NAT'], ['NAT'], ['STAND-IN']], str(lights))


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


ROSTER = (test_the_tier_is_kept_and_stepped, test_the_band_lights_the_tier)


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
