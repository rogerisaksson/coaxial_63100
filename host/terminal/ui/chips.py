"""The chips of a page's band: SIM EMU NAT, LIVE, the stand-in's and a machine's."""
from rich.text import Text

from coaxial.comm import broker
from machine.rig.links import NATIVE_URL
from terminal.ui.renodes import label


def live(count):
    """The green LIVE chip, with the sessions on the port when known."""
    label = (' LIVE %d SESSION%s ' % (count, '' if count == 1 else 'S')
             if count else ' LIVE ')
    return Text(label, style='chip.live')


def chip(origin):
    """The meaning tag: SIM EMU NAT with the page's own lit (`terminal.tier`) - yellow the
    firmware's C on this host, teal its image on Renode, blue the board itself, green LIVE and its
    sessions after it -; none lit and STAND-IN on the stand-in; violet VIRTUAL and amber DYNAMIC
    for machines; grey TREE for the code itself, no board. Never restyled."""
    if origin.kind == 'emulator':
        return modes(mode_of(origin.port))
    if origin.kind == 'virtual':
        return VIRTUAL_CHIP
    if origin.kind == 'dynamic':
        return DYNAMIC_CHIP
    if origin.kind == 'tree':
        return TREE_CHIP
    if origin.real:
        return Text.assemble(modes('NAT'), live(broker.clients() or 0))
    return Text.assemble(modes(None), STAND_IN_CHIP)

#: The tiers the band names (`terminal.tier.TIERS`), the page's own in its chip's colours: the
#: firmware's C on this host, its image on Renode, the board itself.
MODES = (('SIM', 'chip.sim'), ('EMU', 'chip.emu'), ('NAT', 'chip.nat'))


def modes(lit, live=True):
    """SIM EMU NAT, `lit` in its chip's colours and the others the band's dim; None lights none. EMU lit and `live`,
    the Renodes this terminal runs now beside it (`terminal.ui.renodes`): RENODE 4 on the quad's page, 1 on a board's,
    a braille spinner till counted; the front page passes `live=False` and draws its planned node rack instead."""
    out = Text.assemble(*[(' %s ' % name, style if name == lit else 'bar.dim') for name, style in MODES])
    if lit == 'EMU' and live:
        out.append(' %s ' % label(), style='chip.emu')
    return out


def mode_of(port):
    """The tier an emulated board's port runs it in: SIM on native://, else EMU."""
    return 'SIM' if str(port).startswith(NATIVE_URL) else 'EMU'


#: The stand-in's chip (`coaxial.simulated`): no firmware at all, none of the tiers.
STAND_IN_CHIP = Text(' STAND-IN ', style='chip.stand')

#: Virtual actuators' chip (machine.rig.virtual): no board, nothing simulated.
VIRTUAL_CHIP = Text(' VIRTUAL ', style='chip.virtual')

#: A body with mass's chip (machine.world.physics): no board, the physics simulated.
DYNAMIC_CHIP = Text(' DYNAMIC ', style='chip.dynamic')

#: The code's own chip (terminal/views/show_atlas.py): no board, the tree as it stands.
TREE_CHIP = Text(' TREE ', style='chip.tree')
