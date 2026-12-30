"""The 700 class helicopter's prints, each stood on its bed, and how far what hangs over reaches.

    stood()                  # {a print's name: its `craft_prints.Print`}
    wrong()                  # [what is wrong with any of them], a line each: every craft's rules (`craft_prints`)

Every corner up a print is broken, none asks for a support, each is of one filament and fits a common printer.
"""
import functools

from machine.aircraft.heli_form import form
from tools.render import craft_prints, heli_hoods, heli_wings

#: The filaments printed (materials.toml) and what each is sold as: the frame's, the soft parts', the hull's, the ring's, the panes'.
PRINTED = {'paht_cf': 'PAHT-CF, black', 'tpu_68d': 'TPU 68D, grey', 'asa': 'ASA, grey', 'petg': 'PETG, orange', 'pei_1010': 'PEI 1010, clear'}
#: What is up as a print stands on its bed. The sides, the fin and the tray lie on their broad side; what is a profile stood out stands on it.
RIGHT, LEFT, UP, DOWN = (1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, -1.0, 0.0)
AHEAD, AFT = (0.0, 0.0, 1.0), (0.0, 0.0, -1.0)
STOOD = {'side R': RIGHT, 'side L': LEFT, 'fin': RIGHT, **{'bridge %d' % k: UP for k in range(2)}, 'plug clip': LEFT, 'hose clip': AHEAD, 'board ring': UP, 'board pads': UP, **{'board claw %d' % k: UP for k in range(4)}, 'tray': AHEAD, 'controller strap': AHEAD, 'bearing block': UP, 'servo crown': UP, 'tail servo seat': RIGHT, 'belt guide': AHEAD,
         'boom clamp 0': AHEAD, 'boom clamp 1': AHEAD, 'bow 0': AHEAD, 'bow 1': AHEAD, 'tail cowl': (0.0, form.BOOM.slope, -1.0), 'tail lid': RIGHT, 'boom damper': UP, 'yoke R': UP, 'yoke L': UP,
         'hood strip R': UP, 'hood strip L': UP, 'hood liner': (0.0, -form.BOOM.slope, 1.0), 'hood pads': AHEAD, 'eye mount': AHEAD, 'eye ring': AHEAD, 'eye tray': RIGHT, 'eye cradle': AFT, 'eye mask': AFT,
         'bubble': AFT, 'mouth ring': AHEAD, 'hood': AHEAD, 'wing R': heli_wings.flat(1.0), 'wing L': heli_wings.flat(-1.0), 'wing shoe R': AHEAD, 'wing shoe L': AHEAD, 'hood post': AHEAD, 'hood strip back': heli_hoods.back_way()}


def way(name):
    """What is up as the part `name` stands on its bed."""
    from tools.render import heli_shells
    return tuple(float(v) for v in (heli_shells.way(name) if name in heli_shells.PANES else heli_shells.scoop_way(name) if name in heli_shells.SCOOPS else STOOD[name]))


@functools.cache
def stood():
    """{a print's name: its `craft_prints.Print`}, its corners broken: one a body."""
    from tools.render import heli_solids
    return {one: craft_prints.broken('heli700', one, solid, part.of, way(name)) for name, part in heli_solids.solids().items() if part.of in PRINTED
            for one, solid in craft_prints.apart(name, part.solid).items()}


def wrong():
    """[a line]: what is wrong with any of its prints."""
    return craft_prints.wrong('heli700', stood(), PRINTED)
