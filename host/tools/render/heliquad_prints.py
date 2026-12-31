#!/usr/bin/env python3
"""The heliquad's prints: each of one filament, stood its way up, none asking for a support.

    python -X utf8 tools/render/heliquad_prints.py --step FOLDER     # a STEP file a print, its filament in its name
    prints = heliquad_prints.stood()                                 # {a print's name: its `craft_prints.Print`}
    lines = heliquad_prints.wrong()                                  # what is wrong with any of them, a line each

Every corner up a print is broken (`eased`), what is written here as what is judged; the page draws them as they are laid. Another colour is a print of its own that is glued on; only the fins have two, the second in their first two layers and their last two (`heliquad_hull.fins`): it is
changed at the first layer's end and before the last, never amid a print. What a part's name begins with says which way it stands: a barrel on its plate, a hull's section on its
cut, a scoop on its raked mouth, a grille on its outside, a clamp on its outer face, a flat part lying, a bow on its side.
"""
import argparse
import functools
import math
import os
import re
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.aircraft import heliquad_form as form  # noqa: E402
from tools.render import craft_inks as inks, craft_prints, heliquad_scoops, scooped  # noqa: E402

#: What each filament is sold as, by its ink's name.
FILAMENTS = {name: sold for name, (_ink, sold) in inks.FILAMENT.items()}
#: Which way is up as a print stands on its bed, by how the craft has it.
AHEAD, AFT, UP, RIGHT, LEFT = (0.0, 0.0, 1.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), (-1.0, 0.0, 0.0)
#: ... a scoop on its raked mouth.
MOUTH = tuple(-v for v in scooped.bitten(heliquad_scoops.BITE))
#: Every print by what its name begins with: (its filament, `craft_inks.FILAMENT`'s name for it; which way it stands).
STANDS = {'canopy': ('hull', AHEAD), 'canopy 3': ('hull', AFT), 'canopy sleeve': ('hull', AHEAD), 'tub nose 0': ('printed', AHEAD), 'tub nose 1': ('printed', AFT), 'tub tail': ('printed', AFT), 'tub sleeve': ('printed', AHEAD),
          'barrel ahead': ('printed', AFT), 'barrel aft': ('printed', AHEAD), 'hatch': ('printed', UP), 'outer plate ahead': ('printed', AHEAD), 'outer plate aft': ('printed', AFT),
          'servo plate': ('printed', AHEAD), 'eye plate': ('printed', AHEAD), 'eye tray': ('printed', RIGHT), 'eye cradle': ('printed', AFT), 'eye mask': ('printed', AFT), 'rod guides': ('printed', RIGHT), 'dome': ('clear', AHEAD),
          'bezel': ('mark', AHEAD), 'mouth': ('mark', AHEAD), 'scoop': ('printed', MOUTH), 'pack scoop': ('printed', MOUTH), 'collar': ('printed', UP), 'hooks 0': ('printed', RIGHT), 'hooks 1': ('printed', LEFT), 'hooks 2': ('printed', RIGHT), 'hooks 3': ('printed', LEFT),
          'keepers 0': ('printed', AHEAD), 'keepers 1': ('printed', AFT), 'keepers 2': ('printed', AFT), 'keepers 3': ('printed', AHEAD), 'bow': ('printed', AHEAD), 'plug0': ('printed', RIGHT), 'plug1': ('printed', RIGHT)}
#: How a rotor's stand, by which way its boom goes and which way its shaft leans: its clamp on its outer face, its housing on its socket, that's lid on its inside.
ROTORS = {'clamp ': lambda side, _down: (-side, 0.0, 0.0), 'cowl': lambda side, _down: (side, 0.0, 0.0), 'lid': lambda _side, down: down}


def _standing(name) -> Any:
    """(its filament, which way it stands) of the print `name`: by the longest of STANDS that it begins with."""
    held = [begins for begins in STANDS if name == begins or re.match(re.escape(begins) + r'( |\d)', name)]
    return STANDS[max(held, key=len)] if held else None


def _rotors():
    """{name: (its filament, which way it stands)} of the prints a rotor has one of, and of the grilles."""
    lean, out = math.radians(form.CANT_DEG), {}
    for k, (_name, side, end, _ahead) in enumerate(form.ROTORS):
        down = (0.0, -math.cos(lean), end * math.sin(lean))
        out.update({'%s%d' % (begins, k): ('printed', way(side, down)) for begins, way in ROTORS.items()})
        out['shroud %s' % _name] = 'printed', heliquad_scoops.lid_up(_name)
    return {**out, **{name: ('printed', way) for name, way in heliquad_scoops.grilles_up().items()}}


def _solids():
    """{name: (its solid, its filament, which way it stands)} of all the craft's prints as they are laid."""
    import cadquery as cq
    from tools.render import heliquad_glass, heliquad_hull, heliquad_shells, heliquad_solid
    held = {name: [body.solid() for body in bodies] for name, bodies in heliquad_solid.bodies().items()}
    hulled = ('tub nose', 'tub tail', 'canopy nose', 'canopy tail')
    solids, rotors = heliquad_shells.prints(*(cq.Workplane(obj=held[name][0]) for name in hulled)), _rotors()
    for name, bodies in held.items():
        named = {('%s %d' % (name, k) if len(bodies) > 1 else name): cq.Workplane(obj=body) for k, body in enumerate(bodies)}
        solids.update({one: solid for one, solid in named.items() if (_standing(one) or one in rotors) and name not in hulled})
    told: dict = {name: (solid, *(rotors.get(name) or _standing(name))) for name, solid in solids.items()}
    for k, (points, way) in enumerate(heliquad_glass.drawn('nose')):
        pane = heliquad_glass.pane(points, way)
        told['pane %d' % k] = pane, 'pane', way.toTuple()
    for k, (sheet, flat, _hand) in enumerate(heliquad_hull.finned()):
        told['fin %d' % k] = sheet, 'hull', flat.zDir.toTuple()
    return told


@functools.cache
def stood():
    """{name: Print} of all the craft's prints, their corners broken: the hull's sections, what is glued on them, the frame's, the housings on the booms' ends."""
    return {name: craft_prints.broken('heliquad', name, *row) for name, row in _solids().items()}


def wrong():
    """[a line]: what is wrong with any of the craft's prints."""
    return craft_prints.wrong('heliquad', stood(), FILAMENTS)


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--step', metavar='FOLDER', help='a STEP file a print')
    args = parser.parse_args(argv)
    lines = wrong()
    print('\n'.join(lines) if lines else '%d prints, none asks for a support' % len(stood()))
    if args.step:
        craft_prints.stepped(stood(), FILAMENTS, args.step)
        print(args.step)
    return int(bool(lines))


if __name__ == '__main__':
    sys.exit(main())
