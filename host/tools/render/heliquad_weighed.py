#!/usr/bin/env python3
"""What the heliquad weighs and how hard it turns, by its solids and its bought parts' makers.

    python -X utf8 tools/render/heliquad_weighed.py --by 20    # the whole, its middle and its inertia; its twenty heaviest kinds of part
    kg, middle, inertia = heliquad_weighed.weighed()

A module of its own beside the drawing (`heliquad_solid`): a density told anew leaves every kept solid as it is.
"""
import argparse
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.aircraft import heliquad_form as form  # noqa: E402
from tools.render import gimbal_eyes, heliquad_knot as knot, heliquad_parts as parts, heliquad_solid  # noqa: E402

#: The densities the pieces are weighed by, kg/m^3: those the library has not (`materials.toml`): a titanium hub with its steel bearings, a moulded plastic and a belt, a box of
#: electronics, a copper cable in its rubber, the trunk's hose with its two 5.3 mm^2 cores and its pair in it, a camera's motors.
DENSITY = {'titanium': 5200.0, 'brass': 8500.0, 'plastic': 1300.0, 'electronics': 1000.0, 'cable': 4000.0, 'hosed': 1300.0, 'motor': 4500.0}
#: ... and by which names that has the rest.
LIBRARY = {'carbon': 'cf_kg_m3', 'print': 'paht_cf_kg_m3', 'aluminium': 'aluminium_kg_m3', 'steel': 'steel_kg_m3'}
#: A print's walls, its floor and its roof, mm - four lines of 0.45 -, and what share of what lies within them is a gyroid's: a lump prints as a hard skin on a light core.
WALLS, FILL = 1.8, 0.20
#: What each piece is weighed as, by its name less its number; a bought one's mass, kg, is its own.
MADE_OF = {'tub': 'skin', 'barrel': 'print', 'hatch': 'print', 'hatch pins': 'steel', 'outer plate': 'print', 'joint screws': 'steel', 'tub screws': 'steel', 'clamp bolts': 'steel', 'hooks': 'print', 'collar': 'print', 'eye plate': 'print',
           'servo plate': 'print', 'canopy': 'skin', 'mouth': 'plastic', 'bezel': 'plastic', 'fins': 'skin', 'fin marks': 'plastic', 'dome': 'plastic', 'panes': 'plastic', 'shroud': 'print', 'scoop': 'print', 'grille': 'print', 'pack scoop': 'print', 'locks': 'steel', 'catches': 'steel', 'eye tray': 'print', 'eye cradle': 'print', 'eye mask': 'print', 'eye screws': 'steel', 'mouth screws': 'steel', 'hook': 'steel', 'stops': 'steel', 'knuckles': 'print',
           'cowl': 'print', 'lid': 'print',
           'pins': 'steel', 'clamped': 'steel', 'roller': 'aluminium', 'arm': 'aluminium', 'spring': 'steel', 'lever': 'aluminium', 'lever pins': 'steel', 'rod ends': 'steel', 'slider': 'steel', 'link': 'steel',
           'shaft': 'steel', 'pulley': 'print', 'hub': 'titanium', 'rod guides': 'print', 'spider': 'aluminium', 'boom': 'carbon', 'rod': 'carbon', 'belt': 'plastic', 'pinion': 'aluminium',
           'bow': 'print', 'skid': 'carbon', 'plug': 'plastic', 'bolts': 'steel', 'grip': 'aluminium', 'bolt': 'steel', 'weights': 'brass', 'clamp': 'print', 'keepers': 'print',
           'rods': 'aluminium', 'magnet cap': 'aluminium', 'magnet': 'steel', 'motor screws': 'steel', 'knot screws': 'steel', 'controller': 'electronics', 'receiver': 'electronics', 'converter': 'electronics', 'connector': 'plastic',
           'hose': 'hosed', 'crosses': 'plastic', 'clips': 'plastic', 'power': 'cable', 'serial': 'cable', 'line': 'cable', 'throttle': 'cable', 'aerials': 'cable',
           'pin': 'steel', 'lug': 'steel', 'screw': 'steel', 'boot': 'plastic', 'phase': 'cable'}


def _heavy():
    """{a material's name: its density, kg/m^3}: DENSITY's and the library's, and the hull's skin's, its plastic a lattice between two lines."""
    from machine.body import mechatronics
    from tools.render import heliquad_hull
    mat = mechatronics.materials()
    out = {**DENSITY, **{name: float(mat[key]) for name, key in LIBRARY.items()}}
    return {**out, 'skin': heliquad_hull.cored() * out['print']}


def made_of(name):
    """What the piece `name` is weighed as: by its whole name less its number, else by its first word; None for a bought one."""
    whole = name.rstrip('0123456789')
    return MADE_OF.get(whole) or MADE_OF.get(whole.split(' ')[0])


def sliced(solid):
    """How much plastic is in a print of a CAD `solid`, mm3: its WALLS all round, a gyroid of FILL in what is left; a wall no thicker than two of them is solid."""
    whole, skin = solid.Volume(), solid.Area() * WALLS
    return min(whole, skin + FILL * max(0.0, whole - skin))


def rows():
    """[(a kind of piece, kg, its middle, mm)] of the craft: each made piece its volume's, the motors, the boards, the servos, the blades and the pack
    what the library has them weigh, at their places."""
    from machine.body import mechatronics
    lib, craft = mechatronics.library(), mechatronics.crafts()['heliquad']
    out, heavy, mm3 = [], _heavy(), 1e-9
    for name, held in heliquad_solid.bodies().items():
        made = made_of(name)
        out += [(name.rstrip('0123456789').rstrip(), mm3 * heavy[made] * (sliced(v) if made == 'print' else v.Volume()), v.Center().toTuple()) for v in (body.solid() for body in held)] if made else []
        out += [(name, gimbal_eyes.KG[name] / len(held), body.solid().Center().toTuple()) for body in held] if name in gimbal_eyes.KG else []
    bladed: list[Any] = [(name, v) for name, (solid, _ink) in heliquad_solid.bladed().items() if name in MADE_OF for v in solid.vals()]
    held = sum(mm3 * heavy[MADE_OF[name]] * v.Volume() for name, v in bladed)
    turning = form.BLADES * (held + float(lib['propellers'][craft['rotor']]['blade_kg']))
    servo, board = float(lib['servos'][craft['pitch_servo']]['mass_kg']), float(lib['inverters'][mechatronics.crafts()['shared']['inverter']]['kg'])
    aside = knot.SERVO_X + parts.SPLINED - 0.5 * parts.SERVO[0]
    for _name, side, end, ahead in form.ROTORS:
        out += [('blades', turning, (side * form.HUB_X, form.BOOM_Y + form.DISC, end * form.HUB_Z)), ('servos', servo, (side * aside, knot.SERVO_Y, end * form.HUB_Z)),
                ('motors', float(lib['motors'][craft['motor']]['kg']), (0.0, form.BOOM_Y, form.drive_z(end, ahead, form.BULK[1] + 0.5 * form.CAN_L))),
                ('boards', board, (0.0, form.BOOM_Y, form.drive_z(end, ahead, form.BOARD_Z)))]
    return [*out, ('pack', float(craft['pack_kg']), (0.0, form.PACK_Y, 0.0))]


def weighed(told=None):
    """(kg, its middle m, (ixx, iyy, izz) kg m^2 about it) of the craft, or of the rows `told` (`rows`)."""
    import numpy as np
    told = rows() if told is None else told
    kg, at = np.array([row[1] for row in told]), 1e-3 * np.array([row[2] for row in told])
    middle = kg @ at / kg.sum()
    x, y, z = (at - middle).T
    return float(kg.sum()), middle, (float(kg @ (y * y + z * z)), float(kg @ (x * x + z * z)), float(kg @ (x * x + y * y)))


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--by', type=int, default=0, metavar='N', help='the N heaviest kinds of part')
    args = parser.parse_args(argv)
    told, kinds = rows(), {}
    for kind, kg, _at in told:
        kinds[kind] = kinds.get(kind, 0.0) + kg
    kg, middle, (ixx, iyy, izz) = weighed(told)
    print('%.2f kg, its middle %+.0f mm up and %+.0f ahead; %.3f, %.3f, %.3f kg m^2 about x, y and z' % (kg, 1e3 * middle[1], 1e3 * middle[2], ixx, iyy, izz))
    for kind, much in sorted(kinds.items(), key=lambda row: -row[1])[:args.by]:
        print('%7.0f g  %s' % (1e3 * much, kind))
    return 0


if __name__ == '__main__':
    sys.exit(main())
