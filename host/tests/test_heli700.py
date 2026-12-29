#!/usr/bin/env python3
"""The 700 class helicopter's form and CAD solids: its drive line, prints, room, balance, strength.

The form's numbers (`machine.aircraft.heli700.form`), the canopy's skin (`tools.render.heli_canopy`) and the sides' outline under their loads
(`heli_plate.carries`) are held on any machine; the solids (`heli_solids`, `heli_prints`) where CadQuery is laid."""
import importlib.util
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from tools.dev.focus import chosen
from structure_kit import Report
from machine.aircraft.heli700 import form
from tools.dev.suites_views import CAD
from tools.render import heli_canopy, heli_drive, heli_plate, prints

#: The parts that touch as they are to, and share the kernel's sliver of it: the belt on its pulley and between its rollers, mm3.
TOUCHING, SLIVER_MM3 = {('belt', 'pulley'), ('belt', 'belt rollers')}, 150.0
#: What a machine of the class weighs in the air, kg; how far ahead of the mast or behind it it may balance, mm; the least room the swashplate
#: keeps over the frame and off the canopy through its travel, mm.
WEIGHS_KG, BALANCED_MM, OVER_MM, OFF_MM = (4.6, 5.3), 8.0, 8.0, 3.0


def _solid(r):
    """Whether the solids are built here, a skip said where the kernel is not laid."""
    laid = importlib.util.find_spec(CAD) is not None
    if not laid:
        r.skip('the solids', 'no wheel of %s for this machine' % CAD)
    return laid


def test_the_drive_stands_in_one_line(r):
    """From the ground up each part of the mast's axis starts over the one before, and the gear's teeth mesh and mount."""
    line = (form.BOARD, form.MOTOR, form.GEAR, form.PULLEY, form.BEARING)
    feet, tops = [part.foot for part in line], [part.top for part in line]
    r.check('board, motor, gear, pulley and bearing stand over one another', all(top <= foot for top, foot in zip(tops, feet[1:])), list(zip(feet, tops)))
    r.check("the heatsink and the laminate lie in the board's height", form.SINK.foot == form.BOARD.foot and form.SINK.top < form.LAMINATE.foot
            and form.LAMINATE.top < form.BOARD.top, (form.SINK, form.LAMINATE))
    r.check('the swashplate turns between the bearing and the head', form.BEARING.top < form.SWASH.y - form.SWASH.half < form.SWASH.y + form.SWASH.half < form.DISC)
    r.check('the pulley is broader than the boom and the rollers lead the belt into that', form.PULLEY.r > form.BOOM.r > form.ROLLERS.out - form.ROLLERS.r
            and -form.ROLLERS.back > form.BOOM.root, (form.PULLEY.r, form.ROLLERS))
    teeth = form.GEARS
    r.check("a stage's planets fill its ring and stand evenly round it", all(sun + 2 * planet == teeth.ring and (sun + teeth.ring) % teeth.planets == 0
                                                                            for sun, planet in teeth.stages), teeth)
    down, tail = heli_drive.turned()
    r.check("the form's ratio is its teeth's", abs(down - form.MAIN_GEAR) < 5e-3, (round(down, 4), round(tail, 3)))
    asked = 1e3 * form.BELT.pitch * form.BELT.teeth
    r.check('the tail stands where a belt sold by the metre of its teeth is tight', abs(heli_drive.belt_long() - asked) < 0.5, (heli_drive.belt_long(), asked))


def test_the_canopy_prints_with_no_support(r):
    """Each of the canopy's three prints leans no more than 45 degrees off upright, starts on the bed or beside what is laid, and fits it."""
    for name, faces, up in heli_canopy.pieces():
        lean, (begun, _at) = float(heli_canopy.hangs(faces, up).max()), heli_canopy.edges(faces, up)
        size = np.ptp(faces.reshape(-1, 3), axis=0)
        r.check('the %s leans under 45 deg' % name, lean < 45.0 and (begun < 45.0).all(), 'skin %.1f, edges %.1f deg' % (lean, max(begun, default=0.0)))
        r.check('the %s fits the printer' % name, max(size[:2]) < prints.PLATE_M and size[2] < prints.TALL_M, np.round(1e3 * size))


def test_the_sides_carry_their_loads(r):
    """The outline as it is laid, solved anew: every load, a hard landing and the hardest pitch among them, SAFE times over or more."""
    carries = heli_plate.carries(heli_plate.outline())
    r.check('a side carries each of its loads %g times over' % heli_plate.SAFE, min(carries.values()) >= heli_plate.SAFE,
            ', '.join('%s %.1f' % row for row in carries.items()))
    ring = np.array(heli_plate.outline()[0])
    size = np.ptp(ring, axis=0) / 1e3
    r.check('a side lies on the printer', max(size) < prints.PLATE_M - 2.0 * prints.AIR_M, np.round(1e3 * size, 1))
    r.check('and stands on two legs either side of the board', ring[ring[:, 1] < 1e3 * form.BOARD.foot][:, 0].min() < -1e3 * form.BOARD.r
            and ring[ring[:, 1] < 1e3 * form.BOARD.foot][:, 0].max() > 1e3 * form.BOARD.r
            and not (np.hypot(ring[:, 0], 0.0)[ring[:, 1] < 1e3 * form.BOARD.top] < 1e3 * form.BOARD.r).any())


def test_every_part_has_its_room(r):
    """No two parts in one another, none through the canopy, the swashplate and its rods clear through all their travel."""
    if not _solid(r):
        return
    from tools.render import heli_solids
    shared = {tuple(sorted((a, b))): mm3 for a, b, mm3 in heli_solids.crossed()}
    r.check('no two parts stand in one another', set(shared) <= {tuple(sorted(pair)) for pair in TOUCHING} and max(shared.values(), default=0.0) < SLIVER_MM3, shared)
    r.check("no part comes within a millimetre of the canopy's skin", not heli_solids.poking(), heli_solids.poking())
    stands = heli_solids.swung()
    over, off = (min(row[k] for row in stands) for k in (3, 4))
    r.check('the swashplate clears the frame through its travel', over > OVER_MM, '%.1f mm' % over)
    r.check('the swashplate and its rods clear the canopy through it', off > OFF_MM, '%.1f mm' % off)


def test_the_whole_balances_under_its_mast(r):
    if not _solid(r):
        return
    from tools.render import heli_solids
    kg, middle, inertia = heli_solids.balanced(heli_solids.weighed())
    r.check('the helicopter weighs what its class does', WEIGHS_KG[0] < kg < WEIGHS_KG[1], '%.2f kg' % kg)
    r.check('and balances under its mast', abs(1e3 * middle[2]) < BALANCED_MM and abs(1e3 * middle[0]) < 1.0, np.round(1e3 * middle, 1))
    turns = np.linalg.eigvalsh(inertia)
    r.check("the inertia is a body's", turns[0] > 0.0 and turns[0] + turns[1] > turns[2], np.round(turns, 4))


def test_every_print_stands_with_no_support(r):
    """Each print of the frame and the canopy on its bed: within the printer, nothing hung over broader than a print bridges."""
    if not _solid(r):
        return
    from tools.render import heli_prints
    stood = heli_prints.stood()
    sizes = {name: np.ptp(faces.reshape(-1, 3), axis=0) / 1e3 for name, (faces, _kg) in stood.items()}
    r.check('each print fits the printer', all(max(size[:2]) < prints.PLATE_M and size[2] < prints.TALL_M for size in sizes.values()),
            ', '.join('%s %.0f x %.0f x %.0f' % (name, *(1e3 * size)) for name, size in sizes.items()))
    broad = {name: heli_prints.overhung(faces) for name, (faces, _kg) in stood.items()}
    r.check('none asks for a support', max(broad.values()) <= heli_prints.BRIDGED, ', '.join('%s %.1f' % row for row in broad.items()))


ROSTER = [test_the_drive_stands_in_one_line, test_the_canopy_prints_with_no_support, test_the_sides_carry_their_loads,
          test_every_part_has_its_room, test_the_whole_balances_under_its_mast, test_every_print_stands_with_no_support]


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    r = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(r)
    print('\n%d passed, %d failed, %d skipped' % (r.passed, r.failed, r.skipped))
    return 1 if r.failed else 0


if __name__ == '__main__':
    sys.exit(main())
