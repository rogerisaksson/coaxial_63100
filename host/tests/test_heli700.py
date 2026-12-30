#!/usr/bin/env python3
"""The 700 class helicopter's form and CAD solids: drive line, prints, room, wiring, balance, strength.

The form's numbers (`machine.aircraft.heli_form.form`), the sides' outline under their loads (`heli_plate.carries`) and what the leads' solver refuses (`banded`) are
held on any machine; the solids (`heli_solids`), all that is looked over in them (`heli_checked`), where CadQuery is laid."""
import importlib.util
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from tools.dev.focus import chosen
from structure_kit import Report
from machine.aircraft.heli_form import form
from tools.dev.suites_views import CAD
from machine.errors import MachineError
from tools.render import banded, heli_damper, heli_drive, heli_plate, prints

#: The head's speeds, governed and boosted, rpm; how far, a share, a swing keeps off what shakes it; where the damper is to swing, Hz: as the frame's third
#: does, that its blades' beat comes nearest (docs/findings/heli700.md).
GOVERNED_RPM, APART, DAMPED_HZ = (2200.0, 2354.0), 1.2, (64.0, 72.0)
#: What a machine of the class weighs in the air with fifteen cells of 5 Ah, kg; how far ahead of the mast or behind it it may balance, mm.
WEIGHS_KG, BALANCED_MM = (5.9, 6.9), 8.0
#: The leads' solver held to broken lines, each a size that comes of a division: a place that is no number, one endlessly far off, a line told in um for mm.
NONE = math.nan
BROKEN = {'a place that is no number': ((0.0, 0.0, 0.0), (NONE, 0.0, 0.0)), 'one endlessly far off': ((0.0, 0.0, 0.0), (math.inf, 0.0, 0.0)),
          'a line told in um': ((0.0, 0.0, 0.0), (6e7, 0.0, 0.0))}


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
    once = [rpm / 60.0 for rpm in GOVERNED_RPM]
    slack, wound = heli_drive.strand_hz(form.BELT.taut), heli_drive.wound_pa()
    r.check("the belt's slack strand swings clear of the rotor's once and twice a turn", APART * once[1] < slack < 2.0 * once[0] / APART, '%.1f Hz' % slack)
    r.check('a pair of small springs holds it taut, their wire within what its steel stands', 0.3 < wound / heli_drive.WIRE_PA < 1.0,
            '%.0f N, %.0f of %.0f MPa' % (heli_drive.sprung_n(), 1e-6 * wound, 1e-6 * heli_drive.WIRE_PA))
    r.check("the boom's damper swings as the frame does with the tail", DAMPED_HZ[0] < heli_damper.damper_hz() < DAMPED_HZ[1], '%.1f Hz' % heli_damper.damper_hz())
    r.check('the tail stands where a belt sold by the metre of its teeth is tight', abs(heli_drive.belt_long() - asked) < 0.5, (heli_drive.belt_long(), asked))


def _refused(run):
    """What `run` is refused by, or None."""
    try:
        run()
    except MachineError as fault:
        return str(fault)
    return None


def test_the_leads_solver_asks_no_memory_for_what_is_broken(r):
    """`banded`: every size that comes of a division is held to a most before any memory is asked for it. A solver fed a step of nought or a place that is no
    number asks all a machine has, and the machine stands."""
    for what, line in BROKEN.items():
        r.check('refused: %s' % what, 'refused' in (_refused(lambda line=line: banded.evened(line)) or ''))
    line = ((0.0, 0.0, 0.0), (30.0, 0.0, 0.0), (60.0, 5.0, 0.0))
    r.check('refused: a step of nought', 'refused' in (_refused(lambda: banded.evened(line, 0.0)) or ''))
    r.check('refused: a room told in um', 'refused' in (_refused(lambda: banded.Room({}, (-64e3,) * 3, (64e3,) * 3)) or ''))
    r.check('a place told twice is one', len(banded.evened((line[0], *line))) == len(banded.evened(line)))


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
    """No part stands in another but as it is stated to (`heli_checked.MEANT`); the swashplate, its horns and its rods clear through all their travel."""
    if not _solid(r):
        return
    from tools.render import heli_checked
    crossing, rubbing = heli_checked.crossing(), heli_checked.rubbing()
    r.check('no two parts stand in one another', not crossing, '; '.join(crossing[:6]))
    r.check('the linkage clears the frame and the canopy through its travel', not rubbing, '; '.join(rubbing))


def test_every_lead_is_joined_and_clear(r):
    """Every terminal has its lead and one net; no lead goes through a part or another, none is bent too tight."""
    if not _solid(r):
        return
    from tools.render import heli_checked, heli_wired
    r.check('every lead ends in its terminal, every terminal has one', not heli_wired.loose(), heli_wired.loose())
    led = heli_checked.led()
    r.check('every lead lies clear of all it does not go into', not led, '; '.join(led[:6]))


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
    """Each print on its bed, its corners broken: within the printer, nothing hung over broader than a print bridges, no corner sharp (`craft_prints`)."""
    if not _solid(r):
        return
    from tools.render import heli_prints
    wrong = heli_prints.wrong()
    r.check('each print fits the printer, none asks for a support or has a sharp corner', not wrong, '; '.join(wrong[:6]))


ROSTER = [test_the_drive_stands_in_one_line, test_the_leads_solver_asks_no_memory_for_what_is_broken, test_the_sides_carry_their_loads,
          test_every_part_has_its_room, test_every_lead_is_joined_and_clear, test_the_whole_balances_under_its_mast, test_every_print_stands_with_no_support]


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
