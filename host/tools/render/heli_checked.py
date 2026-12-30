#!/usr/bin/env python3
"""The 700 class helicopter's solids looked over: what crosses, hangs over, rubs or is not joined.

    python -X utf8 tools/render/heli_checked.py        # each fault a line; none, nothing
    faults()                                           # [a line each]

What stands in another as it is to is told in MEANT, with why. The rest is asked of the CAD's kernel wherever two parts' faces cross (`crossings`), of the prints as they
stand on their beds (`heli_prints`), of the linkage through all its travel (`heli_solids.swung`), of the leads' lines (`heli_leads`, `banded`) and of their ends
(`heli_wired.loose`).
"""
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import background  # noqa: E402
from tools.render import crossings, heli_prints, heli_solids, heli_wired, prints, cad_shapes as hs  # noqa: E402

#: What stands in what as it is to, by the kinds of the two parts.
ENDS, WORN, PRESSED, SOFT = "a lead's end in what it is plugged or soldered to", 'a boot on its lug, a lug on its lead', 'pressed together', 'a soft part pressed as it holds'
MEANT = {
    **{(lead, end): ENDS for lead, ends in {
        'link plus': ('pack L', 'link plug', 'lugs', 'hose', 'hose deep', 'hose pipes', 'boot plus'), 'link minus': ('pack R', 'link plug', 'lugs', 'hose', 'hose deep', 'hose pipes', 'boot minus'),
        'link series': ('pack R', 'pack L'), 'phase leads': ('lugs', 'boot yellow', 'boot green', 'boot blue', 'motor'), 'fed plus': ('link plug', 'servo supply'),
        'fed minus': ('link plug', 'servo supply'), 'servo leads': ('servo', 'tail servo', 'servo supply', 'box plug', 'box case'), 'eye lead': ('eye base', 'box case', 'box plug'),
        'bus yellow': ('board plugs', 'box plug', 'box mask'), 'bus brown': ('board plugs', 'box plug', 'box mask'), 'aerials': ('box case',)}.items() for end in ends},
    **{('lugs', 'boot ' + ink): WORN for ink in ('plus', 'minus', 'yellow', 'green', 'blue')}, **{('board', 'boot ' + ink): WORN for ink in ('plus', 'minus', 'yellow', 'green', 'blue')},
    ('boot plus', 'boot minus'): 'two soft boots side by side', ('bus yellow', 'bus brown'): 'a pair wound tight', ('box case', 'box plug'): 'the sockets in their box',
    ('board terminals', 'board capacitors'): 'as the board is drawn', ('belt', 'pulley'): PRESSED, ('belt', 'belt rollers'): PRESSED, ('belt', 'tail pulley'): PRESSED,
    ('hood', 'hood liner'): SOFT, ('bubble', 'hood pads'): SOFT}
#: The least room the swashplate keeps over the frame, and it, its horns and its rods off the canopy's edge, through all their travel, mm; the least a lead keeps off a part it does not go
#: into, and the tightest it is bent, of its radius.
OVER_MM, OFF_MM, LED_MM, BENT = 8.0, 1.5, 0.2, 2.5
#: How coarse a solid is drawn to be tried, mm and rad: what crosses so is asked of the kernel.
COARSE = 0.4


def crossing():
    """What stands in what and is not to."""
    from tools.render import cad
    fine = cad.FINE, cad.ANGLE
    cad.FINE, cad.ANGLE = COARSE, COARSE
    try:
        bodies = {name: [crossings.Body(hs.MM * cad.told(body), lambda body=body: body) for body in hs.bodies(part.solid)] for name, part in heli_solids.solids().items()}
    finally:
        cad.FINE, cad.ANGLE = fine
    return ['%s stands in %s: %.1f mm3' % (hit.one, hit.other, hit.mm3) for hit in crossings.found(bodies, MEANT)]


def hanging():
    """Which prints ask for a support, or for a larger printer."""
    out = []
    for name, (faces, _kg) in heli_prints.stood().items():
        size, broad = [float(v) for v in (faces.reshape(-1, 3).max(0) - faces.reshape(-1, 3).min(0))], heli_prints.overhung(faces)
        if broad > heli_prints.BRIDGED:
            out.append('%s hangs over %.1f mm broad on its bed' % (name, broad))
        if max(size[:2]) > hs.MM * prints.PLATE_M or size[2] > hs.MM * prints.TALL_M:
            out.append('%s is %.0f x %.0f x %.0f mm, more than the printer has' % (name, *size))
    return out


def rubbing():
    """Where the linkage comes too near what stands still."""
    stands = heli_solids.swung()
    over, off = (min(row[k] for row in stands) for k in (3, 4))
    return (['the swashplate comes within %.1f mm of the frame' % over] * (over < OVER_MM)
            + ["the swashplate, its horns or its rods come within %.1f mm of the canopy's edge" % off] * (off < OFF_MM))


def led():
    """The leads that are not joined, not clear or bent too tight."""
    from tools.render import banded, heli_leads
    rows = banded.told(heli_leads.room(), heli_leads.bands())
    return (heli_wired.loose() + ['the lead %s comes within %.2f mm of %s' % (row.name, row.room, row.to) for row in rows if row.room < LED_MM]
            + ['the lead %s goes into %s by %.2f mm' % (row.name, row.lead, -row.near) for row in rows if row.near < -LED_MM]
            + ['the lead %s is bent to %.1f of its radius' % (row.name, row.bend) for row in rows if row.bend < BENT])


def faults():
    """[what is wrong with the helicopter as it is drawn], a line each."""
    return crossing() + hanging() + rubbing() + led()


def main():
    background.guarded(heli_solids.HELD_GB, alone=True)
    got = faults()
    print('\n'.join(got) if got else 'nothing stands in another, hangs over, rubs or is loose')
    return int(bool(got))


if __name__ == '__main__':
    sys.exit(main())
