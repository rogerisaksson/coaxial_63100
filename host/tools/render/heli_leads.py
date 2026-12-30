#!/usr/bin/env python3
"""The 700 class helicopter's leads laid by what they need, as a table.

    python -X utf8 tools/render/heli_leads.py             # each lead as it is laid: its length, its least room, its tightest bend, the lead nearest it
    python -X utf8 tools/render/heli_leads.py --write     # ... laid anew from there (`banded`) and written in lead_rows.py

A lead's ends are its terminals' (`heli_wired.LEADS`); between them it goes by the table's places. Where a part has moved they are laid anew from where they were; a
new lead is begun by a few places written there by hand, on the right side of all it passes.
"""
import argparse
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.aircraft.heli_form import form  # noqa: E402
from tools.dev import background  # noqa: E402
from tools.render import banded, heli_solids, heli_wired  # noqa: E402

#: The box the leads run in, mm.
LOW, HIGH = (-64.0, 24.0, -64.0), (64.0, 200.0, 192.0)
#: What of the wiring stands itself, and is no lead or what one lies in.
STANDS = ('link plug', 'servo supply', *(name for name in heli_wired.PARTS if name.startswith('box ')))
#: Every how many of a line's places is told in the table, between the first and the last, that say which way it leaves its ends.
EVERY = 2
PATH = os.path.join(os.path.dirname(os.path.abspath(form.__file__)), 'lead_rows.py')
NOTICE = "Where the 700 class helicopter's leads go: written by host/tools/render/heli_leads.py, not by hand."


def bands():
    """{a lead's name: its `Band`}, as the table has it."""
    return {name: banded.Band(heli_wired.lined(name), r, (banded.HELD, max(banded.HELD, heli_wired.hosed(name)))) for name, r in heli_wired.THICK.items()}


def room():
    """What is free between all that is no lead."""
    return banded.Room({name: part.solid for name, part in heli_solids.solids().items() if name in STANDS or name not in heli_wired.PARTS}, LOW, HIGH)


def text(lines):
    """The table of `lines` {a lead's name: its places, end to end}."""
    rows = []
    for name, at in lines.items():
        last = len(at) - 2 if name not in heli_wired.CORED else len(at) - 2 - round(heli_wired.hosed(name) / banded.STEP)
        rows.append('    %r: (%s),' % (name, ' '.join('(%.1f, %.1f, %.1f),' % tuple(at[k]) for k in (1, *range(1 + EVERY, last, EVERY), last))))
    return '\n'.join(['"""%s"""' % NOTICE, "# A lead's name: the places it goes by, mm, the form's axes.", 'WAYS = {', *rows, '}', ''])


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    p.add_argument('--write', action='store_true', help='the leads laid anew from where they lie, in lead_rows.py')
    args = p.parse_args(argv)
    background.guarded(heli_solids.HELD_GB, alone=True)
    free, laid = room(), bands()
    if args.write:
        lines = banded.laid(free, laid)
        laid = {name: band._replace(line=lines[name]) for name, band in laid.items()}
        with open(PATH, 'w', encoding='utf-8', newline='\n') as f:
            f.write(text(lines))
    for row in banded.told(free, laid):
        print('%-12s %4.0f mm, %5.2f mm off %s at %s, bent to %4.1f of its radius, %5.2f mm off %s at %s' % (
            row.name, row.long, row.room, row.to, tuple(round(v) for v in row.at), row.bend, row.near, row.lead, tuple(round(v) for v in row.by)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
