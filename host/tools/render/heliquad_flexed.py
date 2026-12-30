#!/usr/bin/env python3
"""The heliquad's frame as its flight steps it: a few modes of its finite elements at its four discs.

    python -X utf8 tools/render/heliquad_flexed.py --write     # laid in machine/aircraft/heliquad/flex_rows.py
    rows = heliquad_flexed.reduced()                           # `shells.reduced`'s, of the frame as it stands

The elements are `tools.render.heliquad_frame`'s; what steps them in the flight is `machine.aircraft.heliquad.arms`. `heliquad_held` holds the table to them.
"""
import argparse
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.aircraft.heliquad import airframe as craft  # noqa: E402
from tools.render import heliquad_frame, shells  # noqa: E402

#: How many of the frame's modes the flight is told, and in how many figures; what of a mode's most moved counts as much; the table they are laid in.
MODES, DIGITS, NEAR = 24, 6, 0.9
PATH = os.path.join(os.path.dirname(os.path.abspath(craft.__file__)), 'flex_rows.py')
NOTICE = "The heliquad's frame's modes at its discs: written by tools/render/heliquad_flexed.py, not by hand."


def reduced():
    """The frame's modes at its rotors' discs, in the order of the craft's own (`heliquad.airframe.SIDES`): what the flight steps (`heliquad.arms`). A swing is the same either way
    about: each is told with the first of its most moved up, NEAR as much counted so, for the craft's two sides move alike."""
    import numpy as np
    frame, hubs = heliquad_frame.laid()
    rows = shells.reduced(frame, [hubs[k] for k in craft.SIDES], MODES)
    size = np.abs(rows['shapes'])
    first = (size > NEAR * size.max(0)).argmax(0)
    return dict(rows, shapes=rows['shapes'] * np.sign(rows['shapes'][first, range(size.shape[1])]))


def text(rows):
    """The table of the frame's modes `rows`."""
    def told(row):
        return '(' + ', '.join('%.*g' % (DIGITS, v) for v in row) + ',)'
    out = ['"""%s"""' % NOTICE, "# Each mode's Hz and what of critical it loses; a mode's move, m, and turn, rad, at each disc, mass-normalised, six a disc; what each disc's force, N, and moment, N m, gives them all in the end.",
           *('%s = %s' % (name.upper(), told(rows[name])) for name in ('hz', 'damping'))]
    for name in ('shapes', 'give'):
        out += ['%s = (' % name.upper(), *('    %s,' % told(row) for row in rows[name]), ')']
    return '\n'.join([*out, ''])


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--write', action='store_true', help='laid in flex_rows.py')
    args, rows = parser.parse_args(argv), reduced()
    if args.write:
        with open(PATH, 'w', encoding='utf-8', newline='\n') as f:
            f.write(text(rows))
    print('%d modes, %.1f to %.1f Hz' % (len(rows['hz']), rows['hz'][0], rows['hz'][-1]))
    return 0


if __name__ == '__main__':
    sys.exit(main())
