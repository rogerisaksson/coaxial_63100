#!/usr/bin/env python3
"""The heliquad in a few thousand faces, kept in the tree for the front page's small picture.

    python -X utf8 tools/render/heliquad_small.py --write     # laid in machine/aircraft/heliquad_small_rows.py
    parts = heliquad_small.seen()                             # [(an ink's name, the ink, its corners, its faces)]

The craft's page draws its solids, half a million faces that a CAD program makes in a minute and more on a fresh tree, on that page's strip. The front page
said LOADING 3D till then. A dot of that picture is some 20 mm wide: the corners within CELL_MM of one another are one here, and what the hull hides or
the swept discs stand for is left out. Nothing in it moves, so what has one ink is one part.
"""
import argparse
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.aircraft import heliquad_form as form  # noqa: E402

#: The cell whose corners are one, mm; a millimetre's steps in the table; the groups of its pieces (`heliquad_solid`) that are seen.
CELL_MM, UNITS, SEEN = 8.0, 2.0, ('skin', 'frame', 'outside', 'glass')
PATH = os.path.join(os.path.dirname(os.path.abspath(form.__file__)), 'heliquad_small_rows.py')
NOTICE = "The heliquad's few faces for the front page: written by tools/render/heliquad_small.py, not by hand."


def _merged(corners, faces):
    """`corners`, mm, and `faces` with the corners of a cell one, at their middle, on the table's steps: no face that has two of its corners there, and none twice."""
    import numpy as np
    _cells, back = np.unique(np.floor(corners / CELL_MM).astype(np.int64), axis=0, return_inverse=True)
    back = back.reshape(-1)
    at = np.stack([np.bincount(back, corners[:, k]) for k in range(3)], 1) / np.bincount(back)[:, None]
    own = back[faces]
    own = own[(own[:, 0] != own[:, 1]) & (own[:, 1] != own[:, 2]) & (own[:, 2] != own[:, 0])]
    first = own.argmin(1)[:, None]
    own = np.unique(np.take_along_axis(own, (first + np.arange(3)) % 3, 1), axis=0)          # its way round kept: a plate has two sides
    used, own = np.unique(own, return_inverse=True)
    return np.round(at[used] * UNITS).astype(np.int64), own.reshape(-1, 3)


def seen():
    """[(an ink's name, the ink, its corners in the table's steps, its faces)] of the craft as it is built."""
    import numpy as np
    from tools.render import heliquad_solid
    inks = {}
    for _name, group, ink, corners, _normals, faces in heliquad_solid.told():
        if group in SEEN:
            inks.setdefault(tuple(int(v) for v in ink), []).append((1e3 * corners, faces))
    out = []
    for ink, pieces in inks.items():
        base = np.cumsum([0] + [len(corners) for corners, _faces in pieces])
        corners, faces = _merged(np.concatenate([row[0] for row in pieces]), np.concatenate([row[1] + low for row, low in zip(pieces, base)]))
        if len(faces):
            out.append(('ink %d' % len(out), ink, corners, faces))
    return out


def main(argv=None):
    from tools.dev import background
    from tools.render import heli_page, heliquad_frame
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--write', action='store_true', help='laid in heliquad_small_rows.py')
    args = parser.parse_args(argv)
    background.guarded(heliquad_frame.HELD_GB, alone=True)
    parts = seen()
    print('%d parts, %d corners, %d faces' % (len(parts), sum(len(p[2]) for p in parts), sum(len(p[3]) for p in parts)))
    if args.write:
        with open(PATH, 'w', encoding='utf-8', newline='\n') as f:
            f.write(heli_page.text(parts, NOTICE, UNITS))
    return 0


if __name__ == '__main__':
    sys.exit(main())
