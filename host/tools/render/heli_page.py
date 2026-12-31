#!/usr/bin/env python3
"""The 700 class helicopter's solids told for its page: their faces as a table, coarse, a corner once.

    python -X utf8 tools/render/heli_page.py --write      # its faces laid in solid_rows.py
    heli_page.seen()                                      # [(a part's name, its ink, its corners, its faces)]

A page has no CAD kernel, and wants the craft in a few thousand faces: each solid (`heli_solids`) is told within TOLD_MM of its surface, its
corners on a grid of a twentieth of a millimetre, one corner where its faces are smooth there and one a face at a crease. What no eye reaches
is left out. What the page undresses the craft of and what it sees through are told by how their names begin. The page draws the table
(`coaxial.graphics.heli700`).
"""
import argparse
import base64
import os
import sys
import zlib

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.aircraft.heli_form import form  # noqa: E402
from tools.dev import background  # noqa: E402
from tools.render import cad, heli_shells, heli_solids, heli_wings, cad_shapes as hs  # noqa: E402

#: How far a told face may stand off its solid's surface, mm, and turn from it, rad; a millimetre's steps; the cosine from which two faces are smooth where
#: they meet, and the steps a corner's way is told in.
TOLD_MM, TOLD_RAD, UNITS, CREASE, WAYS = 0.9, 1.6, 20.0, 0.82, 4.0
#: What no eye reaches; what the page paints by its heat, by the page's names.
UNSEEN = ('gear stages', 'motor shaft', 'bearing', 'tail bearings', 'swash bearing', 'crank pin', 'damper nuts', 'belt springs', 'quarter turn springs')
#: A screw is a few of its dots: none is told, by how its name ends.
SCREWS = 'screws'
HEATED = {'motor': 'can0', 'board': 'board0', 'sink': 'sink0'}
#: How the names begin of what the two covers take off with them, and of the panes in them.
COVER, PANE = 'canopy ', 'glass '
#: The bought dome among them.
DOME = 'dome'
PATH = os.path.join(os.path.dirname(os.path.abspath(form.__file__)), 'solid_rows.py')
NOTICE = "The 700 class helicopter's faces for its page: written by tools/render/heli_page.py, not by hand."
#: How long a line of the table's text is, characters.
LINE = 140
#: A page's dots are lit or not: a dark part is a cloud of few of them. An ink is told so much lighter, its share of white to this power.
LIGHTER = 0.62


def _welded(faces):
    """(corners (k, 3) in UNITS, faces (n, 3) of them): a corner once where its faces are smooth there, apart at a crease."""
    import numpy as np
    n = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    own = n / np.maximum(np.linalg.norm(n, axis=1), sys.float_info.min)[:, None]
    at = np.round(hs.MM * UNITS * faces.reshape(-1, 3)).astype(np.int64)
    key = np.unique(at, axis=0, return_inverse=True)[1].ravel()
    mean = np.zeros((key.max() + 1, 3))
    np.add.at(mean, key, np.repeat(n, 3, axis=0))
    mean = (mean / np.maximum(np.linalg.norm(mean, axis=1), sys.float_info.min)[:, None])[key]
    each = np.repeat(own, 3, axis=0)
    way = np.round(WAYS * np.where(((mean * each).sum(axis=1) > CREASE)[:, None], mean, each)).astype(np.int64)
    corners, index = np.unique(np.concatenate([at, way], axis=1), axis=0, return_inverse=True)
    index = index.reshape(-1, 3)
    whole = (index[:, 0] != index[:, 1]) & (index[:, 1] != index[:, 2]) & (index[:, 2] != index[:, 0])
    return corners[:, :3], index[whole]


def _called(name):
    """A part's name on the page."""
    if name in heli_shells.PANES or name == DOME:
        return PANE + name
    return COVER + name if name in heli_shells.PARTS or name in heli_wings.PARTS else HEATED.get(name, name)


def _lit(ink):
    """An `ink` as a page can show it."""
    return tuple(round(255.0 * (v / 255.0) ** LIGHTER) for v in ink)


def seen():
    """[(a part's name, its ink, its corners, its faces)] for the page."""
    cad.FINE, cad.ANGLE = TOLD_MM, TOLD_RAD
    return [(_called(name), _lit(part.ink), *_welded(cad.told(part.solid)))
            for name, part in heli_solids.solids().items() if name not in UNSEEN and not name.endswith(SCREWS)]


def text(parts, notice=NOTICE, units=UNITS):
    """The table of the parts `seen`, or another craft's, its `units` steps a millimetre (`coaxial.graphics.told_rows` reads it)."""
    import numpy as np

    def packed(arrays, kind):
        got = base64.b85encode(zlib.compress(np.concatenate([a.ravel() for a in arrays]).astype(kind).tobytes(), 9)).decode('ascii')
        return ['    %r' % got[k:k + LINE] for k in range(0, len(got), LINE)]
    return '\n'.join(['"""%s"""' % notice, "# A part: its name, its ink, how many corners and faces; then all their corners, UNITS steps a mm in the form's axes",
                      '# (int16), and faces (uint16 within the part), each deflated and told in base 85.', 'UNITS = %g' % units, 'PARTS = (',
                      *('    (%r, %r, %d, %d),' % (name, tuple(int(v) for v in ink), len(corners), len(faces)) for name, ink, corners, faces in parts), ')',
                      'CORNERS = (', *packed([p[2] for p in parts], '<i2'), ')', 'FACES = (', *packed([p[3] for p in parts], '<u2'), ')', ''])


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    p.add_argument('--write', action='store_true', help='its faces laid in solid_rows.py')
    args = p.parse_args(argv)
    background.guarded(heli_solids.HELD_GB, alone=True)
    parts = seen()
    print('%d parts, %d corners, %d faces' % (len(parts), sum(len(p[2]) for p in parts), sum(len(p[3]) for p in parts)))
    if args.write:
        with open(PATH, 'w', encoding='utf-8', newline='\n') as f:
            f.write(text(parts))
    return 0


if __name__ == '__main__':
    sys.exit(main())
