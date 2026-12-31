"""A craft's faces off a table kept in the tree, as its drawing takes them.

    parts = told_rows.parts(solid_rows)                    # [(a part's name, its ink, its corners (n, 3) m, its faces)]
    mesh = quadcopter.Mesh([(name, told_rows.meshed(*part)) for name, *part in parts])

A table is written by a tool that has a CAD program at hand (`tools.render.heli_page`, `heliquad_small`): UNITS steps a millimetre, PARTS each part's
name, its ink and how many corners and faces are its own, CORNERS (int16) and FACES (uint16 within the part) deflated and told in base 85.
"""
import base64
import zlib

from coaxial.graphics.lit import paint


def parts(table):
    """[(a part's name, its ink, its corners (n, 3) m, its faces)] of the module `table`."""
    from coaxial.model.blocks import numpy as np

    def told(rows, kind):
        return np.frombuffer(zlib.decompress(base64.b85decode(''.join(rows))), kind).reshape(-1, 3)
    corners, faces = told(table.CORNERS, '<i2') * (1e-3 / table.UNITS), told(table.FACES, '<u2')
    out, at, of = [], 0, 0
    for name, ink, n, m in table.PARTS:
        out.append((name, ink, corners[at:at + n], faces[of:of + m].astype(np.int64)))
        at, of = at + n, of + m
    return out


def meshed(ink, corners, faces, glow=0):
    """A part of one `ink` as `quadcopter.Mesh` takes it, `glow` laid on that."""
    from coaxial.model.blocks import numpy as np
    return corners, faces, np.zeros((len(corners), 2)), np.full(len(corners), paint(ink) | glow)
