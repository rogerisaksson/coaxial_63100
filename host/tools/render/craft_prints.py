"""What every craft's print is held to: one filament, whole, no support, no sharp corner.

    row = craft_prints.broken('heliquad', name, solid, 'printed', up)      # its `Print`: every corner up it broken (`eased`), kept by what it is made of
    lines = craft_prints.wrong('heliquad', {name: row}, FILAMENTS)         # what is wrong with any of them, a line each; kept by what it is made of and judged by
    craft_prints.stepped({name: row}, FILAMENTS, folder)                   # a STEP file a print, its filament in its name

What is written is what is judged; a page draws the parts as they are laid. A part of several bodies is as many prints, each stood on the bed on its own (`apart`).
"""
import functools
import hashlib
import io
import os
import re
from typing import Any, NamedTuple

#: A common printer's bed and height, mm, less a skirt.
BED, TALL = 250.0, 250.0
#: A print's file: its filament, its name.
STEPPED = '%s__%s.step'


class Print(NamedTuple):

    """A print: its faces, mm; its CAD solid; its filament's name; which way is up as it stands."""

    faces: Any
    solid: Any
    filament: str
    up: tuple


def _bodies(solid):
    return [body for value in solid.vals() for body in value.Solids()]


def _bytes(solid):
    """What a CadQuery `solid` is to the kernel, as one row of bytes."""
    import cadquery as cq
    out = io.BytesIO()
    cq.Compound.makeCompound(_bodies(solid)).exportBin(out)
    return out.getvalue()


def apart(name, solid):
    """{a print's name: its solid} of the part `name`: one a body."""
    import cadquery as cq
    bodies = _bodies(solid)
    return {('%s %d' % (name, k) if len(bodies) > 1 else name): cq.Workplane(obj=body) for k, body in enumerate(bodies)}


def broken(craft, name, solid, filament, up):
    """The `Print` of `solid`, that stands `up`, its corners broken: kept in .cache by what it is made of, for the largest take half a minute."""
    import cadquery as cq
    import numpy as np
    from tools.render import cad, eased, roomed
    key = roomed.digest(hashlib.sha256(_bytes(solid)).hexdigest(), up, eased.EASE, eased.BLUNT, eased.LONG, eased.BROAD, eased.OVER, eased.TIMES)
    held = roomed.kept('%s print %s' % (craft, name), key, lambda: {'solid': np.frombuffer(_bytes(eased.eased(solid, up)), np.uint8)}, folder=roomed.SOLIDS)
    whole = cq.Workplane().newObject(cq.Shape.importBin(io.BytesIO(held['solid'].tobytes())).Solids())
    return Print(1e3 * cad.told(whole), whole, filament, up)


def _looked(name, row):
    """[a line]: what is wrong with the print `name`: more than one body, not whole, too large, hung over, a corner left sharp."""
    from tools.render import eased, overhung
    bodies, out = _bodies(row.solid), []
    out += ['%s: %d bodies' % (name, len(bodies))] if len(bodies) != 1 else []
    out += ['%s: its solid is not whole' % name] if not all(body.isValid() for body in bodies) else []
    out += ['%s: %s' % (name, line) for line in overhung.told(row.faces, row.up, BED, TALL)]
    return out + ['%s: a corner of %d deg, %.0f mm long, is left sharp at %s' % (name, turn, long, at) for long, turn, at in eased.sharp(row.solid, row.up)]


@functools.cache
def _rules():
    """What a print is judged by: the code of the rules as it stands."""
    from tools.render import laid_by
    return sorted((path, text) for path, text in laid_by.texts('tools.render.overhung', 'tools.render.eased').items() if path.endswith('.py'))


def _judged(craft, name, row):
    """`_looked`'s of the print `name`, kept: a look at all of a craft's took three minutes."""
    import numpy as np
    from tools.render import roomed
    key = roomed.digest(hashlib.sha256(_bytes(row.solid)).hexdigest(), row.up, BED, TALL, _rules())
    return roomed.kept('%s verdict %s' % (craft, name), key, lambda: {'lines': np.array(_looked(name, row), dtype=str)}, folder=roomed.SOLIDS)['lines'].tolist()


def wrong(craft, rows, filaments):
    """[a line]: what is wrong with any of a `craft`'s prints `rows`; `filaments` {a filament's name: what it is sold as}."""
    unknown = ['%s: no filament is named %s' % (name, row.filament) for name, row in rows.items() if row.filament not in filaments]
    return unknown + [line for name, row in rows.items() for line in _judged(craft, name, row)]


def stepped(rows, filaments, folder):
    """A STEP file in `folder` a print of `rows`, its filament in its name."""
    from tools.render import cad
    os.makedirs(folder, exist_ok=True)
    for name, row in rows.items():
        material = re.sub(r'\W+', '_', filaments[row.filament]).strip('_')
        cad.stepped(_bodies(row.solid), os.path.join(folder, STEPPED % (material, name.replace(' ', '_'))))
