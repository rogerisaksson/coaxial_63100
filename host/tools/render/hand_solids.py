#!/usr/bin/env python3
"""The hand as CAD solids: built whole, weighed, looked over for what crosses or hangs, told to files.

    python -X utf8 tools/render/hand_solids.py                     # what its parts weigh, by what they are of and by what they go with
    python -X utf8 tools/render/hand_solids.py --look              # ... and each fault: a body not sound, parts in one another, a print that hangs
    python -X utf8 tools/render/hand_solids.py --step HAND.step --prints FOLDER      # ... the whole as one STEP, each kind of print as an STL

    solids()                          # {a part's name, its lane's number last: its Part}, mm, the hand's own axes, kept once built
    faults()                          # [a line each]

Every part is of the form's numbers (`machine.body.hand_form`): the drives (`hand_drive`), the fingers (`hand_finger`), the soft parts (`hand_pads`) and the
palm (`hand_palm`), four lanes side by side. The axes: across the hand, to the wrist off the knuckles' axle, out of the palm. What a finger folds into is
looked over at POSES as well: straight, half shut, the knuckle at its stop, the two others at theirs.
"""
import argparse
import functools
import io
import os
import sys
from collections.abc import Iterable

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.body import hand, hand_form as form  # noqa: E402
from tools.render import cad, hand_drive, hand_finger as hf, hand_pads, hand_palm, hand_shapes as hs, spur  # noqa: E402
from tools.render.cad_shapes import MM, mm  # noqa: E402

#: The most memory it may hold, GB (`background.guarded`), each process that builds or tries a share of it too, and how many of those.
HELD_GB, WORKER_GB, JOBS = 4.0, 2.0, 5
#: What is built and kept together: a lane's finger, its drive in either layer, its box and lid, what goes across all of it.
UNITS = {'finger': lambda: {**hf.parts(), **hand_pads.finger()}, 'drive back': lambda: hand_drive.parts('back'), 'drive face': lambda: hand_drive.parts('face'),
         'lane back': lambda: hand_palm.parts('back', False), 'lane face': lambda: hand_palm.parts('face', True),
         'across': lambda: {**hand_palm.rods(), 'palm pad': hand_pads.palm(), 'thumb pad': hand_pads.thumb()}}
#: What a unit is kept as (`roomed.kept`).
KEPT = 'hand %s'
#: The turns of the three joints a finger is looked over at, deg.
POSES = ((0.0, 0.0, 0.0), (55.0, 40.0, 20.0), (110.0, 25.0, 15.0), (80.0, 105.0, 75.0))
#: Two parts that share less only touch, mm3; how coarse a solid is told to be tried, mm and rad.
TOUCH, COARSE = 0.1, (0.2, 0.35)
#: What each stuff weighs, kg/m3: a bearing bronze; urethane with a fifth of infill and its walls. Steel's and the filament's are the library's.
BRONZE_KG_M3, SOFT_KG_M3 = 8800.0, 400.0
#: The lanes, side by side.
LANES = range(len(form.LAYERS))


@functools.lru_cache(maxsize=1)
def _made_by():
    """A fingerprint of what the parts are made by: the text of every module they are drawn with, the library's, the kernel's own number."""
    import cadquery
    from machine.body import mechatronics
    from tools.render import cad_shapes, fasteners, roomed, sketched
    drawn = (form, hand_drive, hf, hand_pads, hand_palm, hs, spur, sketched, cad_shapes, fasteners)
    paths = [*(str(module.__file__) for module in drawn), *mechatronics.library_sources()]
    texts = []
    for path in paths:
        with open(path, 'rb') as f:
            texts.append(f.read().replace(b'\r\n', b'\n'))
    return roomed.digest(cadquery.__version__, *texts)


def _built(unit):
    """A unit's parts as the kernel's own bytes, their names and stuffs beside them: built where it is not kept yet."""
    import numpy as np
    from tools.render import roomed

    def make():
        out, names, stuffs = {}, [], []
        for k, (name, part) in enumerate(UNITS[unit]().items()):
            told = io.BytesIO()
            part.solid.val().exportBin(told)
            out['solid %d' % k] = np.frombuffer(told.getvalue(), np.uint8)
            names.append(name)
            stuffs.append(part.of)
        return {**out, 'names': np.array(names), 'stuffs': np.array(stuffs)}
    return roomed.kept(KEPT % unit, _made_by(), make, folder='solids')


def _laid(unit):
    """A unit built, by a process beside others."""
    _built(unit)


@functools.lru_cache(maxsize=None)
def unit(name):
    """{a part's name: its Part} of one of UNITS, in its lane's own axes."""
    import cadquery as cq
    got = _built(name)
    return {str(part): hs.Part(cq.Workplane(obj=cq.Shape.importBin(io.BytesIO(got['solid %d' % k].tobytes()))), str(of)) for k, (part, of) in enumerate(zip(got['names'], got['stuffs']))}


def built():
    """Every unit built and kept, those not kept yet side by side."""
    from tools.dev import background
    from tools.render import roomed
    missing = [name for name in UNITS if not roomed.has(KEPT % name, _made_by(), folder='solids')]
    if len(missing) > 1:
        with background.pooled(min(len(missing), JOBS), WORKER_GB) as pool:
            list(pool.map(_laid, missing))


def lane(k):
    """{a part's name: its Part} of the lane `k` in its own axes: its finger, its drive, its box and lid."""
    layer = form.LAYERS[k]
    return {**unit('finger'), **unit('drive ' + layer), **unit('lane ' + layer)}


def _placed(solid, k):
    """A lane's solid in the hand's axes."""
    border, way, _layer = form.lanes()[k]
    return (solid if way > 0.0 else solid.mirror('YZ')).translate((mm(border), 0.0, 0.0))


def solids(lanes: Iterable[int] = LANES):
    """{a part's name, its lane's number last: its Part}: the whole hand, or some of its lanes with what goes across them."""
    out = {'%s %d' % (name, k): hs.Part(_placed(part.solid, k), part.of) for k in lanes for name, part in lane(k).items()}
    return {**out, **unit('across')}


def weighs(part):
    """What a part weighs, kg: what its maker says, or what it holds of its stuff."""
    from machine.body import mechatronics
    said = mechatronics.materials()
    if part.of == hs.SERVO:
        return float(form.SERVO['mass_kg'])
    stuff = {hs.STEEL: float(said['steel_kg_m3']), hs.PRINT: float(said['paht_cf_kg_m3']), hs.BRONZE: BRONZE_KG_M3, hs.SOFT: SOFT_KG_M3}
    return 1e-9 * part.solid.val().Volume() * stuff[part.of]


def _laden(parts, joint):
    """What `parts` weigh together: (kg; where their middle is off `joint`, both (to the wrist, out of the palm), m; about it across the hand, along it and
    out of it, kg m2)."""
    import cadquery as cq
    import numpy as np
    rows = []
    for part in parts:
        solid = part.solid.val()
        dense, middle, turning = weighs(part) / solid.Volume(), cq.Shape.centerOfMass(solid), cq.Shape.matrixOfInertia(solid)
        rows.append((weighs(part), *(v / MM for v in middle.toTuple()), *(dense * turning[i][i] / MM ** 2 for i in range(3))))
    kg, *at = np.array(rows)[:, :4].T
    middle = np.array([kg @ x for x in at]) / kg.sum()
    off = (np.array(at).T - middle) ** 2
    about = np.array(rows)[:, 4:].sum(axis=0) + kg @ (off.sum(axis=1)[:, None] - off)
    return float(kg.sum()), (float(middle[1] - joint[0]), float(middle[2] - joint[1])), tuple(float(v) for v in about)


def weighed():
    """{a part of the hand's physics, as `machine.body.hand` names it: what it weighs with all it carries (`_laden`)}: the palm, its thumb and its drives with it,
    off the wrist; the three phalanges, each off its own joint."""
    finger, joints = unit('finger'), (0.0, form.FIRST[-1], form.SECOND[-1])
    borne = [hs.Part(_placed(part.solid, k), part.of) for k, layer in enumerate(form.LAYERS) for kind in ('drive ', 'lane ') for part in unit(kind + layer).values()]
    phalanges = {'f%d' % n: _laden([part for name, part in finger.items() if hf.phalanx(name) == n], (joint, 0.0)) for n, joint in enumerate(joints, 1)}
    return {'palm': _laden([*borne, *unit('across').values()], (form.WRIST_M, -hand.knuckle())), **phalanges}


def _told(solid, coarse):
    """A solid's faces, m, no finer than `coarse`, mm and rad."""
    fine = cad.FINE, cad.ANGLE
    cad.FINE, cad.ANGLE = coarse
    try:
        return cad.told(solid)
    finally:
        cad.FINE, cad.ANGLE = fine


def _tried(parts):
    """`parts` as `crossings` tries them."""
    from tools.render import crossings
    return {name: [crossings.Body(MM * _told(part.solid, COARSE), part.solid.val)] for name, part in parts.items()}


def folded(layer, turns):
    """A lane's box and lid and its finger folded by `turns`, its wheels rolled on as that turns them, and the wheel it folds in beside; the bands, which give, left out."""
    drive, rolls, axles = unit('drive ' + layer), hf.rolled(turns), {name: y for name, _teeth, y, _n in hf.chain()}
    finger = {name: hs.Part(hf.bent(part.solid, hf.phalanx(name), turns, (axles[name], rolls[name]) if name in rolls else None), part.of) for name, part in unit('finger').items()
              if not name.endswith('band')}
    return {**unit('lane ' + layer), **finger, 'clutch wheel': drive['clutch wheel'], 'hub': hs.Part(hf.bent(drive['hub'].solid, 0, turns, (0.0, rolls['hub'])), hs.STEEL)}


def unsound():
    """The parts that are not one closed body each."""
    from machine.errors import MachineError
    out = []
    for name in UNITS:
        for part, (solid, _of) in unit(name).items():
            try:
                cad.sound(solid, 4.0 * hf.FAR, part)
            except MachineError as error:
                out.append(str(error))
            if len(solid.val().Solids()) != 1:
                out.append('%s of the %s falls in %d' % (part, name, len(solid.val().Solids())))
    return out


def _crossed(parts, said):
    """What of `parts` stands in what, a line each, `said` after it."""
    from tools.render import crossings
    was, crossings.TOUCH_MM3 = crossings.TOUCH_MM3, TOUCH
    try:
        return ['%s stands in %s: %.1f mm3, %s' % (hit.one, hit.other, hit.mm3, said) for hit in crossings.found(_tried(parts))]
    finally:
        crossings.TOUCH_MM3 = was


def crossing():
    """What stands in what as the hand is laid, its fingers straight: three lanes and what goes across, the fourth the first's mirror."""
    return _crossed(solids((0, 1, 2)), 'laid straight')


def folding(layer):
    """What stands in what as the finger of a lane whose servo lies in `layer` folds: at each of POSES."""
    return [line for turns in POSES[1:] for line in _crossed(folded(layer, turns), 'the finger of the %s folded by %g %g %g' % (layer, *turns))]


def stood():
    """{a print's name: (its Part, which way is up, how many a hand has)}: one of each kind."""
    finger, across = unit('finger'), unit('across')
    out = {name: (finger[name], up, len(form.LAYERS)) if name in finger else (across[name], up, 1) for name, up in {**hf.STOOD, **hand_pads.STOOD}.items()}
    out.update({'%s %s' % (name, layer): (unit('lane ' + layer)[name], up, form.LAYERS.count(layer)) for layer in ('back', 'face') for name, up in hand_palm.STOOD.items()})
    return out


def hanging():
    """Which prints ask for a support, or for a larger printer, by how broad what hangs is: by how far it is bridged (`overhung.bridged`) two cheeks, the tip and both boxes ask for
    8 to 16 mm, 7 at the most."""
    from tools.render import overhung, prints
    size = mm(prints.PLATE_M), mm(prints.TALL_M)
    return ['%s: %s' % (name, fault) for name, (part, up, _count) in stood().items() for fault in overhung.told(MM * cad.told(part.solid), up, *size, overhung.broadest)]


def faults():
    """[what is wrong with the hand as it is drawn], a line each."""
    return unsound() + crossing() + folding('back') + folding('face') + hanging()


def printed(folder):
    """Each kind of print as an STL, mm, in `folder`, stood its way up: [(its name, how many a hand has, its size, mm)]."""
    import numpy as np
    from tools.render import csg, overhung
    os.makedirs(folder, exist_ok=True)
    out = []
    for name, (part, up, count) in stood().items():
        faces = overhung.stood(MM * cad.told(part.solid), up)
        csg.stl([(face, None) for face in faces], os.path.join(folder, name.replace(' ', '_') + '.stl'), scale=1.0)
        out.append((name, count, np.ptp(faces.reshape(-1, 3), axis=0)))
    return out


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    p.add_argument('--look', action='store_true', help='each fault a line: a body not sound, parts in one another, a print that hangs')
    p.add_argument('--step', help='the whole as one STEP file')
    p.add_argument('--prints', help='the folder each kind of print is told into as an STL, stood its way up')
    args = p.parse_args(argv)
    from tools.dev import background
    background.guarded(HELD_GB, alone=True)
    built()
    whole = solids()
    for stuff in (hs.STEEL, hs.PRINT, hs.SERVO, hs.SOFT, hs.BRONZE):
        print('%-10s %6.1f g' % (stuff, 1e3 * sum(weighs(part) for part in whole.values() if part.of == stuff)))
    print('%-10s %6.1f g, %d parts' % ('all of it', 1e3 * sum(weighs(part) for part in whole.values()), len(whole)))
    for name, (kg, at, about) in weighed().items():
        print('%-10s %6.1f g, its middle %.1f mm to the wrist and %.1f out of its joint, about it %.3g %.3g %.3g kg m2' % (name, 1e3 * kg, *(1e3 * v for v in at), *about))
    if args.step:
        cad.stepped([part.solid for part in whole.values()], args.step)
    for name, count, size in printed(args.prints) if args.prints else ():
        print('  %-14s x%d %4.0f x %3.0f x %3.0f mm' % (name, count, *size))
    got = faults() if args.look else []
    print('\n'.join(got) if got else 'nothing broken, crossed or hanging' * args.look)
    return int(bool(got))


if __name__ == '__main__':
    sys.exit(main())
