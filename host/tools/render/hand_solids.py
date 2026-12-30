#!/usr/bin/env python3
"""The hand as CAD solids: built whole, weighed, looked over for what crosses or hangs, told to files.

    python -X utf8 tools/render/hand_solids.py                     # what its parts weigh, by what they are of and by what they go with
    python -X utf8 tools/render/hand_solids.py --look              # ... and each fault: a body not sound, parts in one another, a print that hangs
    python -X utf8 tools/render/hand_solids.py --step HAND.step --prints FOLDER      # ... the whole as one STEP, each print as an STL

    solids(turns, swung)              # {a part's name, its digit's last: its Part}, mm, the left hand's own axes; the right one is its mirror
    faults()                          # [a line each]

Every part is of the form's numbers (`machine.body.hand_form`): the drives (`hand_drive`), the digits (`hand_finger`), the soft parts (`hand_pads`), the palm's
four lanes (`hand_palm`), its heel (`hand_heel`) and the thumb's metacarpal (`hand_thumb`). The axes: across the hand, the index's side ahead of nought, to
the wrist off the knuckles' axle, out of the palm. What a digit folds into is looked over at POSES as well: straight, half shut, each joint at its stop; and
the thumb as it swings back from where it stands against the fingers.
"""
import argparse
import functools
import io
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.body import hand, hand_form as form  # noqa: E402
from tools.render import cad, hand_drive, hand_finger as hf, hand_heel, hand_pads, hand_palm, hand_shapes as hs, hand_thumb, spur  # noqa: E402
from tools.render.cad_shapes import MM, mm  # noqa: E402

#: The most memory it may hold, GB (`background.guarded`), each process that builds or tries a share of it too, and how many of those.
HELD_GB, WORKER_GB, JOBS = 4.0, 2.0, 4
#: Whose tip a digit has: the ring finger's is the middle one's.
TIPS = {digit: 'middle' if digit == 'ring' else digit for digit in form.DIGITS}


def _digit_units():
    """The units of the digits: each one's first phalanx, the second every finger has, the kinds of tips."""
    out = {'first ' + digit: functools.partial(lambda d: {**hf.first(d), **hand_pads.first(d)}, digit) for digit in form.DIGITS}
    out.update({'tip ' + digit: functools.partial(lambda d: {**hf.tip(d), **hand_pads.tip(d)}, digit) for digit in dict.fromkeys(TIPS.values())})
    return {**out, 'second': lambda: {**hf.second(), **hand_pads.second()}}


#: What is built and kept together: the digits' parts, a finger's drive in either layer, its box and lid, what goes across the four, the heel, the metacarpal.
UNITS = {**_digit_units(), 'drive back': lambda: hand_drive.parts('back'), 'drive face': lambda: hand_drive.parts('face'),
         'lane back': lambda: hand_palm.parts('back', False), 'lane face': lambda: hand_palm.parts('face', True),
         'across': lambda: {**hand_palm.rods(), 'palm pad': hand_pads.palm()}, 'heel': hand_heel.parts, 'metacarpal': lambda: {**hand_thumb.parts(), 'metacarpal pad': hand_pads.metacarpal()}}
#: What a unit is kept as (`roomed.kept`).
KEPT = 'hand %s'
#: The turns of a digit's three joints it is looked over at, deg, a thumb's middle one nought; how far back the thumb is swung as it is.
POSES = ((0.0, 0.0, 0.0), (55.0, 40.0, 20.0), (110.0, 25.0, 15.0), (80.0, 105.0, 75.0))
THUMB_POSES, SWUNG = ((0.0, 0.0, 0.0), (30.0, 0.0, 40.0), (60.0, 0.0, 75.0)), (0.0, 20.0, 40.0, 60.0)
#: Two parts that share less only touch, mm3; how coarse a solid is told to be tried, mm and rad.
TOUCH, COARSE = 0.1, (0.2, 0.35)
#: What each stuff weighs, kg/m3: a bearing bronze; brass; urethane with a fifth of infill and its walls. Steel's and the filament's are the library's.
BRONZE_KG_M3, BRASS_KG_M3, SOFT_KG_M3 = 8800.0, 8400.0, 400.0


@functools.lru_cache(maxsize=1)
def _made_by():
    """A fingerprint of what the parts are made by: the text of every module they are drawn with, the library's, the kernel's own number."""
    import cadquery
    from machine.body import mechatronics
    from tools.render import cad_shapes, fasteners, roomed, sketched
    drawn = (form, hand_drive, hf, hand_heel, hand_pads, hand_palm, hand_thumb, hs, spur, sketched, cad_shapes, fasteners)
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
    """{a part's name: its Part} of one of UNITS, in its own axes."""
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


def digit(name):
    """{a part's name: its Part} of a digit, in its own axes."""
    return {**unit('first ' + name), **(unit('second') if name in form.FINGERS else {}), **unit('tip ' + TIPS[name])}


def _lane(name):
    """(a finger's drive's border, mm, the way in from it, its servo's layer)."""
    border, way, layer = form.lanes()[form.FINGERS.index(name)]
    return mm(border), way, layer


def placed(solid, name, swung=0.0):
    """A solid of the lane a digit stands in, its hub's axle at nought, in the hand's axes."""
    if name == 'thumb':
        return hand_thumb.placed(solid, swung)
    border, way, _layer = _lane(name)
    return (solid if way > 0.0 else solid.mirror('YZ')).translate((border, 0.0, 0.0))


def folded(name, turns=POSES[0]):
    """{a part's name: its Part} of a digit in the lane it stands in, folded by `turns`, its wheels rolled on as that turns them, its hub among them; the bands,
    which give, only as it stands straight."""
    hub, shift = hf.HUBS[name][0], mm(form.THUMB_LANE_M) if name == 'thumb' else 0.0
    rolls, axles = hf.rolled(name, turns), {wheel: y for wheel, _teeth, y, _n in hf.chain(name)}
    parts = {part: row for part, row in digit(name).items() if not (part.endswith('band') and any(turns))}
    out = {part: hs.Part(hf.bent(row.solid, name, hf.phalanx(part, name), turns, (axles[part], rolls[part]) if part in rolls else None).translate((shift, -hub, 0.0)), row.of) for part, row in parts.items()}
    wheel = unit('metacarpal' if name == 'thumb' else 'drive ' + _lane(name)[2])['hub']
    return {**out, 'hub': hs.Part(wheel.solid.rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), rolls['hub']), wheel.of)}


def beside(name):
    """{a part's name: its Part} of what a digit's own drive and prints are in its lane, its hub aside: a finger's box and lid, the thumb's metacarpal."""
    rows = unit('metacarpal') if name == 'thumb' else {**unit('drive ' + _lane(name)[2]), **unit('lane ' + _lane(name)[2])}
    return {part: row for part, row in rows.items() if part != 'hub'}


def solids(turns=None, swung=0.0, names=form.DIGITS):
    """{a part's name, its digit's last: its Part}: the whole left hand, or some of its digits with what goes across them; its digits folded by `turns`
    {digit: (deg, ...)}, the thumb swung back `swung` deg."""
    out = {'%s %s' % (part, name): hs.Part(placed(row.solid, name, swung), row.of) for name in names
           for part, row in {**folded(name, (turns or {}).get(name, POSES[0])), **beside(name)}.items()}
    return {**out, **unit('across'), **unit('heel')}


def weighs(part):
    """What a part weighs, kg: what its maker says, or what it holds of its stuff."""
    from machine.body import mechatronics
    said = mechatronics.materials()
    if part.of == hs.SERVO:
        return float(form.SERVO['mass_kg'])
    stuff = {hs.STEEL: float(said['steel_kg_m3']), hs.PRINT: float(said['paht_cf_kg_m3']), hs.BRONZE: BRONZE_KG_M3, hs.BRASS: BRASS_KG_M3, hs.SOFT: SOFT_KG_M3}
    return 1e-9 * part.solid.val().Volume() * stuff[part.of]


def _laden(parts, nought):
    """What `parts` weigh together: (kg; where their middle is off `nought`, mm - across, to the root, out of the palm -, m; about that along each, kg m2)."""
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
    return float(kg.sum()), tuple(float(m - n / MM) for m, n in zip(middle, nought)), tuple(float(v) for v in about)


def weighed():
    """{a part of the hand's physics, as `machine.body.hand` names it: what it weighs with all it carries (`_laden`)}: the palm, its heel and its drives with it, off
    the wrist; the metacarpal off its root; each digit's phalanges off their own joints, their pads' middle across."""
    borne = [hs.Part(placed(row.solid, name), row.of) for name in form.FINGERS for rows in (beside(name), {'hub': unit('drive ' + _lane(name)[2])['hub']}) for row in rows.values()]
    out = {'palm': _laden([*borne, *unit('across').values(), *unit('heel').values()], (0.0, mm(form.WRIST_M), mm(-hand.knuckle()))),
           'metacarpal': _laden(unit('metacarpal').values(), (hand_thumb.MIDDLE, mm(form.METACARPAL_M), 0.0))}
    for name in form.DIGITS:
        joints = {1: hf.HUBS[name][0], 2: hf.JOINTS['middle'][0], 3: 0.0}
        kinds = {n: [part for key, part in digit(name).items() if hf.phalanx(key, name) == n] for n in joints}
        out.update({'%s %d' % (name, n): _laden(kinds[n], (mm(form.PADDED_M), y, 0.0)) for n, y in joints.items() if kinds[n]})
    return out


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


def crossing(name=None):
    """What stands in what as the hand is laid, its digits straight: a finger's lane with the next one's, the heel and what goes across; the thumb's with the index's."""
    pairs = {'little': ('little', 'ring'), 'ring': ('ring', 'middle'), 'index': ('middle', 'index'), 'thumb': ('index', 'thumb')}
    return [line for key in ([name] if name else pairs) for line in _crossed(solids(names=pairs[key]), 'laid straight')]


def folding(name):
    """What stands in what as a digit folds in its own lane: at each of its poses."""
    still = {part: row for part, row in beside(name).items() if part not in ('second idler', 'pinion')}      # those two turn with the hub, which is rolled on
    return [line for turns in (THUMB_POSES if name == 'thumb' else POSES)[1:] for line in _crossed({**still, **folded(name, turns)}, 'the %s folded by %g %g %g' % (name, *turns))]


def swinging(swung):
    """What the thumb stands in, swung back `swung` deg."""
    return _crossed(solids(swung=swung, names=('index', 'thumb')), 'the thumb swung %g back' % swung)


def stood():
    """{a print's name: (its Part as it lies in the hand, which way is up)}: every print of the left hand, one each."""
    ups = {**hf.STOOD, **hand_pads.STOOD, **hand_palm.STOOD, **hand_heel.STOOD, **hand_thumb.STOOD}
    out = {name: (part, ups[name]) for rows in (unit('across'), unit('heel')) for name, part in rows.items() if name in ups}
    for name in form.DIGITS:
        way = 1.0 if name == 'thumb' else _lane(name)[1]
        rows = {**digit(name), **beside(name)}
        out.update({'%s %s' % (part, name): (hs.Part(row.solid if way > 0.0 else row.solid.mirror('YZ'), row.of), (way * ups[part][0], *ups[part][1:])) for part, row in rows.items() if part in ups})
    return out


def hanging():
    """Which prints ask for a support, or for a larger printer: one of each kind."""
    from tools.render import overhung, prints
    out = []
    for name in UNITS:
        ups = {**hf.STOOD, **hand_pads.STOOD, **hand_palm.STOOD, **hand_heel.STOOD, **hand_thumb.STOOD}
        out += ['%s of the %s: %s' % (part, name, fault) for part, (solid, _of) in unit(name).items() if part in ups for fault in overhung.told(MM * cad.told(solid), ups[part], mm(prints.PLATE_M), mm(prints.TALL_M))]
    return out


def faults():
    """[what is wrong with the hand as it is drawn], a line each."""
    return unsound() + crossing() + [line for name in form.DIGITS for line in folding(name)] + [line for swung in SWUNG[1:] for line in swinging(swung)] + hanging()


def printed(folder):
    """Each print of the left hand as an STL, mm, in `folder`, stood its way up - the right one's are their mirrors: [(its name, its size, mm)]."""
    import numpy as np
    from tools.render import csg, overhung
    os.makedirs(folder, exist_ok=True)
    out = []
    for name, (part, up) in stood().items():
        faces = overhung.stood(MM * cad.told(part.solid), up)
        csg.stl([(face, None) for face in faces], os.path.join(folder, name.replace(' ', '_') + '.stl'), scale=1.0)
        out.append((name, np.ptp(faces.reshape(-1, 3), axis=0)))
    return out


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    p.add_argument('--look', action='store_true', help='each fault a line: a body not sound, parts in one another, a print that hangs')
    p.add_argument('--step', help='the whole left hand as one STEP file')
    p.add_argument('--prints', help='the folder each print of the left hand is told into as an STL, stood its way up')
    args = p.parse_args(argv)
    from tools.dev import background
    background.guarded(HELD_GB, alone=True)
    built()
    whole = solids()
    for stuff in (hs.STEEL, hs.PRINT, hs.SERVO, hs.SOFT, hs.BRONZE, hs.BRASS):
        print('%-10s %6.1f g' % (stuff, 1e3 * sum(weighs(part) for part in whole.values() if part.of == stuff)))
    print('%-10s %6.1f g, %d parts' % ('all of it', 1e3 * sum(weighs(part) for part in whole.values()), len(whole)))
    for name, (kg, at, about) in weighed().items():
        print('%-10s %6.1f g, its middle (%.1f, %.1f, %.1f) mm off its joint, about it %.3g %.3g %.3g kg m2' % (name, 1e3 * kg, *(1e3 * v for v in at), *about))
    if args.step:
        cad.stepped([part.solid for part in whole.values()], args.step)
    for name, size in printed(args.prints) if args.prints else ():
        print('  %-28s %4.0f x %3.0f x %3.0f mm' % (name, *size))
    got = faults() if args.look else []
    print('\n'.join(got) if got else 'nothing broken, crossed or hanging' * args.look)
    return int(bool(got))


if __name__ == '__main__':
    sys.exit(main())
