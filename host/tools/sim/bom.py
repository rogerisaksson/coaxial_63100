#!/usr/bin/env python3
"""What the robot buys and prints, counted: drives, tubes, rods, pins, bearings, prints, their bonds.

    python tools/sim/bom.py
    python tools/sim/bom.py --write     # docs/BOM.md written

Each line a part type and its count, from the drives as stacked (`drives.STACKS`, the held and
sprung joints' left out), the tubes by stock size (`tools/sim/members.py`), the transmissions
(`machine.body.linkage`), the gimbals' and the ankles' pins and bearings (`machine.body.skeleton`)
and the build's printed frame (`machine/body/prints/`, `tools/render/weighed.py`): its pieces, their
filament and the bonds of those that sit on a bone, as the build's `[frame]` states them - and the flanged
bushes a joint turns in where its bought unit's own bearing cannot bear it (`tools/sim/bushed.py`).
The last line counts the types: the fewest variants. `text` is the page docs/BOM.md holds: the
count, and how the frame is put together - what the build's spec states of it, a guess told as one.
"""
import collections
import math
import os
import sys

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, HOST)
PAGE = os.path.join(os.path.dirname(HOST), 'docs', 'BOM.md')
#: The endings of the lines that are an amount - metres of tube, kilograms of filament - and no count.
AMOUNTS = (', m', ', kg')
#: The trunk's rods, one each side, and the chest's yokes, one before the cross and one behind it: as many.
TRUNK_RODS = ('left', 'right')
#: How far a trunnion's pin lies inside its bearing's radius, m; a list's line on the page, characters.
PIN_IN_M, LINE_COLS = 0.002, 78


def _driven(out, gearboxes):
    """The drives' motors, gearboxes and inverters counted into `out`: the kinds driven."""
    from machine.body import drives
    from machine.body.figure import JOINTS
    driven = [j for j in JOINTS if not drives.passive(j)]
    for j in driven:
        frame, box, inverter = drives.STACKS[drives.kind(j)]
        out['motor %s KV %.0f' % (frame, drives.KV[frame])] += 1
        out['gearbox %s, 1:%.0f' % (box, float(gearboxes[box]['ratio']))] += 1
        out['inverter %d mm' % round(1e3 * drives.INVERTERS[inverter][0])] += 1
    return {drives.kind(j) for j in driven}


def _tubes(out):
    """The carbon tubes counted into `out`, and their metres."""
    from tools.sim import members
    rows = [(m, members.judge(*m)) for m in members.members()]
    for (name, _kind, length, _load, section, _laminate, r), _j in members.tubes(rows):
        size = (members.ACROSS_MM * r, round(1e3 * (r - math.sqrt(max(r * r - section[2] / math.pi, 0.0))), 3))   # its own wall
        sides = 1 if name.startswith(('pelvis', 'spine', 'torso', 'neck', 'boom')) else 2
        out['tube %gx%g mm' % size] += sides
        out['tube %gx%g mm, m' % size] += sides * length


def _linked(out, kinds):
    """The transmissions of the driven `kinds` counted into `out`: rods, belts, gears."""
    from machine.body import linkage
    from tools.sim import members
    count = {kind: len(linkage.joints(kind)) for kind in kinds}
    for kind in kinds.intersection(linkage.RODS):
        out['rod %g mm, bent' % (members.ACROSS_MM * linkage.ROD_R)] += count[kind]
        out['crank, printed'] += count[kind]
    for kind in kinds.intersection(linkage.PLANAR):
        out['rod %g mm' % (members.ACROSS_MM * linkage.ROD_R)] += count[kind]
        out['rod end'] += 2 * count[kind]
        out['crank and horn, printed plates'] += 2 * count[kind]
    for kind in kinds.intersection(linkage.BELTS):
        r1, r2, _off = linkage.BELTS[kind]
        out['belt, pulleys %g/%g mm' % (members.ACROSS_MM * r1, members.ACROSS_MM * r2)] += count[kind]
        out['pulley'] += 2 * count[kind]
    for kind in kinds.intersection(linkage.BEVELS):
        out['bevel pair %g mm' % (members.ACROSS_MM * linkage.BEVELS[kind])] += count[kind]
    for kind in kinds.intersection(linkage.GEARS):
        out['spur pair 1:%.2f' % linkage.GEARS[kind]] += count[kind]


def _bearing(out, kinds):
    """What the links of the driven `kinds` turn in counted into `out`, each by its catalogue number (`materials.toml`: `plain`): the ankles' rods' two ends and their crosses, the trunk's two rods' crosses, forks and
    swivels, and the chest's two yokes."""
    from machine.body import linkage, mechatronics
    plain = mechatronics.materials()['plain']
    told = lambda row, where: '%s, %s' % (plain[row][0], where)
    rods = sum(len(linkage.joints(kind)) for kind in kinds.intersection(linkage.RODS))
    if rods:
        out[told('rod_end', "a rod end M%.0f, an ankle's rod's low end" % plain['rod_end'][7])] += rods
        out[told('eye', "a flanged bushing 8x10 mm, an ankle's lever's eye")] += 2 * rods
        out[told('cross', "a bushing 14x16 mm, the ankles' forks")] += rods
    trunk = len(TRUNK_RODS) if 'spine' in kinds else 0
    for row, where, many in (('pelvis_pin', "a bushing 16x18 mm, a trunk's rod's lower cross", 1), ('crank_pin', "a bushing 22x25 mm, a trunk's rod's upper cross", 1), ('stub', "a flanged bushing 10x12 mm, a trunk's rod's forks", 4),
                             ('swivel', "a bushing 8x10 mm, a trunk's rod's swivel", 1), ('thrust', "a thrust washer 8x15 mm, a trunk's rod's swivel", 1), ('journal', "a flanged bushing 20x23 mm, the chest's yokes", 1)):
        out[told(row, where)] += many * trunk


def _printed(out):
    """The build's prints counted into `out`, their filament and the bonds of those that sit on a bone."""
    from machine.body import mechatronics
    frame = mechatronics.robot().get('frame', {})
    for row in mechatronics.print_table().values():
        out['print, %s' % frame.get('print', 'printed')] += row['sides']
        out['filament %s, kg' % frame.get('print', 'printed')] += row['sides'] * row['kg']
        if row.get('bonded') and 'bond' in frame:
            out['bond, %s: a print on its bone' % frame['bond']] += row['sides']


def parts(lib=None):
    """[(part, count)] of the robot's purchased parts, the drives first."""
    from machine.body import mechatronics, skeleton
    from tools.sim import members
    out = collections.Counter()
    kinds = _driven(out, (mechatronics.library() if lib is None else lib)['gearboxes'])
    _tubes(out)
    _linked(out, kinds)
    _bearing(out, kinds)
    r, half, _z = skeleton.BEARING
    out['bearing %gx%g mm, the hips\' roll' % (members.ACROSS_MM * r, members.ACROSS_MM * half)] += 4
    out['pin %g mm, the hips\' trunnions' % (members.ACROSS_MM * (r - PIN_IN_M))] += 4
    out['pin %g mm, the ankles\' crosses' % (members.ACROSS_MM * skeleton.CROSS[1])] += 4
    out['pin %g mm, the trunk\'s roll' % (members.ACROSS_MM * skeleton.TRUNK_R['spine_roll'][0])] += 2
    _printed(out)
    from tools.sim import bushed
    out.update(bushed.parts())                           # a joint's own bushes, where its unit's bearing falls short
    return sorted(out.items())


def family_parts(n=3):
    """[(part, count)] with all carbon tubes consolidated into `n` stock sizes (`members.families`)."""
    from tools.sim import members
    base = [(p, c) for p, c in parts() if not p.startswith('tube ')]
    rows = [(m, members.judge(*m)) for m in members.members()]
    served = [s for s in members.spans(rows) if s[2] is not None]
    fams = members.families(served, most=max(n, 3))
    fam = fams[n - 1][0] if len(fams) >= n and fams[n - 1] else ()
    out = collections.Counter(dict(base))
    for name, length, (first, last) in served:
        k = next((i for i in fam if first <= i <= last), first)
        rr, t = members.TUBES[k]
        sides = 1 if name.startswith(('pelvis', 'spine', 'torso', 'neck', 'boom')) else 2
        out['tube %gx%g mm' % (members.ACROSS_MM * rr, 1e3 * t)] += sides
        out['tube %gx%g mm, m' % (members.ACROSS_MM * rr, 1e3 * t)] += sides * length
    return sorted(out.items())


def text():
    """The page's text: the build's parts counted, and how its frame is put together as its spec states it."""
    import textwrap
    from machine.body import mechatronics
    frame, table = mechatronics.robot().get('frame', {}), mechatronics.print_table()
    out = ['# Bill of materials (written by host/tools/sim/bom.py, not by hand)', '',
           'What the robot buys and prints, counted from its build',
           '(`machine/humanoids/%s.toml`, `machine/library/`)' % mechatronics.ROBOT,
           'and its printed frame (`machine/body/prints/`); written by', '`tools/sim/bom.py --write`.', '',
           '| count | part |', '| ---: | --- |']
    out += ['| %s | %s |' % ('%.2f' % count if part.endswith(AMOUNTS) else count, part) for part, count in parts()]
    if frame:
        glued = sum(row['sides'] for row in table.values() if row.get('bonded'))
        said = ["The limbs' bones are carbon tubes cut from stock, never prints.",
                'Every printed piece is of `%s`: %d pieces, each with walls %.2f mm deep round a gyroid core '
                'filled to %.0f %%; %s.' % (
                    frame['print'], sum(row['sides'] for row in table.values()), 1e3 * float(frame['wall_m']),
                    1e2 * float(frame['infill']),
                    'the pieces that bear printed solid, no core: ' + ', '.join(frame['solid']) if 'solid' in frame
                    else 'what a bearing piece needs past that is not yet in this count'),
                "A print that sits on a bone or on the foot's carbon plate is bonded there with %s: %d of them." % (
                    frame['bond'], glued),
                "A drive's housing where a band grips it is taken as %s with a wall of %.1f mm: a guess on the "
                "low side, till the bought drive's own is measured." % (
                    frame['housing'], 1e3 * float(frame['housing_wall_m']))]
        out += ['', '## The frame, as it is put together', '']
        out += [textwrap.fill(line, LINE_COLS, initial_indent='- ', subsequent_indent='  ') for line in said]
    return '\n'.join(out) + '\n'


def main():
    if '--write' in sys.argv[1:]:
        from tools.cores import written
        written(PAGE, text())
        print(PAGE)
        return 0
    got = parts()
    for part, count in got:
        print('%5s  %s' % ('%.2f' % count if part.endswith(AMOUNTS) else count, part))
    print('%d part types (%d with 3-tube family)' % (
        sum(1 for p, _c in got if not p.endswith(AMOUNTS)),
        sum(1 for p, _c in family_parts(3) if not p.endswith(AMOUNTS))))
    return 0


if __name__ == '__main__':
    sys.exit(main())

