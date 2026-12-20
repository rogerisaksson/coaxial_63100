#!/usr/bin/env python3
"""Each joint's own bearing where its drive's cannot bear it: flanged bushes in its housings' fit.

    python -X utf8 tools/sim/bushed.py        # the build's joints: their loads, their bushes, pressures, drag

`crossed` tells what crossed each joint of the build's loads (`mechatronics.load_table`) along the joint's axis,
across it and about the two axes across it, beside what its drive's own output bearing may bear as its maker
states it (its gearbox's `bearing_n`). A joint on its own axis that bore more is `sized`: its loads at the
structural margin - a moment about a neighbour joint's axis no less than that neighbour's drive's peak, and
each moment taken where the faces lie (`_plane`), the forces across by their lever from the joint's anchor - on a
pair of printed flanged bushes (`machine.solver.bushes`, `materials.toml`'s `[bushes]`) inside the fit between
the two links' housings: the outgoing link's hub is a cap over a collar of the incoming link's housing round
the unit's nose, a flange at the cap's rim caught between that housing's wall and a printed keeper ring, tied
through the wall by screws into heat-set inserts set from the wall's far side. A flanged bush bears on the collar
and on the wall, a flat ring of the same on the keeper, a steel shim under each face and a steel band round the
collar - each on a layer of hard elastomer, which gives where a blow lands and spreads it. No yoke goes round the
housing; the unit hangs on the hub, afloat, and bears none of it. `parts` counts what that takes for the bill of
materials.
"""
import math
import os
import sys
from typing import NamedTuple

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The step a flange's face is widened and a keeper thickened by, m. A keeper's ties' thread is the fit's
#: (`machine.body.fits.TIE`, `materials.toml`'s `[fasteners]`: the clearance bore, the insert's bore and length).
STEP_M = 0.0005
#: A sleeve's length is laid up to a whole half millimetre, so many to the metre; what tells a radius in m as its diameter
#: in mm.
HALVES_PER_M, ACROSS_MM = 2e3, 2e3


def _joints():
    """{kind: (a joint of that kind, its axis's index, [(a neighbour joint of its segment, that one's axis)])}."""
    from machine.body.figure import SEGMENTS
    out = {}
    for segment in SEGMENTS:
        rows = [(j, 'xyz'.index(axis)) for j, axis, _way in segment[2]]
        for j, k in rows:
            kind = j.split('_', 1)[1] if j.startswith(('left_', 'right_')) else j
            out.setdefault(kind, (j, k, [row for row in rows if row[0] != j]))
    return out


def _plane(name, deep):
    """How far along its axis a joint's faces lie from its anchor, m: its drive's hub's near end where the build
    lays it (`skeleton.cans`), `deep` m in - past the housing's wall and the bush's flange. The loads are told at
    the anchor (`legload`): a force across the axis tips the faces by this lever as well."""
    from machine.body import skeleton
    from machine.body.figure import SEGMENTS
    parent, anchor = next((s[1], s[3]) for s in SEGMENTS if name in [j for j, *_ in s[2]])
    (_j, _rides, body, _axis, _r, _half), (_j, rides, hub, axis, _r, half) = [c for c in skeleton.cans() if c[0] == name][-2:]
    at, back = (sum(p * a for p, a in zip(point, axis)) for point in (hub, body))
    way = 1.0 if at > back else -1.0
    home = sum(p * a for p, a in zip(anchor, axis)) if rides == parent else 0.0
    return at - way * (half - deep) - home


def crossed(table=None):
    """{joint: (along N, across N, tilt N m, its unit's own (along, across) N or None)}: what crossed each joint
    of the build's loads (`mechatronics.load_table`, or `table`) along the joint's own axis, across it and about
    the two axes across it - a bearing on that axis bears all three -, beside what its drive's own output bearing
    may bear as its maker states it (its gearbox's `bearing_n`; a moment no maker states), None where none is."""
    from machine.body import drives, mechatronics
    boxes, joints, out = mechatronics.library()['gearboxes'], _joints(), {}
    for joint, row in (mechatronics.load_table() if table is None else table).items():
        k, may = joints[joint][1], boxes[drives.STACKS[joint][1]].get('bearing_n')
        force, moment = ([abs(float(v)) for v in row[key]] for key in ('force', 'moment'))
        out[joint] = (force[k], math.hypot(*(force[i] for i in range(3) if i != k)),
                      math.hypot(*(moment[i] for i in range(3) if i != k)), tuple(may) if may else None)
    return out


class Stock(NamedTuple):

    """What every fit is made of: the bushes' print's pressure Pa and friction, the housings' print's bending across its
    layers and along them Pa; a bush's wall, its least length, its shims' band, its play and its elastomer's layer m; that
    elastomer's modulus Pa and most strain; the load the faces are shimmed to bear N; a tie's clearance bore m, what its
    insert holds N, the fewest ties."""

    allow: float
    mu: float
    layers: float
    grain: float
    wall: float
    least: float
    band: float
    play: float
    pad: float
    soft: float
    strain: float
    seat: float
    clear: float
    hold: float
    ties: int


def _stock():
    """The build's Stock (`materials.toml`'s `[bushes]` and `[fasteners]`)."""
    from machine.body import fits as mounts, mechatronics, structural
    from tools.render import knee_loads as kl
    told = mechatronics.materials()['bushes']
    wall, least, band, play, pad = (float(told[key]) for key in ('wall_m', 'least_m', 'band_m', 'play_m', 'pad_m'))
    clear, bore, deep = (1e-3 * float(v) for v in mechatronics.materials()['fasteners'][mounts.TIE])
    return Stock(1e6 * float(told['printed'][0]), float(told['printed'][2]), 1e6 * kl.ACROSS * structural.PAHT_CF[2],
                 1e6 * structural.PAHT_CF[2], wall, least, band, play, pad, 1e6 * float(told['elastomer'][0]),
                 float(told['elastomer'][1]), float(told['seat_n']), clear,
                 math.pi * bore * deep * 1e6 * kl.TAU_P,     # an insert's grip: its side at the print's shear, N
                 int(told['ties']))


def _own(joint, name, along, across, may):
    """Whether `joint` (`name` one of its kind), that bore `along` and `across` N, asks a bearing of its own: it turns on its
    own axis, on a unit whose maker states what its bearing may bear (`may`) and whose nose is told, and bore more."""
    from machine.body import drives, linkage, mechatronics
    row = mechatronics.library()['gearboxes'][drives.STACKS[joint][1]]
    return not (may is None or 'nose_m' not in row or linkage.lever(name) != 1.0 or (along <= may[0] and across <= may[1]))


def _borne(name, k, beside, row, reach, loads):
    """((along, across, tilt) at the margin, the tilt N m the joint bore, the most a crash asked of those or None): the
    `loads` (along, across) of joint `name` about its axis `k` and its table's `row` taken to its faces, `reach` m off its
    anchor, a moment about a neighbour's axis (`beside`) no less than that one's drive's peak."""
    from machine.body import drives, structural
    force, bore = ([abs(float(v)) for v in row[key]] for key in ('force', 'moment'))
    moment = list(bore)
    for other, axis in beside:                               # a neighbour's drive's own peak tilts this joint
        moment[axis] = max(moment[axis], drives.peak(other))
    i, j = (n for n in range(3) if n != k)                   # at the faces: each force across by its lever as well
    tilt, tipped = (math.hypot(m[i] + reach * force[j], m[j] + reach * force[i]) for m in (bore, moment))
    most = (structural.MARGIN * loads[0], structural.MARGIN * loads[1], structural.MARGIN * tipped)
    fell = [abs(float(v)) for v in row.get('crash', ())]
    crash = fell and max(fell[k] / most[0], math.hypot(fell[i], fell[j]) / most[1],
                         math.hypot(fell[3 + i] + reach * fell[j], fell[3 + j] + reach * fell[i]) / most[2])
    return most, tilt, crash or None


def _faces(most, journal, of):
    """(the cap's rim's wall, the faces' inner and outer radius, m) that bear `most` (along, across, tilt) round `journal` m,
    made of Stock `of`: past the bush's wall and the rim's, wide enough that the elastomer under the shims bears it."""
    from machine.solver import bushes
    from tools.render import knee_loads as kl
    rim = bushes.rim(most[2], 0.5 * journal + of.wall, of.layers, 1e-3 * kl.WALL, STEP_M)      # bent across its layers
    inner = 0.5 * journal + of.wall + rim
    outer = bushes.flange(most[0], most[2], inner, of.allow, of.least, STEP_M)
    while bushes.give(bushes.edge(most[0], most[2], inner, outer), of.soft, outer - inner, of.pad)[0] > of.strain:
        outer += STEP_M
    return rim, inner, outer


def _fitted(most, journal, hang, of):
    """What `sized` tells of a fit that bears `most` (along, across, tilt) round `journal` m, its unit hung as `hang`, made of
    Stock `of`, and its faces' mean radius m: all that follows from the loads alone."""
    from machine.solver import bushes
    from tools.render import knee_loads as kl
    rim, inner, outer = _faces(most, journal, of)
    long = math.ceil(HALVES_PER_M * bushes.width(most[1], journal, of.allow, of.least)) / HALVES_PER_M
    edge, pull = bushes.edge(most[0], most[2], inner, outer), bushes.pull(most[0], most[2], inner, outer)
    faces = bushes.give(edge, of.soft, outer - inner, of.pad)
    sleeve = bushes.give(most[1] / (journal * long), of.soft, long, of.pad)
    lever = 0.5 * (outer - inner) + 0.5 * of.clear + of.play
    thick = bushes.keeper(edge, outer - inner, 0.5 * (outer - inner), of.grain, of.least, STEP_M)
    keeper = bushes.keeper(edge, outer - inner, lever, of.grain, of.least, STEP_M)
    front = hang[0] + 2.0 * (of.pad + of.band + of.wall) + thick     # the wall; a shim on its elastomer either face
    return {'loads': most, 'journal': journal, 'long': long, 'rim': rim, 'flange': (2.0 * inner, 2.0 * outer),
            'thick': thick, 'pressure': (most[1] / (journal * long), edge), 'pull': pull,
            'ties': bushes.ties(pull, of.hold, of.ties), 'keeper': keeper,
            'ring': (inner + of.play, outer + of.play + of.clear + 1e-3 * kl.WALL, front, front + keeper),
            'idle': 2.0 * of.mu * of.seat * bushes.mean(inner, outer), 'stiff': most[2] * outer / faces[1],
            'give': (faces[1], sleeve[1]), 'strain': (faces[0], sleeve[0]), 'play': faces[1] / outer,
            'hung': hang}, bushes.mean(inner, outer)


def sized(table=None):
    """{joint: {'loads': (along N, across N, tilt N m) at the margin, 'journal': the collar's diameter with its
    band m - the bush's bore -, 'long': its sleeve's length m, 'rim': the cap's rim's wall m - the tilt's way,
    bent across the print's layers -, 'flange': the faces' (inner, outer) diameters m, past that rim, 'thick': the
    cap's flange's thickness m, 'pressure': (the sleeve's, the faces' edge's) Pa, 'pull': N on the keeper's ties,
    'ties': how many hold it - an insert's hold its grip's area at the print's shear, an estimate -, 'keeper': the
    printed keeper's thickness m, 'ring': that keeper as it stands round the cap, still - (inner radius, outer
    radius, from, to) m, along the axis from the unit's body's face -, 'lever': the faces' plane off the joint's
    anchor m, 'drag': N m about the axis at the most the joint bore of each, no margin, 'idle': N m the faces drag
    at rest by the load they are shimmed to bear, 'stiff': N m a rad the fit holds the link against tipping at
    the margin, 'give': how far the
    elastomer gives at the margin (under the faces' edge, under the sleeve) m, 'strain': its strain there - the
    faces widened till it bears that -, 'play': rad the link tips by that give, 'crash': the most a crash on the
    floor asked (the table's `crash`) of what the fit is sized for - along, across or tilting, whichever is most;
    None where none is told -, 'hung': (the housing's front wall its unit hangs in m, rad the unit winds in it at
    its momentary torque - `machine.body.fits`)}}: each joint on its own axis whose loads pass its unit's own
    bearing (`crossed`)."""
    from machine.body import drives, fits as mounts, mechatronics
    from machine.solver import bushes
    from tools.render import knee_loads as kl
    lib, of = mechatronics.library()['gearboxes'], _stock()
    joints, loads, out = _joints(), mechatronics.load_table() if table is None else table, {}
    for joint, (along, across, _tilt, may) in crossed(loads).items():
        name, k, beside = joints[joint]
        if not _own(joint, name, along, across, may):
            continue
        row = lib[drives.STACKS[joint][1]]
        hang = mounts.hung(row)                              # the front wall the unit hangs in, its wind there
        reach = abs(_plane(name, hang[0] + of.pad + of.band + of.wall))
        most, tilt, crash = _borne(name, k, beside, loads[joint], reach, (along, across))
        journal = float(row['nose_m'][0]) + 2.0 * (of.play + 1e-3 * kl.WALL + of.pad + of.band)
        fit, mean = _fitted(most, journal, hang, of)
        out[joint] = {**fit, 'lever': reach, 'drag': bushes.drag(of.mu, tilt, across, along, 0.5 * journal, mean), 'crash': crash}
    return out


def parts():
    """Counter of what the build's joints' own bearings take, both sides': a joint's printed flanged bush and its
    flat ring, the steel band round its journal (m), a steel shim under each face, the hard elastomer under each
    shim and under the band (m), its keeper's ties - a screw and a heat-set insert each -, the aluminium disc on its
    unit's flange. Every joint on one kind of unit is built as the widest of them is sized: one fit a unit, the
    fewest variants. Every drive on a unit that hangs in its housing's wall (`machine.body.fits`) takes its
    mount's screws, each in its bush of hard elastomer."""
    import collections
    from machine.body import drives, fits as mounts, mechatronics
    from machine.body.figure import JOINTS
    out, told = collections.Counter(), mechatronics.materials()['bushes']
    band, pad, disc = float(told['band_m']), 1e3 * float(told['pad_m']), 1e3 * float(told['disc_m'])
    fits, widest = sized(), {}
    for joint, got in fits.items():
        unit = drives.STACKS[joint][1]
        widest[unit] = max(widest.get(unit, got), got, key=lambda fit: fit['flange'][1])
    for joint in fits:
        n, got = sum(1 for j in JOINTS if drives.kind(j) == joint), widest[drives.STACKS[joint][1]]
        faces = tuple(1e3 * v for v in got['flange'])
        out['flanged bush %g mm, flange %g, %g long, printed of a tribological filament' % (
            1e3 * got['journal'], faces[1], 1e3 * got['long'])] += n
        out['flat ring %gx%g mm, printed of a tribological filament' % faces] += n
        out["shim ring %gx%g mm, steel: a face's" % faces] += 2 * n
        out['ring %gx%g mm, %g thick, printed of a hard elastomer: under a shim' % (faces + (pad,))] += 2 * n
        out["liner %g mm thick, %g wide, printed of a hard elastomer: under a journal's band, m" % (
            pad, 1e3 * got['long'])] += n * math.pi * got['journal']
        out["screw %s, a keeper's tie" % mounts.TIE] += n * got['ties']
        out['insert %s, heat-set' % mounts.TIE] += n * got['ties']
        out['steel band %g mm, a journal\'s, m' % (1e3 * band)] += n * math.pi * got['journal']
        out["disc %g mm on a unit's flange, aluminium" % disc] += n
    for joint in JOINTS:
        row = mechatronics.library()['gearboxes'][drives.STACKS[drives.kind(joint)][1]]
        if not drives.passive(joint) and 'mount' in row:
            count, _circle, thread = row['mount']
            long = 1e3 * mounts.hung(row)[0]
            out["bush %g mm long, a top hat printed of a hard elastomer: a unit's mount's" % long] += count
            out["screw %s, shouldered: a unit's mount's" % thread] += count
    return out


def main(argv=None):
    from machine.body import mechatronics
    allow = float(mechatronics.materials()['bushes']['printed'][0])
    for joint, (along, across, tilt, may) in crossed().items():
        print('%-10s along %5.0f | across %5.0f N | tilt %4.0f N m | its unit %s' % (
            joint, along, across, tilt, 'states none' if may is None else 'bears %.0f | %.0f N: x%.2f' % (
                may + (min(may[0] / max(along, 1e-9), may[1] / max(across, 1e-9)),))))
    for joint, got in sized().items():
        print('%-10s tilt %4.0f N m at its faces %3.0f mm off; bush on %g mm, %g long, rim %.1f, faces %g..%g: '
              '%.1f | %.1f MPa of %.0f at the margin; flange %.1f, keeper %.1f mm out to %.0f, %.1f mm deep, on %d '
              'ties, %.1f kN; drag %.1f N m at the most it bore, %.1f at rest; holds %.0f kN m/rad, gives %.2f mm at '
              '%.0f %%, tips %.1f mrad; its unit hangs in %.1f mm of wall, winds %.1f mrad%s' % (
                  joint, got['loads'][2], 1e3 * got['lever'], 1e3 * got['journal'], 1e3 * got['long'],
                  1e3 * got['rim'], 1e3 * got['flange'][0], 1e3 * got['flange'][1], 1e-6 * got['pressure'][0],
                  1e-6 * got['pressure'][1], allow, 1e3 * got['thick'], 1e3 * got['keeper'], ACROSS_MM * got['ring'][1],
                  1e3 * got['ring'][3], got['ties'], 1e-3 * got['pull'], got['drag'], got['idle'],
                  1e-3 * got['stiff'], 1e3 * got['give'][0],
                  1e2 * got['strain'][0], 1e3 * got['play'], 1e3 * got['hung'][0], 1e3 * got['hung'][1],
                  '; a crash asked x%.2f of that' % got['crash'] if got['crash'] else ''))
    return 0


if __name__ == '__main__':
    sys.exit(main())
