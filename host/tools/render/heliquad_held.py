#!/usr/bin/env python3
"""The heliquad's mechanics held still: solids, crossings, prints, poles, linkage, legs, strength.

    python -X utf8 tools/render/heliquad_held.py [CHECK ...]    # each check and what it found; 1 where one stands
    lines = heliquad_held.faults()                              # what is wrong, a line each: the commit's hook asks this (`tools.dev.crafts_held`)

Every body is one closed solid, and no finite element is run before that holds; no part stands in another, at rest or with the blades pitched as far as they go and the eyes turned to their ends; no print asks for a support; no bare metal of one pole is near
another's; its bows bear a hard landing; the frame bears its rotors at their most, and gives no more than a flight can fly on.
"""
import argparse
import functools
import itertools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.aircraft import heliquad_form as form  # noqa: E402
from machine.errors import MachineError  # noqa: E402
from tools.dev import background, heavy  # noqa: E402

#: The parts that are made to stand in one another, by kind, and why.
MEANT = {('belt', 'pulley'): 'its teeth are in the pulley\'s', ('belt', 'pinion'): 'its teeth are in the pinion\'s', ('serial brown', 'serial yellow'): 'a twisted pair touches all the way',
         ('line brown', 'line yellow'): 'a twisted pair touches all the way', ('lug plus', 'power plus'): 'crimped', ('lug minus', 'power minus'): 'crimped', ('phase lug', 'phase'): 'crimped',
         ('boot plus', 'power plus'): 'a soft boot on its lead', ('boot minus', 'power minus'): 'a soft boot on its lead', ('phase boot', 'phase'): 'a soft boot on its lead'}
#: What a process that tries pairs takes, and what the whole may, GB.
WORKER_GB, MOST_GB = 1.5, 6.0
#: The least air from any bare metal of a pole to what is another's, mm: 63 V ask 0.6 between bare conductors on a board (IPC-2221), and its own two supply terminals stand 0.7 apart.
AIR = 1.0
#: What the frame may give: its twist from boom to boom in a whole turn, deg; its first swing, Hz.
TWIST, SWING = 2.0, 15.0
#: How near the modes its flight steps (`machine.aircraft.heliquad.flex_rows`) are to be to the frame's own as it stands, a share.
STEPPED = 0.01
#: No body of it is longer any way, mm: a boom's 500 and the hull's 900 with room to spare.
LONGEST = 1200.0


@functools.cache
def _closed():
    """[a line]: the bodies that are not one closed, valid solid each (`cad.sound`), asked once a process."""
    from tools.render import cad, heliquad_solid
    out = []
    for name, bodies in heliquad_solid.bodies().items():
        for k, body in enumerate(bodies):
            try:
                cad.sound(body.solid(), LONGEST, '%s %d' % (name, k))
            except MachineError as said:
                out.append(str(said))
    return out


def closing(_jobs=None):
    """[a line]: what of the craft is no closed solid."""
    return list(_closed())


def crossing(jobs=None):
    """[a line]: the parts that stand in one another."""
    from tools.render import crossings, heliquad_solid
    hits = crossings.found(heliquad_solid.bodies, MEANT, background.workers(WORKER_GB, jobs, 4))
    return ['%s stands in %s by %.1f mm3' % (hit.one, hit.other, hit.mm3) for hit in hits]


def hanging(_jobs=None):
    """[a line]: the prints that ask for a support, are too large, or are not one whole body."""
    from tools.render import heliquad_prints
    return heliquad_prints.wrong()


def _poles():
    """{a pole: [(its piece, whether it is bare, its body)]}: the supply's two, the three phases at each board, and the sinks."""
    from tools.render import heliquad_solid
    held = heliquad_solid.bodies()
    pieces = {pole: [('%s %s' % (kind, pole), kind != 'power') for kind in ('lug', 'screw', 'power')] for pole in ('plus', 'minus')}
    pieces.update({'phase %d' % k: [('phase lug %d' % k, True), ('phase screw %d' % k, True), ('phase %d' % k, False)] for k in range(3)})
    pieces['sink'] = [('%s%d' % (kind, k), True) for kind in ('sink', 'standing') for k in range(len(form.ROTORS))]
    return {pole: [(name, bare, body) for name, bare in named for body in held.get(name, ())] for pole, named in pieces.items()}


def nearing(_jobs=None):
    """[a line]: bare metal of one pole nearer than AIR to another's: a lug, a screw or a sink, and any lead of another pole. The kernel measures those alone whose faces as they
    are drawn may come so near: it takes most of a second a pair."""
    from tools.render import clips, heliquad_solid
    out, gap = [], 1e-3 * (AIR + 2.0 * heliquad_solid.FINE)
    poles = {pole: [(name, bare, body, clips.boxed(1e-3 * body.faces)) for name, bare, body in pieces] for pole, pieces in _poles().items()}
    for ones, others in itertools.combinations(poles.values(), 2):
        for (one, bare, body, drawn), (other, bared, to, over) in itertools.product(ones, others):
            if (bare or bared) and clips.near(drawn, over, gap):
                air = body.solid().distance(to.solid())
                out += ['%s and %s stand %.2f mm apart' % (one, other, air)] if air < AIR else []
    return sorted(set(out))


def _moved(turned, pitches, aim):
    """({a part: its bodies}, the names of those that have moved) of the craft, its motors `turned` rad on, its blades pitched `pitches` rad, its eyes' two servos at `aim`."""
    import cadquery as cq
    import numpy as np
    from coaxial.graphics import eyes_moved, heliquad_moved
    from machine.aircraft import gimbal
    from tools.render import crossings, heliquad_solid
    held, joints = dict(heliquad_solid.bodies()), {}
    for name in held:
        at = heliquad_moved.moves(name)
        if at:
            joints[name] = at
    where: dict[Any, Any] = {row: at for row, *at in zip(heliquad_moved.rows(), *heliquad_moved.placed(turned, pitches))}
    middle = np.array(form.looks_from())
    for look, stage in zip(eyes_moved.LOOKS, gimbal.stages(*aim)):
        turn = np.array(stage)
        where[look, 0] = turn, middle - turn @ middle

    def stood(body, turn, spot):
        """A body turned and moved."""
        place = cq.Location(cq.Plane(origin=tuple((1e3 * spot).tolist()), xDir=tuple(turn[:, 0].tolist()), normal=tuple(turn[:, 2].tolist())))
        return crossings.Body(body.faces @ turn.T + 1e3 * spot, lambda: body.solid().moved(place))
    for name, at in joints.items():
        held[name] = [stood(body, *where[at]) for body in held[name]]
    return held, frozenset(joints)


#: Two places the motors stand in while the ends of the pitch are looked at, rad: the rods and the levers do not know of it, the discs do.
STOOD = (0.4, 2.1)


def _ends():
    """[(what is told, its motors' angles, its blades' pitches, its eyes' servos)]: the blades pitched as far as they go either way, and the eyes to every end of theirs."""
    from machine.aircraft import gimbal
    from machine.body import mechatronics
    most, many = math.radians(float(mechatronics.crafts()['heliquad']['linkage_deg'])), len(form.ROTORS)
    (left, right), (down, up) = gimbal.seated('heliquad').ends or ((0.0, 0.0),) * 2
    return [('pitched %s, the eyes %s and %s' % (pitched, aside, over), [STOOD[k % len(STOOD)]] * many, [way * most] * many, aim) for k, (pitched, way, aside, over, aim) in enumerate((
        ('up', 1.0, 'left', 'down', (left, down)), ('down', -1.0, 'right', 'up', (right, up)), ('up', 1.0, 'right', 'down', (right, down)), ('down', -1.0, 'left', 'up', (left, up))))]


def ending(_jobs=None):
    """[a line]: what a part that moves stands in at the ends of its way."""
    from tools.render import crossings
    out = []
    for said, turned, pitches, aim in _ends():
        parts, moving = _moved(turned, pitches, aim)
        out += ['%s: %s stands in %s by %.1f mm3' % (said, hit.one, hit.other, hit.mm3) for hit in crossings.found(parts, MEANT, among=moving)]
    return out


def asked(lying=False):
    """What a print of the frame may be asked, MPa: what its filament bears across its layers, its weakest way, or along them where it is printed `lying` in its loads' plane, with the
    water it takes up in a room, over the parts' margin."""
    from machine.body import mechatronics, structural
    along, across, *_stiff, wet = mechatronics.materials()['filament']['paht_cf']
    return float(along if lying else across) * (1.0 - float(wet)) / structural.MARGIN


def landing(_jobs=None):
    """[a line]: what a hard landing asks of the bows over what it may."""
    from machine.body import mechatronics
    from tools.render import heliquad_gear as gear
    (mpa, mm), most = gear.landed(float(mechatronics.crafts()['heliquad']['mass_kg'])), asked(lying=True)
    return ['a landing at %.1f m/s asks %.0f MPa of a bow, %.0f at the most: its feet give %.0f mm' % (gear.LANDS, mpa, most, mm)] if mpa > most else []


def bearing(_jobs=None):
    """[a line]: what the frame is asked over what it may be, and the modes its flight steps where they are no longer its own; its finite elements are run
    once every part is a closed solid."""
    import numpy as np
    from machine.aircraft.heliquad import arms
    from tools.render import heliquad_flexed, heliquad_frame
    if _closed():
        return ['no finite elements are run: %d bodies are no closed solid' % len(_closed())]
    row, most = heliquad_frame.judged(), asked()
    out = ['%s: a print bears %.0f MPa, %.0f at the most' % (load, mpa, most) for load, mpa in row['mpa'].items() if mpa > most]
    out += ['a whole turn twists it %.2f deg, %.1f at the most' % (row['twist']['turn'], TWIST)] if abs(row['twist']['turn']) > TWIST else []
    out += ['it swings at %.0f Hz, %.0f at the least' % (row['hz'][0], SWING)] if row['hz'][0] < SWING else []
    now, laid = heliquad_flexed.reduced(), arms.rows()
    off = max(float(np.abs(np.asarray(now[key]) - laid[key]).max() / np.abs(now[key]).max()) for key in ('hz', 'give'))
    return out + (['the modes its flight steps are %.0f %% off its own: heliquad_flexed.py --write' % (100.0 * off)] if off > STEPPED else [])


CHECKS = {'solids': closing, 'parts': crossing, 'prints': hanging, 'poles': nearing, 'ends': ending, 'legs': landing, 'frame': bearing}


def faults(jobs=None, checks=tuple(CHECKS)):
    """[a line] of all that is wrong."""
    from tools.render import heliquad_solid
    heliquad_solid.built(jobs)
    return ['%s: %s' % (name, line) for name in checks for line in CHECKS[name](jobs)]


def main(argv=None):
    import time
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('checks', nargs='*', choices=[*CHECKS, []], help='those alone; all where none is told')
    parser.add_argument('--jobs', type=int, default=None, help='processes at once')
    args, wrong = parser.parse_args(argv), 0
    heavy.turn(MOST_GB, 'heliquad_held')
    background.held(MOST_GB)
    for name in args.checks or CHECKS:
        started, lines = time.perf_counter(), faults(args.jobs, (name,))
        wrong += len(lines)
        print('%-7s %5.1f s  %s' % (name, time.perf_counter() - started, '\n               '.join(lines) or 'nothing found wrong'), flush=True)
    return int(bool(wrong))


if __name__ == '__main__':
    sys.exit(main())
