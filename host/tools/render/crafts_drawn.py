#!/usr/bin/env python3
"""The crafts drawn of primitives, held still: nothing goes through the frame, the feet are lowest.

    python -X utf8 tools/render/crafts_drawn.py [CRAFT ...]      # what is wrong with each; 1 where something is
    lines = crafts_drawn.faults('quad')                          # a line each: the commit's hook asks this (`tools.dev.crafts_held`)

A quad, a helicopter, an ornithopter and an aerobat have no solids of their own, as the heliquad has (`heliquad_held`): what can be told of them standing still is told of
the faces they are drawn of. Their blades, their wings and their surfaces are turned through their whole ways and none may cross another, nor a part of the frame but the one it is
hung in; no two rotors' discs meet; the frame's lowest is its feet, as low as the physics stand it; a quad's arms bear its rotors at their most (`structural.judge`).
"""
import argparse
import importlib
import itertools
import math
import os
import sys
from typing import NamedTuple

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))


class Drawn(NamedTuple):

    """A craft as it is drawn: its drawing's module, what poses it and what gives its meshes, how many drives it has, whether its controls move what is drawn; what moves, in the
    order it is posed in, each with the frame's parts it is hung in; which parts it stands on, by which name the physics tell how low their feet's middles are, and which of the frame's axes is down, its sign with it."""

    module: str
    posed: str
    mesh: str
    drives: int
    steered: bool
    moves: tuple
    feet: tuple
    stands: str
    down: tuple


CRAFTS = {'quad': Drawn('coaxial.graphics.quadcopter', 'posed', 'mesh', 4, False, (('prop', ('hub', 'shaft')),) * 4, ('foot',), 'SKID_M', (1, -1.0)),
          'helicopter': Drawn('coaxial.graphics.helicopter', '_posed', 'heli_mesh', 2, False, (('main', ('hub', 'mast')), ('tail', ('hub', 'mast'))), ('skid',), 'SKID_M', (1, -1.0)),
          'ornithopter': Drawn('coaxial.graphics.ornithopter', 'posed', 'orni_mesh', 2, True, (('fore_l', ('sh_f', 'cross')), ('fore_r', ('sh_f', 'cross')), ('aft_l', ('sh_a', 'cross')), (
              'aft_r', ('sh_a', 'cross'))), ('claw',), 'SKID_M', (1, -1.0)),
          'aerobat': Drawn('coaxial.graphics.aerobat', 'posed', 'aero_mesh', 1, True, (('ail_l', ('wing',)), ('ail_r', ('wing',)), ('elev', ('hstab', 'stabspar')), ('rud', ('vfin', 'finpost', 'fuselage')), (
              'prop', ('spinner', 'shaft'))), ('wheel',), 'GEAR_MAIN_Z', (2, 1.0))}
#: How many places of a turn a blade is stood at, and the turn's angle one drive is ahead of the last, rad: no two rotors stand alike.
PLACES, AHEAD = 12, 0.7
#: How fast a drive is told to turn, rad/s: slowly, or its blades are drawn as the disc they sweep.
SLOW = 1.0
#: How far the drawn feet may be off the height the physics stand the craft at, m.
FEET_M = 0.005
#: The most of its strength a member may be asked, a share, with the build's own margin over it.
MOST = 1.0


def _ways(craft):
    """[(what the craft's controls are told, its drives' angle)]: its surfaces at every corner of their throws, a turn of its blades."""
    ends = [(1.0, *corner) for corner in itertools.product((-1.0, 1.0), repeat=3)] if craft.steered else [(1.0, 0.0, 0.0, 0.0)]
    angles = [2.0 * math.pi * k / PLACES for k in range(PLACES)]
    return [(told, angles[k % PLACES]) for k, told in enumerate(ends)] + [(ends[0], angle) for angle in angles]


def _stood(craft, told, angle):
    """[the faces of each thing that moves] of the craft, its controls and its drives so."""
    import numpy as np
    gfx = importlib.import_module(craft.module)
    rotors = [(angle + AHEAD * k, SLOW, 0.0, 0.0, 0.0) for k in range(craft.drives)]
    got = getattr(gfx, craft.posed)({'at': (0.0, 0.0, 0.0), 'turn': np.eye(3), 'controls': told}, rotors, False, 'shell')
    faces, mesh = np.asarray(got[0], float)[np.asarray(got[4]).astype(int)], getattr(gfx, craft.mesh)
    ends = np.cumsum([len(mesh('frame', 'shell').index)] + [len(mesh(kind).index) for kind, _seats in craft.moves])
    return [faces[low:high] for low, high in zip(ends, ends[1:])]


def _through(craft):
    """[a line]: what goes through what as it moves: a part of the frame it is not hung in, or another thing that moves."""
    import numpy as np
    from tools.render import clips
    frame = getattr(importlib.import_module(craft.module), craft.mesh)('frame', 'shell')
    of = np.concatenate([np.full(high - low, k) for k, (low, high) in enumerate(frame.spans)])[frame.index[:, 0]]
    still = [(name, clips.boxed(frame.corners[frame.index[of == k]])) for k, name in enumerate(frame.parts)]
    found = {}
    for told, angle in _ways(craft):
        moving = [(kind, seats, clips.boxed(faces)) for (kind, seats), faces in zip(craft.moves, _stood(craft, told, angle))]
        asked = [(kind, name, faces, part) for kind, seats, faces in moving for name, part in still if not name.startswith(seats)]
        asked += [(one[0], two[0], one[2], two[2]) for one, two in itertools.combinations(moving, 2)]
        for kind, name, faces, part in asked:
            crossed = clips.cut(faces, part)
            if crossed:
                found[kind, name] = max(found.get((kind, name), 0), crossed)
    return ['%s goes through %s: %d faces' % (*pair, many) for pair, many in sorted(found.items())]


def _footed(name, craft):
    """[a line]: feet that are not the frame's lowest, or not as low as the physics stand it."""
    gfx, flown = importlib.import_module(craft.module), importlib.import_module('machine.aircraft.' + name)
    frame, (axis, way) = getattr(gfx, craft.mesh)('frame', 'shell'), craft.down
    low = {part: float((way * frame.corners[a:b, axis]).max()) for part, (a, b) in zip(frame.parts, frame.spans)}
    least, stands = max(low, key=lambda part: low[part]), getattr(flown, craft.stands) + flown.FOOT_M
    out = [] if least.startswith(craft.feet) else ['its lowest part is %s, no foot' % least]
    return out + ([] if abs(low[least] - stands) <= FEET_M else ['it is drawn down to %.0f mm, the physics stand it on %.0f' % (1e3 * low[least], 1e3 * stands)])


def _apart(name):
    """[a line]: a quad's rotors whose discs meet."""
    if name != 'quad':
        return []
    from machine.aircraft import quad
    return ['the discs of rotors %d and %d meet' % (a, b) for (a, at), (b, to) in itertools.combinations(enumerate(quad.ROTOR_AT), 2) if math.dist(at, to) < 2.0 * quad.DISC_R]


def _borne(name):
    """[a line]: a quad's arm that does not bear its rotor at its most, a flat bar of carbon on edge between the plates and the pad. known(form: a bar bent across its
    thickness)."""
    if name != 'quad':
        return []
    from coaxial.graphics import quadcopter
    from machine.aircraft import pull, quad
    from machine.body import structural
    wide, thick, long = quadcopter.K * quadcopter.ARM_W, quadcopter.K * quadcopter.PLATES[5], math.hypot(*quad.ROTOR_AT[0])
    top = pull.top(1.0, pull.I_WEP, wep=1.0)
    most = quad.K_THRUST * top * top
    stress, _deg = structural.judge('arm', 'bend', long, most * long, (structural.plate(wide, thick), 0.0, wide * thick), structural.CARBON, 0.5 * thick)
    return [] if structural.MARGIN * stress <= MOST else ['its arms stand %.0f %% of what they may under %.0f N' % (100.0 * structural.MARGIN * stress, most)]


def faults(name, _jobs=None):
    """[a line] of all that is wrong with the craft `name`."""
    craft = CRAFTS[name]
    return _through(craft) + _footed(name, craft) + _apart(name) + _borne(name)


def main(argv=None):
    from tools.dev import background
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('crafts', nargs='*', choices=[*CRAFTS, []], help='the crafts; all where none is told')
    args = parser.parse_args(argv)
    background.held(background.EACH_GB)
    found = {name: faults(name) for name in args.crafts or CRAFTS}
    for name, lines in found.items():
        print('%s: %s' % (name, '; '.join(lines) or 'nothing found wrong'))
    return int(any(found.values()))


if __name__ == '__main__':
    sys.exit(main())
