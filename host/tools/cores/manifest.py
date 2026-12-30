#!/usr/bin/env python3
"""The robot's orthokinematic manifest: what a text's numbers move, as Lisp, of its build and figure.

    python tools/cores/manifest.py --write     # lisp/humanoid/builds/<robot>.manifest.lisp
    page = manifest.text()                     # what the file holds, laid anew

A text asks a mode's target in its unit, its stiffness and damping in N/m and N s/m of the mass
the mode moves (`machine.law.modal`). The robot's manifest gives each mode's unit, mass and resting spring,
its body's statics, and each drive's parts, ratio, peak, speed and range - of its build's file
(machine/humanoids, `machine.body.mechatronics`) and its figure laid on its loop (`sprung.laid`).
`ortho` compiles it (`defrobot`, `machine.body.defrobot.read`); test_mirrors holds the file to this.
"""
import math
import os
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.cores import written

#: A build's manifest in lisp/humanoid/builds, by its name.
PAGE = '%s.manifest.lisp'
NOTICE = 'The robot\'s orthokinematic manifest: written by host/tools/cores/manifest.py, not by hand.'


def path(robot=None):
    """Where the robot's manifest is written."""
    from machine.body import mechatronics
    return os.path.join(REPO, 'host', 'lisp', 'humanoid', 'builds', PAGE % (robot or mechatronics.ROBOT))


def laid() -> dict[str, Any]:
    """{robot, body, modes, drives}: its manifest's numbers, its figure laid on its loop."""
    from machine.body import drives, mechatronics
    from machine.law import hollow, latent, modal
    from machine.texts import ortho
    from machine.process import sprung
    from machine.body.figure import JOINTS
    _world, body_wbc, *_mid, fr, rest, _rest_y = sprung.statics_laid()
    # its knee a straight back's, the one its texts fold its seats and its beds from (`seated_geom.axial`) and its law
    # bends from wherever the hollow is gone: a stance's 2 degrees told, a seat's texts and its law stood 4 apart
    body = (('mass', body_wbc.mass), ('weight', fr[modal.WEIGHT]), ('com_height', fr[modal.H0]),
            ('omega', fr[modal.OMEGA]), ('leg', modal.LEG_M), ('stance_width', 2.0 * fr[modal.W0]),
            ('knee', math.degrees(hollow.knee(fr))))
    modes = [('mode_' + name, fr[modal.UNIT][i], fr[modal.MASS][i], rest[latent.K][i], rest[latent.D][i])
             for i, name in enumerate(ortho.MODES)]
    build = mechatronics.robot()
    rows = []
    for joint in JOINTS:
        if drives.passive(joint):
            continue
        kind = drives.kind(joint)
        motor, box, inverter = build['stacks'][kind]
        rows.append((joint, kind, motor, box, inverter, drives.ratio(joint), drives.peak(joint),
                     drives.speed(joint), drives.travel(joint)))
    return {'robot': mechatronics.ROBOT, 'body': body, 'modes': modes, 'drives': rows}


def text(done=None):
    """The manifest's text."""
    done = done or laid()
    lines = [';; ' + NOTICE,
             ';; Units: m, kg, s, N; a mode\'s unit m or rad, its mass kg, its stiffness N/m and damping',
             ';; N s/m of that mass; a drive\'s peak N m at its joint, speed deg/s, its travel deg where it stops.',
             '(defrobot %s' % done['robot'],
             '  (body %s)' % ' '.join('(%s %.4g)' % kv for kv in done['body'])]
    lines += ['  (mode %s (unit %.4g) (mass %.4g) (stiffness %.4g) (damping %.4g))' % row for row in done['modes']]
    lines += ['  (drive %s (kind %s) (motor %s) (gearbox %s) (inverter %s) (ratio %.4g) (peak %.4g) (speed %.4g)%s)'
              % (row[:8] + (' (range %.4g %.4g)' % row[8] if row[8] else '',)) for row in done['drives']]
    return '\n'.join(lines) + ')\n'


if __name__ == '__main__' and '--write' not in sys.argv[1:]:
    sys.exit(__doc__)
if __name__ == '__main__':
    page = text()
    written(path(), page)
    print('%s: %d lines' % (path(), page.count('\n')))

