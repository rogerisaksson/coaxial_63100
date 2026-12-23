"""The robot's pelvis's blind seek: where its rows wait on a seat not bearing it, its height seeks it.

    f = field.laid()
    field.step(f, tab, y, lean, goal, t, dt, out=out)                     # out's axial and sagittal references offset, their rates
    field.seek(f, field.due(tab, t, dt), y, lean, goal, speed, reach, dt, out)   # the same, its table scanned apart

The kernel's `project-blind-admittance-field` (its blind settle's): while a seat's contact rows
(`ortho.CONTACT`) are due and the seat bears less of the robot than its support counts it from
(`impedance.PROP_ON`, `waits.borne_rows`) and the robot's rows' height has landed - within a pass of the
seek of its goal -, the robot's height goes down at the text's free-air seek (0.30 m/s) - the rows held a
pass on by then through its virtual mass on its damping (12 kg on
280 N s/m: 43 ms) - an offset on the robot's axial and sagittal modes, its rows' own descent its floor
of speed. No faster than its text lets it meet a seat (`speed`, the contact's `max-impact-velocity-mps`,
`maneuver.said`): at the free-air seek the robot's hips, landed 2 cm over a seat told that high, fell 0.36 m/s
with its soles bearing 0.75 of it, its thighs met the front edge at 0.23 m/s and bore 1.0-1.7 of it 55 ms, its
pelvis pitched 4.5 deg over the edge and 15 sits of 21 fell; at the contact's 0.08 m/s its thighs meet it at
0.05 m/s and bear 0.48 at most. Down no further than its seat's telling allows (`reach`: a seat pulled from under
the robot's sit, it stands where the lowest seat told would be and rises from there) nor than the robot's knee's
floor (`kinematic-singularity-floor-rad`, FLOOR); kept while it seeks - let go at the field's rate as it sought, it reached what its seek goes in 43 ms,
1.9 cm free and 3 mm at the contact's speed - and while its rows lean on a manifold (`observer.ENGAGE`), let go
at the field's rate as they lean on none. Where no
seat comes, a squat on the robot's soles. The field's seek back (0.12 m/s) is the robot's sit's own row: sought too,
the robot's capture point went 0.18 m behind its soles' middle and it fell; with the robot's
capture point's barrier on as it sought, the robot's chair's sit landed elsewhere and its rise fell (9.88 s);
sought before the robot's rows landed, it pressed the robot's chair's seat and its pelvis's jerk rose
283 -> 490 m/s^3.
"""
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import libm
from machine.body import figure
from machine.law import impedance, latent, modal
from machine.texts import kernel, maneuver
from machine.senses import observer
from machine.moves import seated

_FIELD = kernel.node('xform-blind-posterior-settle', 'admittance-field')
MODE_ROWS, _BODY = maneuver.manifest()
#: The seek, the robot's modes' units a second: down its axial, none its sagittal; the field's rate,
#: /s; its seek down, m/s.
SEEK = np.array([-_FIELD['free-air-seek-velocity'][2] / MODE_ROWS['mode_axial_compression'][0], 0.0])
SEEK_M_S = _FIELD['free-air-seek-velocity'][2]
RATE = _FIELD['damping-matrix-nsm'] / _FIELD['virtual-inertia-kg']
MODES = np.array([modal.AXIAL, modal.SAGITTAL])
#: The seek's way on each mode and its speed; the robot's legs' reach a unit of its axial mode, m (`seated.axial`'s).
DOWN, FAST = np.sign(SEEK), np.abs(SEEK)
REACH_M = MODE_ROWS['mode_axial_compression'][0] * (_BODY['mass'] / (_BODY['mass'] - MODE_ROWS['mode_limb_lift'][3]))


def _folded():
    """The robot's knee's bend where its thigh's last capsule meets its shank's first (`figure.BODY`), rad."""
    (_a, rt, t0, t1), (_b, rs, _s0, _s1) = [c for c in figure.BODY if c[0] == 'thigh'][-1], [c for c in figure.BODY if c[0] == 'shank'][0]
    span = math.dist(t0, t1)
    return math.pi - 2.0 * libm.arcsin((rt + rs) / (2.0 * span))


#: The robot's axial's floor: its knee bent to where its thigh meets its shank less the text's clearance -
#: there, sought to its knee's stop, its thighs pressed its calves and its observer read a seat.
FLOOR = seated.axial(_folded() - kernel.said('enforce-dcm-barrier-zcbf', 'kinematic-singularity-floor-rad'), MODE_ROWS, _BODY)


def laid():
    """The field at rest: its offset and its rate on the robot's axial and sagittal modes."""
    return {'offset': np.zeros(2), 'rate': np.zeros(2)}


def due(tab, t, dt):
    """1.0 where a seat's contact rows on the robot's table `tab` are due within a pass `dt` of `t`, else
    0.0."""
    lo, hi = t - dt + latent.EDGE_S, t + dt + latent.EDGE_S
    return float(any(c > 0.5 and lo < at <= hi for c, at in zip(tab[:, latent.CONTACT].tolist(), tab[:, latent.AT].tolist())))


def seek(f, due, y, lean, goal, speed, reach, dt, out):
    """The field `dt` s on, `due` a seat's rows' (`field.due`), modal's `y`, the robot's rows leaning `lean`
    (their told share off its soles), their axial's `goal`, the speed of its legs' reach its text lets it meet a
    seat at `speed` m/s (inf: its free-air seek's) and how far its seat's telling lets it seek, `reach` m (inf: to its
    knee's floor): `out`'s axial and sagittal references and rates offset."""
    slow = np.minimum(1.0, speed / (SEEK[0] * REACH_M))
    landed = abs(goal - out[latent.REF][modal.AXIAL]) <= SEEK[0] * slow * dt
    waiting = landed * (due * (y[modal.PROP] < impedance.PROP_ON))
    asked = out[latent.RATE][MODES]
    want = waiting * DOWN * np.maximum(FAST * slow - DOWN * asked, 0.0)
    f['rate'] += min(1.0, RATE * dt) * (want - f['rate'])
    held = np.maximum(waiting, np.minimum(1.0, lean / observer.ENGAGE))
    f['offset'] += dt * (f['rate'] - (1.0 - held) * RATE * f['offset'])
    f['offset'][0] = np.minimum(f['offset'][0], np.maximum(0.0, np.minimum(FLOOR - out[latent.REF][modal.AXIAL],
                                                                           reach / REACH_M)))
    out[latent.REF][MODES] += f['offset']
    out[latent.RATE][MODES] += f['rate']


def step(f, tab, y, lean, goal, t, dt, *, out, speed=math.inf, reach=math.inf):
    """`seek` at `t` on the robot's table `tab` (`due`), at its free-air seek to its knee's floor where no `speed`
    or `reach` is told: `f`."""
    seek(f, due(tab, t, dt), y, lean, goal, speed, reach, dt, out)
    return f
