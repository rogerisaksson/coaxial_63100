"""The robot's table's rows that wait or wake it, held a pass on its law's arrays, in C bit for bit.

    waits.played_back(g, dt)   # rows not yet due wait while a move of its own plays (`joints.MOVES`)
    waits.backs(g, dt)         # held, risen, landed, sunk, borne and latched rows, a law pass's, in one call
    waits.woken_rows(tab, st, t, dt)   # the rows due wake its rhythm where it has died down

`g` is `sprung.laid`'s; the C is `tools.cores.wait` on `g['waits']` (`motion.laid`); `held_rows`,
`risen_rows`, `landed_rows`, `sunk_rows`, `borne_rows`, `latched_rows`, `played_rows` and `woken_rows`
are its python, the reference.
"""
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.body import gait
from machine.law import impedance, latent, modal, poise, stride
from machine.moves import leap
from machine.senses import borne

#: Compiled wait and rhythm-wake parameters (`[gait.waits]`).
W = gait.table('waits')
HALT_GAIN, HELD_TURNS, PROP_LINGER_S = W['halt_gain'], W['held_turns'], W['prop_linger_s']
RISE_AXIAL_CAP, WAKE_AMP_GAIN = W['rise_axial_cap'], W['wake_amp_gain']
WAKE_GAIN_HI, WAKE_GAIN_BAND = W['wake_gain_hi'], W['wake_gain_band']


def held_rows(tab, a, out, t, dt, held_s):
    """(shift, first, held_s) on the robot's table `tab` (its times shifted in place), modal's
    `a`, the latent `out`, at `t`, `dt` on, the robot's hold `held_s` s so far: rows that halt the
    robot's rhythm wait while its capture point steps it or a swing is under way. In C bit for bit
    (`g['waits']`, `laid`)."""
    stepping = float((a[modal.NEED] > 0.0) | (a[modal.SWINGS].max() > 0.0))
    at = tab[:, latent.AT]
    halts = (tab[:, latent.SAID][:, latent.GAIN] > 0.5) & (tab[:, latent.VALS][:, latent.GAIN] < HALT_GAIN)
    due = halts & (at <= t + latent.EDGE_S) & (at > t - dt + latent.EDGE_S)
    active = stepping * float(np.any(due))
    held = active * held_s
    turns = float(out[latent.TURNS])
    within = float((turns > stride.TINY) & (held <= HELD_TURNS * stride.PHI_W / max(turns, stride.TINY)))
    shift = dt * active * within
    first = float(np.min(at, where=due, initial=math.inf)) - latent.EDGE_S
    at += shift * (at >= first)
    return shift, first, held + active * dt


def risen_rows(tab, y, fr, a, st, t, dt, *, prop_until):
    """(shift, first, prop_until) on the robot's table `tab` (its times shifted in place),
    modal's `y`, `fr` and `a`, the robot's latent `st`, at `t`, `dt` on, `prop_until` when a prop last
    bore it: rows that raise the robot while something bears it off its soles wait while its capture
    point is off its soles. In C bit for bit (`g['waits']`, `laid`)."""
    # what bears the robot off its soles, its hands' share with it (`borne.latched`): risen off a
    # chair's seat on the robot's hands alone, its capture point off its soles, it was thrust
    # off one sole at 500 N
    bears = float(y[modal.PROP] + y[modal.PALMS].sum())
    has_prop = float(bears >= borne.PROP_RELEASE)
    until = has_prop * (t + PROP_LINGER_S) + (1.0 - has_prop) * prop_until
    propped = float((bears >= borne.PROP_RELEASE) | (t <= until))
    rot = fr[modal.ROT].reshape(3, 3)
    c, v = blas.mm(rot, y[modal.COM]), blas.mm(rot, y[modal.VCOM])
    xi = c[:2] + v[:2] / math.sqrt(modal.G / max(float(c[2] - fr[modal.FLOOR]), impedance.LOW_M))
    # over the soles that stand (`modal.STANCE`): a sole being placed, in the air, holds the robot's capture point up
    # nowhere
    off = poise.BIG * (1.0 - a[modal.STANCE])[:, None]
    lo, hi = poise.boxes(blas.mm(y[modal.SOLE].reshape(2, 3), rot.T)[:, :2], a[modal.EDGE], y[modal.TILT])
    # along the robot's way over its standing soles' middle - their boxes meaned by how each stands -, across
    # over either: over the rearmost heel, a sole slid back 3-10 cm let it thrust off a bed's end with the
    # robot's capture point 7.5-10 cm behind its soles' middle and it fell back onto it (7 that rose:
    # -0.042 to +0.047 m)
    stood = a[modal.STANCE]
    total = max(float(stood[0] + stood[1]), poise.TINY)
    w0, w1 = float(stood[0]) / total, float(stood[1]) / total
    outside = float((xi[0] < w0 * lo[0, 0] + w1 * lo[1, 0]) | (xi[0] > w0 * hi[0, 0] + w1 * hi[1, 0])
                    | (xi[1] < (lo[:, 1] + off[:, 0]).min()) | (xi[1] > (hi[:, 1] - off[:, 0]).max()))
    at, axial, sag = tab[:, latent.AT], modal.AXIAL, modal.SAGITTAL
    vals, said, to = tab[:, latent.VALS][:, latent.Z], tab[:, latent.SAID][:, latent.Z], st[latent.TO][latent.Z]
    zmp = np.where(tab[:, latent.SAID][:, latent.ZMP] > 0.5, tab[:, latent.VALS][:, latent.ZMP],
                   st[latent.TO][latent.ZMP]) > 0.5
    # a row raises the robot onto its soles - its ZMP in its support
    # (`acts.SUPPORT`) - with its centre of mass told from the robot's heels' edge on (the sagittal's -1); ZMP
    # let go, or behind them, is a recline or lie
    over = (np.where(said[:, sag] > 0.5, vals[:, sag], to[sag]) >= -1.0) & zmp
    rises = (said[:, axial] > 0.5) & (vals[:, axial] < min(float(to[axial]), RISE_AXIAL_CAP) - 1e-6) & over
    due = rises & (at <= t + latent.EDGE_S) & (at > t - dt + latent.EDGE_S)
    shift = dt * propped * outside * float(np.any(due))
    first = float(np.min(at, where=due, initial=math.inf)) - latent.EDGE_S
    at += shift * (at >= first)
    return shift, first, until


def landed_rows(tab, y, st, t, dt):
    """(shift, first) on the robot's table `tab` (its times shifted in place), modal's `y`,
    the robot's latent `st`, at `t`, `dt` on: rows that lower the robot wait while nothing bears it.
    In C bit for bit (`g['waits']`, `laid`)."""
    airborne = float((y[modal.LOAD].max() < leap.TOUCH_N) & (y[modal.PROP] <= 0.0))
    at = tab[:, latent.AT]
    vals, said, to = tab[:, latent.VALS][:, latent.Z], tab[:, latent.SAID][:, latent.Z], st[latent.TO][latent.Z]
    lowers = (said[:, modal.AXIAL] > 0.5) & (vals[:, modal.AXIAL] > to[modal.AXIAL] + 1e-6)
    due = lowers & (at <= t + latent.EDGE_S) & (at > t - dt + latent.EDGE_S)
    shift = dt * airborne * float(np.any(due))
    first = float(np.min(at, where=due, initial=math.inf)) - latent.EDGE_S
    at += shift * (at >= first)
    return shift, first


def sunk_rows(tab, y, fr, t, dt):
    """(shift, first) on the robot's table `tab` (its times shifted in place), modal's `y` and `fr`,
    at `t`, `dt` on: rows that raise the robot out of a dip (`ortho.RISE`) wait while its centre of mass
    still sinks. In C bit for bit (`g['waits']`, `laid`)."""
    sinking = float(blas.mm(fr[modal.ROT].reshape(3, 3)[2], y[modal.VCOM]) < 0.0)
    at = tab[:, latent.AT]
    due = (tab[:, latent.RISES] > 0.5) & (at <= t + latent.EDGE_S) & (at > t - dt + latent.EDGE_S)
    shift = dt * sinking * float(np.any(due))
    first = float(np.min(at, where=due, initial=math.inf)) - latent.EDGE_S
    at += shift * (at >= first)
    return shift, first


def backs(g, dt):
    """`held_rows`, `risen_rows`, `landed_rows`, `sunk_rows`, `borne_rows` and `latched_rows` in that order, the
    robot's law pass's: their C in one call (`g['waits'].backs`), its labels and its jump's times shifted after as
    each shifts them - nothing of them is read between -, a label through the five shifts in turn."""
    t = g['t']
    shifts, g['_held_s'], g['_prop_until'] = g['waits'].backs(g['tab'], t, dt, g.get('_held_s', 0.0),
                                                               g.get('_prop_until', -1.0))
    if not any(shift != 0.0 for shift, _first in shifts):
        return
    labels = []
    for w, n in g['labels']:
        for shift, first in shifts:
            w = w + shift * (w >= first)
        labels.append((w, n))
    g['labels'] = labels
    held, _risen, landed, sunk, _borne = (shift for shift, _first in shifts)
    g['_jump_until'] = g.get('_jump_until', 0.0) + held * (g.get('_jump_until', 0.0) > t)
    g['_jump_until'] = g['_jump_until'] + landed * (g['_jump_until'] > t)
    g['_jump_throw'] = g.get('_jump_throw', 0.0) + sunk * (g.get('_jump_throw', 0.0) > t)
    g['_jump_until'] = g['_jump_until'] + sunk * (g['_jump_until'] > t)


def played_back(g, dt):
    """The robot's text's rows not yet due wait a pass, every one, while a move of its own plays
    (`joints.MOVES`, what its senses phase, not the clock): the bed's rise laid its plant, lean and thrust
    on the clock under the move that scoots the robot to the edge, and at the move's end its law asked the
    robot's standing at rest and it slid off the edge."""
    shift, first = g['waits'].played(g['tab'], g['t'], dt)
    g['labels'] = [(w + shift * (w > first), n) for w, n in g['labels']]


def latched_rows(tab, y, fr, a, st, t, dt):
    """A latch (`ortho.LATCH`: a wake's) on the robot's latent `st` (in place), its table `tab`, modal's `y`,
    `fr` and `a`, at `t`, `dt` on. In C bit for bit (`g['waits']`)."""
    at = tab[:, latent.AT]
    due = (tab[:, latent.LATCH] > 0.5) & (at <= t + latent.EDGE_S) & (at > t - dt + latent.EDGE_S)
    latch, z = float(np.any(due)), modal.read(y, fr, a[modal.STANCE])[0]
    z[[modal.LATERAL, modal.DRIVE, modal.LIFT, modal.WIDTH, modal.REACH, modal.ELBOWS]] *= 1.0 - a[modal.BORNE]
    for part in (latent.NOW, latent.FROM, latent.TO):
        st[part][latent.Z] += latch * (z - st[part][latent.Z])
    for part in (latent.V0, latent.V1):
        st[part][latent.Z] *= 1.0 - latch


def over(y, fr):
    """m, the lesser of how far the robot's centre of mass and its capture point (`modal.OMEGA`) stand ahead of its
    soles' back edge along its way - the hindmost sole's middle less its ZMP's reach behind it (`poise.EXTENT`) -,
    behind it negative: what its seat or hands still hold that its feet cannot. In C bit for bit (`g['waits']`)."""
    r0, r1, r2 = (float(v) for v in fr[modal.ROT][:3])
    c0, c1, c2 = (float(v) for v in y[modal.COM])
    v0, v1, v2 = (float(v) for v in y[modal.VCOM])
    s = [float(v) for v in y[modal.SOLE]]
    om = float(fr[modal.OMEGA])
    back = min(r0 * s[0] + r1 * s[1] + r2 * s[2], r0 * s[3] + r1 * s[4] + r2 * s[5]) - float(poise.EXTENT[0])
    com = r0 * c0 + r1 * c1 + r2 * c2
    return min(com, com + (r0 * (v0 / om) + r1 * (v1 / om) + r2 * (v2 / om))) - back


def poised(y, fr):
    """m, how far the robot's capture point (`modal.OMEGA`) stands ahead of its soles' middle, the way its feet point: a
    quarter turn from its pelvis's left, however it came to lie - rolled over onto its front it faced the other way than
    its frame's (`modal.ROT`), and balanced by that its ankles tipped it over."""
    q, c, v, s, om = y[modal.QUAT], y[modal.COM], y[modal.VCOM], y[modal.SOLE], float(fr[modal.OMEGA])
    w, x, j, k = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    ahead_x, ahead_z = 2.0 * (w * j - x * k), 1.0 - 2.0 * (j * j + k * k)
    over_x = float(c[0]) + float(v[0]) / om - 0.5 * (float(s[0]) + float(s[3]))
    over_z = float(c[2]) + float(v[2]) / om - 0.5 * (float(s[2]) + float(s[5]))
    return (ahead_x * over_x + ahead_z * over_z) / math.sqrt(ahead_x * ahead_x + ahead_z * ahead_z)


def lies(y):
    """(how far up the robot's chest faces, deg: 90 on its back, 0 upright or on its side, -90 on its front; how far up its
    left side does; its head: 90 upright, 0 lying), by its pelvis, whatever way its frame has it facing: told by its trunk's
    pitch along that, 9 of 11 robots on their backs took themselves to lie on their fronts."""
    q = y[modal.QUAT]
    w, x, j, k = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    up = (2.0 * (j * k - w * x), 2.0 * (x * j + w * k), 1.0 - 2.0 * (x * x + k * k))
    return tuple(math.degrees(libm.arcsin(min(max(v, -1.0), 1.0))) for v in up)


def borne_rows(tab, y, fr, t, dt):
    """(shift, first) of contact, plantar and palmar waits on the robot's table `tab` (its times shifted in place), modal's `y`
    and `fr`, at `t`, `dt` on: a palmar one till a palm bears, or one side's limb its share (`latent.PALM_SIDES`); a
    plantar one till its soles bear their share of the robot, within a sole's touch
    (`leap.TOUCH_N`), and it stands over them (`over`) - let go at the share alone, its soles bore 0.90 of the robot
    with its centre of mass 4.0 cm behind their back edge and its seat took it back to 0.77. The share is the one
    the lean before it pans the robot's soles to (`supported.panned`): waited for to the last newton, a lean that
    settled at 0.819 of the 0.82 asked - 0.749 of 0.75 - sat on the bed's edge for good. In C bit for bit
    (`g['waits']`)."""
    prop, palm, contact, at = float(y[modal.PROP]), float(y[modal.PALMS].sum()), tab[:, latent.CONTACT], tab[:, latent.AT]
    left, right = float(y[modal.PALMS][0]), float(y[modal.PALMS][1])
    soles = (float(y[modal.LOAD][0]) + float(y[modal.LOAD][1]) + leap.TOUCH_N) / float(fr[modal.WEIGHT])
    due = (contact != 0.0) & (at <= t + latent.EDGE_S) & (at > t - dt + latent.EDGE_S)
    low, high = latent.PALM_SIDES
    short = (((contact > 0.5) & (contact < 1.5) & (prop < impedance.PROP_ON))
             | ((contact > 1.5) & (contact < low - 0.5) & (palm <= 0.0))
             | ((contact > low - 0.5) & (contact < high - 0.5) & (left <= contact - low))
             | ((contact > high - 0.5) & (right <= contact - high))
             | ((contact < 0.0) & ((soles < -contact) | (over(y, fr) < 0.0))))
    shift = dt * float(np.any(due & short))
    first = float(np.min(at, where=due, initial=math.inf)) - latent.EDGE_S
    at += shift * (at >= first)
    return shift, first


def played_rows(tab, t, dt):
    """(shift, first) of `played_back` on the robot's table `tab` (its times shifted in place) at `t`, `dt` on:
    the rows after `t` (`latent.EDGE_S` on) later by `dt`. In C bit for bit (`g['waits']`)."""
    at, first = tab[:, latent.AT], t + latent.EDGE_S
    at += dt * (at > first)
    return dt, first


def woken_rows(tab, st, t, dt):
    """The rows of `tab` due at `t` that ask a rhythm - their gain times their amplitude, its sway -
    wake the robot's own in `st` where its gain has died down: its angle let go to the one laid for it
    (`latent.THETA0`, kept till a row comes), its phases theirs. Woken by a
    row laid whole alone, the sway's 108 deg lead came in with its gain, its lateral mode 22 % fast,
    and its first extremes left a sole 2.0 mm up on 0.6 N where 1.8 on 2.9; by its amplitude alone,
    a stride leap's throw (gain 0) let the robot's angle go and the run's leap fell. In C bit for bit
    (`g['waits']`)."""
    hit = ((tab[:, latent.AT] <= t + latent.EDGE_S) & (tab[:, latent.AT] > t - dt + latent.EDGE_S)).astype(float)
    vals = tab[:, latent.VALS]
    w_row = (vals[:, latent.GAIN] * vals[:, latent.AMP].max(axis=1) > WAKE_AMP_GAIN).astype(float)
    wake = min(1.0, max(0.0, (WAKE_GAIN_HI - float(st[latent.NOW][latent.GAIN])) / WAKE_GAIN_BAND)) * min(1.0, float(blas.mm(hit, w_row)))
    st[latent.THETA] = st[latent.THETA] * (1.0 - wake) + wake * st[latent.THETA0]
    st[latent.THETA0] *= 1.0 - min(1.0, float(hit.sum()))
    w_ph = wake * np.minimum(blas.mm(hit, tab[:, latent.SAID][:, latent.PHASE]), 1.0)
    st[latent.NOW][latent.PHASE] += w_ph * (blas.mm(hit, tab[:, latent.VALS][:, latent.PHASE]) - st[latent.NOW][latent.PHASE])
