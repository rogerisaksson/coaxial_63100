"""The robot's legs sitting or sat: the knee and ankle a seat asks, where they put its centre of mass.

    knee, ankle = seated.landed(hips, edge, top, trunk)   # the robot's hips `hips` m up onto a seat `top` up, `edge` behind
    z = seated.com(knee, ankle, trunk, modes, body)     # its centre of mass in its sagittal unit

The robot's figure's links and segments (`machine.body.figure`); its modes' units its manifest's
(`defrobot.read`).
"""
import functools
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import libm
from machine.body import figure
from machine.moves import anatomy, seated_geom as _geom
from machine.law import modal
from machine.stack import rounds
from machine.texts import kernel

HALVINGS, HAND, HEELS, POPLITEAL, RESTS, THIGHS = (
    _geom.HALVINGS, _geom.HAND, _geom.HEELS, _geom.POPLITEAL, _geom.RESTS, _geom.THIGHS)
ahead, axial, clear, com, hips, knee = _geom.ahead, _geom.axial, _geom.clear, _geom.com, _geom.hips, _geom.knee
landed, legs, posed, preloaded, sagittal, sat, upright = (
    _geom.landed, _geom.legs, _geom.posed, _geom.preloaded, _geom.sagittal, _geom.sat, _geom.upright)
knees_for, over_knees = _geom.knees_for, _geom.over_knees

#: Newton's steps that set the robot's fist where it is asked (`fisted`): within 1e-16 m from the robot's arm
#: hanging; the turn its slope is read over, rad.
NEWTON, NUDGE = 12, 1e-6
#: The robot's fist's centre on the seat it sits on, up off its pelvis's middle, m (`sat`).
ON = figure.FIST_R + figure.SEAT_Y - figure.SEAT_R
#: The robot's shoulders' and elbows' indices into its driven joints, its left's first (`kept`).
IDX = np.array([rounds.DRIVEN.index(s + j) for s in ('left_', 'right_') for j in ('shoulder', 'elbow')])
_STAND = figure.stand(0.0)
_HUNG = dict(_STAND, left_shoulder=0.0, left_elbow=0.0)
_AT = figure.frames(_HUNG, (0.0, 0.0, 0.0), figure.IDENT)
#: The robot's arm in its sagittal plane (up, ahead of its pelvis's middle), m: its
#: shoulder's seat on its trunk as it stands, its hinge on the robot's pelvis (its spine's
#: seat), its upper arm and its forearm to its fist hanging straight (the robot's
#: shoulder and elbow at 0) - the two links `reach` sets, within 1.6 cm of `figure` over its arm's travel
#: -, its shoulder aside of its middle, m, and its elbow standing, rad.
SHOULDER = np.array(_AT['left_upper_arm'][0][1:])
HINGE = np.array(next(seg[3] for seg in figure.SEGMENTS if seg[0] == 'torso')[1:])
LINKS = (np.array(_AT['left_forearm'][0][1:]) - SHOULDER,
         np.array(figure.fist(_HUNG)[1:]) - np.array(_AT['left_forearm'][0][1:]))
APART, STAND_ELBOW = float(_AT['left_upper_arm'][0][0]), math.radians(_STAND['left_elbow'])
#: The robot's hips' seats on its pelvis, their middle, m (`figure.SEGMENTS`): its pelvis's middle off its hips'
#: (`kept`).
HIPS = tuple(0.5 * (a + b) for a, b in zip(*(seg[3] for seg in figure.SEGMENTS if seg[0] in ('left_thigh', 'right_thigh'))))
_ADMITTANCE = kernel.node('specialize-with-tactile-arm-sweep', 'appendage-admittance')
#: The kernel's seek onto a surface (`drive-appendage-admittance`): m/s down, and the yield its force error
#: goes at, N s/m (`kept`).
SEEK_M_S, YIELD_NS_M = -float(_ADMITTANCE['seek-velocity-mps'][2]), float(_ADMITTANCE['contact-yield-damping'])


def braced(trunk):
    """The robot's shoulders' flexion, rad (back negative), that sets its fists on the seat it sits on behind
    it, its spine `trunk` rad forward (back negative), its elbows as it stands - halved for till HALVINGS:
    sat, its pelvis's middle SEAT_R - SEAT_Y over the seat's top (`sat`)."""
    lo, hi, deg = -0.5 * math.pi, 0.0, dict(_STAND, spine=math.degrees(trunk))
    r, (hx, hy, hz) = HAND
    for _ in range(HALVINGS):
        mid = 0.5 * (lo + hi)
        deg['left_shoulder'] = math.degrees(mid)
        at, here = figure.frames(deg, (0.0, figure.SEAT_R - figure.SEAT_Y, 0.0), figure.IDENT)['left_hand']
        low = at[1] + sum(here[1][k] * c for k, c in enumerate((hx, hy, hz))) - r
        lo, hi = (lo, mid) if low < 0.0 else (mid, hi)
    return 0.5 * (lo + hi)


def fisted(up, ahead, trunk):
    """(shoulder, elbow) flexion, rad, that set the robot's fist `up` m over and `ahead` m ahead of the robot's
    pelvis's middle, its spine `trunk` rad forward (`figure.fist`, its right's mirroring the
    robot's left's): NEWTON steps from its arm hanging, its slope read NUDGE apart, the robot's elbow no
    straighter than straight."""
    deg = dict(_STAND, spine=math.degrees(trunk))
    q = (0.0, math.radians(deg['left_elbow']))

    def off(q):
        deg['left_shoulder'], deg['left_elbow'] = math.degrees(q[0]), math.degrees(q[1])
        at = figure.fist(deg)
        return at[1] - up, at[2] - ahead
    for _ in range(NEWTON):
        e = off(q)
        (a, b), (c, d) = (((f[0] - e[0]) / NUDGE, (f[1] - e[1]) / NUDGE)
                          for f in (off((q[0] + NUDGE, q[1])), off((q[0], q[1] + NUDGE))))
        det = a * d - b * c
        q = (q[0] - (d * e[0] - c * e[1]) / det, max(0.0, q[1] - (a * e[1] - b * e[0]) / det))
    return q


#: The robot's elbows this much straighter than the reach to a planted fist, rad (`kept`): its arms press
#: on it and never draw the robot's trunk down onto it (folded to the reach ahead of the robot's pitch they hauled
#: it back into a fall, 853 deg/s).
FOLD_MARGIN = 0.15


def planted(ahead, modes=None):
    """(shoulder flexion, elbow fold past standing), rad - in the robot's arm modes' units given `modes` -,
    that set its fist on the seat it sits on, `ahead` m of its own (at the robot's
    SCALE) ahead of its pelvis's middle (behind negative), its pelvis upright and its
    spine straight (`fisted`): the point its text plants it at, read back off the ask and kept there,
    pressed to its told share, as the robot's pelvis pitches by `kept`. Planted for the stage's told pitch
    instead, the robot's own sat 0.68 rad forward of it, they hung 0.11-0.15 m over the foam and the first
    fist down bore alone."""
    shoulder, elbow = fisted(ON, figure.SCALE * ahead, 0.0)
    arm, fold = (1.0, 1.0) if modes is None else (modes['mode_arm_reach'][0], modes['mode_arm_fold'][0])
    return shoulder / arm, (elbow - STAND_ELBOW) / fold


def _turned(a, up, ahead):
    """(up, ahead) turned by `a` rad in the robot's sagittal plane, up toward ahead."""
    return libm.cos(a) * up - libm.sin(a) * ahead, libm.sin(a) * up + libm.cos(a) * ahead


def fist(shoulder, elbow):
    """(up, ahead) of the robot's fist of its pelvis's middle, m, its pelvis upright and the robot's
    spine straight, at the flexions `shoulder` and `elbow` (rad): the links LINKS, each turned back by the flexions
    above it."""
    u1, a1 = _turned(-shoulder, LINKS[0][0], LINKS[0][1])
    u2, a2 = _turned(-shoulder - elbow, LINKS[1][0], LINKS[1][1])
    return SHOULDER[0] + u1 + u2, SHOULDER[1] + a1 + a2


def _pitch(w, x, j, k, rot):
    """The pitch along the robot's way, rad, of a body's quaternion (w, x, j, k): its up toward the robot's way
    (`modal.pitched`)."""
    up0, up1, up2 = 2.0 * (x * j - w * k), 1.0 - 2.0 * (x * x + k * k), 2.0 * (j * k + w * x)
    return libm.arctan2(up0 * rot[modal.ALONG][0] + up1 * rot[modal.ALONG][1] + up2 * rot[modal.ALONG][2], up1)


def reach(point, spine, high):
    """(shoulder, elbow) flexions, rad, (2, n): the robot's fists at `point` (up, ahead) of the robot's
    pelvis's middle in its frame, the robot's spine `spine` rad forward, each shoulder `high` (n,) m up of its
    seat: the elbow's fold from the length of the reach from the shoulder, the shoulder's from its direction,
    the robot's arm two links (LINKS); past its reach the arm points straight at it."""
    at = np.stack(_turned(spine, SHOULDER[0] - HINGE[0], SHOULDER[1] - HINGE[1])) + HINGE
    du, da = _turned(-spine, point[0] - at[0] - high, point[1] - at[1] + 0.0 * high)
    l1, l2 = (np.sqrt(v[0] * v[0] + v[1] * v[1]) for v in LINKS)
    hang = libm.arctan2(LINKS[0][1], LINKS[0][0]) - libm.arctan2(LINKS[1][1], LINKS[1][0])
    elbow = libm.arccos(np.clip((du * du + da * da - l1 * l1 - l2 * l2) / (2.0 * l1 * l2), -1.0, 1.0)) - hang
    vu, va = _turned(-elbow, LINKS[1][0], LINKS[1][1])
    shoulder = libm.arctan2(LINKS[0][1] + va, LINKS[0][0] + vu) - libm.arctan2(da, du)
    return libm.arctan2(libm.sin(shoulder), libm.cos(shoulder)), elbow


def _at(spine, shoulder, elbow):
    """(up, ahead) of the robot's fist of its pelvis's middle in its frame, m, at the flexions `shoulder`
    and `elbow` (rad) with the robot's spine `spine` rad forward: the links LINKS from its shoulder's seat
    turned with its spine."""
    au, aa = _turned(spine, SHOULDER[0] - HINGE[0], SHOULDER[1] - HINGE[1])
    u1, a1 = _turned(spine - shoulder, LINKS[0][0], LINKS[0][1])
    u2, a2 = _turned(spine - shoulder - elbow, LINKS[1][0], LINKS[1][1])
    return HINGE[0] + au + u1 + u2, HINGE[1] + aa + a1 + a2


#: How far the two links' fist (`fist`, `_at`) is from `figure`'s at worst over the robot's arm's travel, m:
#: how near a text's point must lie within of the seat to be a fist planted on it (`kept`).
LEAD = max(float(libm.hypot(*(np.array(figure.fist(dict(_HUNG, spine=sp, left_shoulder=sh, left_elbow=el))[1:])
                              - np.array(_at(math.radians(sp), math.radians(sh), math.radians(el))))))
           for sp in (-30.0, 0.0, 30.0) for sh in (-60.0, -30.0, 0.0, 20.0) for el in (10.0, 50.0, 90.0, 130.0))


#: How far off the seat `fist` reads a fist `planted` on it at worst, m: a text's point is on the seat within it and
#: not pressed below it (the hitch presses its own a centimetre under, `acts_hands.sought`: its arms are its own).
READ = max(abs(fist(sh, el + STAND_ELBOW)[0] - ON) for sh, el in (planted(a) for a in (-0.2, -0.14, -0.05, 0.0, 0.1)))


def kept(y, fr, palmar, posture, q, fists):
    """(`posture`, the robot's fists' latch (14,): each fist's point (up, ahead of its pelvis's
    middle), its hips along its way and up then (its pelvis's middle: the robot's
    hips' moved 3-4 cm against it as it rolled back), whether it has borne, how far it is pressed, and where
    it was at its touch) with the robot's shoulders and elbows keeping its fists on the seat the robot
    is told to bear on (`palmar`, its palms' told share, past 0). A fist not yet borne is sought to
    the point the robot's text set (`planted`, read back off `posture` by `fist`); one that has borne
    (`modal.PALMS`, felt at all) keeps that point, fixed along its way as its hips scoot past
    it (the take's hands stay planted as the hips pass them; pelvis-relative in height the chair's rise lifted
    them off its seat), and is pressed into the seat to its told share - each fist the text plants its own arm's
    point, the share over the fists it plants: one side's limb prop bears it all - by the kernel's admittance (SEEK_M_S,
    YIELD_NS_M) at a gain bounded by the seat's stiffness as identified - the secant of its felt force over
    its sink since the touch (`_at` of the robot's arm as sensed), the admittance's critical stiffness
    YIELD_NS_M / dt before any -, the press leading the fist by LEAD in the air to break the elbow's stiction
    and by a seek step at most once borne, so it waits for the arm and never fights a floor (led by LEAD while
    borne it pressed the robot off the lean, the solve shrunk to 0.01): dead-beat on a rigid floor, a slow sink on foam that creeps (a mattress: 1 cm in
    bore 0 N, 2-7 cm 30-50 N and crept 1-3 cm/s; pressed a fixed centimetre instead the fists bore nothing
    there and fought the rigid floor, and the floor scoot fell back). Either point is reached under the
    robot's pelvis's pitch as sensed, its spine's bend and its trunk's roll (each shoulder's
    height, `reach`), its elbow FOLD_MARGIN straighter, no straighter than straight; told no share the
    latch lets go; a point off the seat (the sled gaits' anchors, LEAD) or pressed under it (the hitch's,
    READ) is never taken up, and a fist once borne is kept though the ask drifts a millimetre out of that band
    (gated each tick the latch flickered off mid-stage and the scenario was hauled up). Held at its joints
    instead the arm pulled the fist back as the robot's trunk reclined and dropped it at 75 deg/s;
    planted for the stage's told pitch (`planted` before) they hung 0.11 m over the foam, the first down bore
    alone and 13 deg of roll and yaw onto it held the robot's feet at 70 N and the lean at -16."""
    rot = fr[modal.ROT].reshape(3, 3)
    pitch = np.stack([_pitch(y[modal.QUAT][0], y[modal.QUAT][1], y[modal.QUAT][2], y[modal.QUAT][3], rot),
                      _pitch(y[modal.QUAT][4], y[modal.QUAT][5], y[modal.QUAT][6], y[modal.QUAT][7], rot)])
    high = np.array([1.0, -1.0]) * (2.0 * (y[modal.QUAT][5] * y[modal.QUAT][6] + y[modal.QUAT][4] * y[modal.QUAT][7]) * APART)
    hips = y[modal.HIP]
    along = 0.5 * ((hips[0] + hips[3]) * rot[modal.ALONG][0] + (hips[1] + hips[4]) * rot[modal.ALONG][1]
                   + (hips[2] + hips[5]) * rot[modal.ALONG][2])
    w, x, j, k = y[modal.QUAT][0], y[modal.QUAT][1], y[modal.QUAT][2], y[modal.QUAT][3]
    tall = 0.5 * (hips[1] + hips[4]) - ((1.0 - 2.0 * (x * x + k * k)) * HIPS[1] + 2.0 * (j * k - w * x) * HIPS[2])
    weight, dt = fr[modal.WEIGHT], fr[modal.DT]
    felt = y[modal.PALMS] * weight
    spine = pitch[1] - pitch[0]
    where = np.stack([_turned(pitch[0], *_at(spine, q[IDX[0]], q[IDX[1]]))[0],
                      _turned(pitch[0], *_at(spine, q[IDX[2]], q[IDX[3]]))[0]])
    was = np.stack([fists[3], fists[10]])
    pt_up, pt_ahead = (np.stack(v) for v in zip(fist(posture[IDX[0]], posture[IDX[1]]), fist(posture[IDX[2]], posture[IDX[3]])))
    band = (pt_up >= ON - READ) * (pt_up <= ON + LEAD) * 1.0
    on = (palmar > 0.0) * np.maximum(was, band)
    up = was * np.stack([fists[0], fists[7]]) + (1.0 - was) * pt_up
    ahead = was * np.stack([fists[1], fists[8]]) + (1.0 - was) * pt_ahead
    at = was * np.stack([fists[2], fists[9]]) + (1.0 - was) * along
    high_at = was * np.stack([fists[6], fists[13]]) + (1.0 - was) * tall
    touched = was * np.stack([fists[5], fists[12]]) + (1.0 - was) * where
    borne = on * np.maximum(was, (felt > 0.0) * 1.0)
    sink = np.maximum(touched - where, 0.0)
    known = (felt > 0.0) * (sink > 0.0) * 1.0
    stiff = known * felt / np.maximum(sink, 1e-6) + (1.0 - known) * YIELD_NS_M / dt
    rate = np.clip((palmar * weight / (2.0 - np.abs(band[0] - band[1])) - felt) / np.maximum(YIELD_NS_M, stiff * dt),
                   -SEEK_M_S, SEEK_M_S)
    press = on * np.maximum(np.minimum(np.stack([fists[4], fists[11]]) + rate * dt,
                                       np.maximum(up - where, 0.0) + (1.0 - borne) * LEAD + SEEK_M_S * dt), 0.0)
    pu, pa = _turned(-pitch[0], up - (tall - high_at) - press, ahead - (along - at))
    shoulder, elbow = reach(np.stack([pu, pa]), spine, high)
    elbow = np.maximum(elbow - FOLD_MARGIN, 0.0)
    out = posture.copy()
    out[IDX] = posture[IDX] + np.stack([on[0], on[0], on[1], on[1]]) * (np.stack([shoulder[0], elbow[0], shoulder[1], elbow[1]]) - posture[IDX])
    return out, np.stack([up[0], ahead[0], at[0], borne[0], press[0], touched[0], high_at[0],
                          up[1], ahead[1], at[1], borne[1], press[1], touched[1], high_at[1]])


def placed(up, trunk):
    """(shoulder, elbow, aside, levers) of the robot's fist set `up` m over its pelvis's middle under
    the robot's shoulder, its spine `trunk` rad forward: its flexions, rad (`fisted`); how far aside of
    the robot's middle it stands, m; and the reach along the robot's way from its shoulder and the
    robot's elbow to it, m - what a push up on the robot's fist turns them by."""
    deg = dict(_STAND, spine=math.degrees(trunk))
    shoulder = figure.frames(deg, (0.0, 0.0, 0.0), figure.IDENT)['left_upper_arm'][0]
    flexed = fisted(up, shoulder[2], trunk)
    deg['left_shoulder'], deg['left_elbow'] = (math.degrees(v) for v in flexed)
    at, elbow = figure.fist(deg), figure.frames(deg, (0.0, 0.0, 0.0), figure.IDENT)['left_forearm'][0]
    return flexed[0], flexed[1], abs(at[0]), (abs(at[2] - shoulder[2]), abs(at[2] - elbow[2]))


@functools.cache
def across():
    """How far aside of the robot's middle its fist stands set on a seat upright (`placed` at ON, its trunk
    plumb), m: the figure's, laid once a process. Asked anew each pass of an errand's settle it was 11 ms a
    call - the robot's figure walked in python - and up to 3.6 s of the chair errand's seconds."""
    return placed(ON, 0.0)[2]


@functools.cache
def aside():
    """How far aside of the robot's middle its fist bears it on a seat over its shins, m: its arm straight, its shoulder
    rolled in as its mount presses it onto the seat (moves.lisp `chair-mount`)."""
    roll = anatomy.move('chair-mount')['constants']['set-in']
    return abs(figure.fist(dict(_STAND, left_shoulder=0.0, left_elbow=0.0, left_shoulder_roll=roll))[0])


def reaches(top):
    """Whether the robot's legs reach the floor from its hips on a seat `top` m up (`sat`), plumb and
    straight: past it nothing the robot's soles stand on bears it up onto it, the robot's hands no
    help."""
    return sat(top) - figure.ANKLE_H <= figure.THIGH + figure.SHANK
