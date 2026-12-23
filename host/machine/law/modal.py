"""The robot's latent modes on its body: what is sensed read as modes, the loop's ask laid flat.

    y = modal.sensed(s, loads, y)                       # flat, of `wbc.sense`'s s and the robot's soles' N
    z, rate = modal.read(y, fr, a[modal.STANCE])        # its modes as it is, and their rates
    posed = modal.poses(a, y, fr, posture, bend, arms, reaches, folds, knees)  # the stack's ask's arithmetic
    ask = modal.given(a, y, posed, knees, bend, fr)     # the stack's ask (`wbc.step`) of `a`

Flat arrays and arithmetic on them; a choice is a mask, a limit a minimum or a maximum, a
change a blend. A limb's place is its sole's from the robot's centre of mass, along its way, to the
robot's left and up. The robot's modes are those places' sums and differences (HANDS): of the sum, the robot's
centre of mass over its soles' middle - its place across and along; of the difference, the robot's
limbs against each other - the drive along, the lift, the width. The robot's height is its standing
legs' compression: how much shorter they are, hip to ankle, than it stood on - over one leg held at its
length the robot rises and comes down as its arc does. The robot's trunk's pitch, its pelvis's list and turn,
its arms' swing, reach and fold and its soles' rock are turns. `machine.law.impedance` renders their springs
into `a`, the loop's ask.
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.law import rocker
from machine.moves import leap
from machine.texts import ortho
from machine.stack import rounds
from machine.body import compile as _compile, gait, terms
from machine.body.figure import ANKLE_H, SHANK, THIGH
from machine.law.poise import TINY, clip
from machine.law.stride import ALONG, LEFT, LIMBS, UP

G = _compile.G_M_S2
N = ortho.N
(AXIAL, LATERAL, DRIVE, PITCH, SAGITTAL, LIFT, WIDTH, LIST, TURN, ARMS,
 ROCK, REACH, ELBOWS) = (ortho.MODES.index(m) for m in (
     'axial_compression', 'lateral_shift', 'sagittal_drive', 'pitch_attitude', 'sagittal_shift',
     'limb_lift', 'stance_width', 'pelvis_list', 'pelvis_turn', 'arm_swing', 'foot_rock', 'arm_reach', 'arm_fold'))
#: Of the pelvis and the trunk, the pelvis.
PELVIS = np.array([1.0, 0.0])

#: What is sensed, world frame: the robot's centre of mass and its speed; each sole's middle and its
#: speed; each sole's load, N; the pelvis's and the trunk's quaternions and spins; the robot's angular
#: momentum about its centre of mass; each sole's lowest corner's height; each hip's joint;
#: each sole's pitch, its heel up, rad, and its rate; each shoulder's reach forward, rad; the
#: share of the robot's weight borne off its soles, and the box it is borne on (low, high; world);
#: each sole's grip, the floor's friction under it as the robot has felt it (`machine.senses.grip`); each
#: elbow's bend, rad; the share of the robot's weight each hand bears (`borne`).
COM, VCOM, SOLE, VSOLE = slice(0, 3), slice(3, 6), slice(6, 12), slice(12, 18)
LOAD, QUAT, SPIN, MOMENT = slice(18, 20), slice(20, 28), slice(28, 34), slice(34, 37)
LOWEST, HIP, TILT, TILT_RATE, ARM = slice(37, 39), slice(39, 45), slice(45, 47), slice(47, 49), slice(49, 51)
PROP, PROP_LO, PROP_HI, GRIP = 51, slice(52, 55), slice(55, 58), slice(58, 60)
VHEAD, HQUAT, HSPIN, CELLS, ELBOW, PALMS = slice(60, 63), slice(63, 67), slice(67, 70), slice(70, 74), slice(74, 76), slice(76, 78)
SENSED = 78
#: The robot's statics: its way's frame (3 x 3: along, left, up in the world); its centre of
#: mass over its soles and its soles' half width as it stood; the floor; omega; the
#: robot's weight, N; its knees' bend standing, rad; the pelvis's and the trunk's pitch then; the
#: robot's heading, rad; a hip from its ankle as the robot stood, m; how far its hips come down a
#: metre of its centre of mass - its limbs' own mass comes half as far; its shoulders
#: then; each mode's unit on it (m, a turn's rad), its reading where its coordinate is 0, the mass it
#: moves, kg.
ROT, H0, W0, FLOOR, OMEGA, WEIGHT, KNEE = slice(0, 9), 9, 10, 11, 12, 13, 14
PITCH0, HEADING, DT, REACH0, HIPS_BY, ARM0 = slice(15, 17), 17, 18, 19, 20, slice(21, 23)
UNIT, Z0, MASS = (slice(23 + i * N, 23 + (i + 1) * N) for i in range(3))
#: And the floor's pitch under each sole, as a sole pitched flat on it, rad, its heel up; the
#: point its height is read at, world x and z, m.
GROUND = slice(23 + 3 * N, 25 + 3 * N)
FLOOR_AT = slice(25 + 3 * N, 27 + 3 * N)
#: And a floor told the robot (`worker.told_floor`), MAP_K breakpoints at most: where it stood when
#: told and its way then, world x and z; each breakpoint along that way, m, and its height; how
#: many were told, 0 none. The heights are read over the floor felt under the robot's standing soles
#: (`impedance._landings`): its observer's height drifts, 1.2 cm/s on a landing.
MAP_K = 16
MAP_AT, MAP_WAY = slice(27 + 3 * N, 29 + 3 * N), slice(29 + 3 * N, 31 + 3 * N)
MAP_ALONG, MAP_RISE = slice(31 + 3 * N, 31 + 3 * N + MAP_K), slice(31 + 3 * N + MAP_K, 31 + 3 * N + 2 * MAP_K)
MAP_N = 31 + 3 * N + 2 * MAP_K
#: And the robot's elbows as it stood.
ELBOW0 = slice(MAP_N + 1, MAP_N + 3)
#: And the robot's way's turn since each sole was planted, rad (`se2.twisted`), naught for one in the air: a
#: standing sole's side is read on its way as it lay when it was planted (`stride.meets`).
PLANTED = slice(MAP_N + 3, MAP_N + 5)
#: And a point told the robot to come to rest over (`worker.told_rest`), x and z in its estimate's frame, and
#: whether one is told (1) or none (0): its steps land its capture point on it (`stride.meets`).
REST_AT, REST_ON = slice(MAP_N + 5, MAP_N + 7), MAP_N + 7
FRAME = MAP_N + 8
#: The loop's ask, flat: each sole standing (1) or not; the robot's centre of mass's acceleration and
#: each sole's, world; the pelvis's and the trunk's pitch wanted, rad; each knee's fold over its
#: posture and its rate; whether a turn is asked; the robot's knees' bend with its height; its
#: angular momentum's rate.
STANCE, COM_ACC, SOLE_ACC = slice(0, 2), slice(2, 5), slice(5, 11)
WANT, FOLD, FOLD_RATE = slice(11, 13), slice(13, 15), slice(15, 17)
TURNED, BEND, KDOT = 17, 18, slice(19, 22)
#: Kept in the ask from pass to pass: the robot's going, the speed its soles have made along its way
#: of late, m/s.
GOING = 22
#: And: the pelvis's and the trunk's roll and turn wanted, the turn from the robot's heading; each
#: sole's pitch wanted; its arms' swing; which soles' knees are asked a fold.
ROLLED, HEADED, TIPPED, SWUNG, FOLDS = slice(23, 25), slice(25, 27), slice(27, 29), 29, slice(30, 32)
#: And each standing sole's own turn and its middle's acceleration, world: flat again, or
#: over its ball; how far each stands on an edge, 1 its ball and -1 its heel; and, kept, the
#: heel's rise asked of each the pass before.
SETTLE, EDGE, HEELED = slice(32, 44), slice(44, 46), slice(46, 48)
#: And how far the robot strides, 0 to 1; each standing knee's fold before its swing, rad; kept,
#: how far each limb's stride has it off, 0 to 1, and how much higher the robot's swings clear the
#: floor for what a sole met, m; how far its capture point steps it, 0 to 1; how far each
#: swing has gone ahead of its rhythm, of its share; how far the robot's capture point is past a lone
#: standing sole's own side, m - where no swing reaches; how far what bears it off its soles
#: supports it, 0 to 1.
STRIDES, PREFOLD, SWINGS, RAISE, NEED, LEAD, OUTSIDE, BORNE = 48, slice(49, 51), slice(51, 53), 53, 54, slice(55, 57), 57, 58
#: And the rate the robot's knees' bend is damped toward, rad/s: its told rate, its told acceleration fed
#: through the damper (over POSTURE_KD's damping) - the stack's knee rows damp against it, not against still.
BEND_RATE = 59
#: And, kept, the tread of a floor told the robot each swing lands on (`treads.footholds`), -1 none.
CELL = slice(60, 62)
#: And the robot's sidechain's latch and envelope (`impedance._ducked`).
DUCKING = slice(62, 64)
#: And how far each sole rests where it is, 0 to 1 - the robot's step's swing rows weigh so.
RESTS = slice(64, 66)
#: And, kept, the robot's support's comparator (`borne.latched`): latched, the s it has been under its
#: release, the s since its strike; its box's corners along and across, low then high.
PROPPED, PROPPED_BELOW, PROPPED_SINCE, PROPPED_BOX = 66, 67, 68, slice(69, 73)
#: And the robot's arms' reach and fold.
REACHED, ELBOWED = 73, 74
#: And whether each leg is let go: off the floor while a seat or a bed bears the robot, its sole is no swing -
#: it hangs from its hip (`wrench._maps`). Swung, a seated sole that left the floor at 2e-4 rad stepped the
#: robot up onto one leg off the chair.
LET_GO = slice(75, 77)
#: And each limb's own shift of its place in the robot's rhythm, rad: 0 but in a leap (`impedance`, the
#: split).
SPLIT = slice(77, 79)
#: And, kept, the share of each limb's rhythm's swing its own began at: 0 there, less where its toes left first.
BEGUN = slice(79, 81)
#: And each leg's hold's dip, m: its hip under the height its heel rises for (`rocker.heels`' reach, `vault.vaults`
#: holds it there) - the leg's bend past its asked length, and past the heel's need its hip's fall under the arc.
DIP = slice(81, 83)
#: And each sole's landing (`stride.meets`) and its aim this pass (`stride.guarded`), on the robot's way, m.
MEET, AIM = slice(83, 87), slice(87, 91)
#: And how far each sole strides to its aim, against hanging under the robot (`swing.free`), 0 to 1.
STRODE = slice(91, 93)
ASK = 93

#: The robot's modes' numbers, its build's (`[gait.modes]`, `machine.body.gait`).
_G = gait.table('modes')
#: A unit of each mode on the robot: its centre of mass down, m; its trunk's pitch, rad; a sole clear of
#: the floor, m. The robot's legs' length is its figure's.
AXIAL_M, PITCH_RAD, CLEAR_M = _G['axial_m'], _G['pitch_rad'], _G['clear_m']
#: And of the robot's turns, rad: its pelvis's list, a hip up, and its turn, a hip forward; a
#: shoulder's reach, the other as far back, and an elbow's bend.
LIST_RAD, TURN_RAD, ARM_RAD = _G['list_rad'], _G['turn_rad'], _G['arm_rad']
LEG_M = THIGH + SHANK
#: Each mode's hand on a limb's place: place = HANDS . (unit x mode), mode = HANDS . place / 2.
HANDS = np.zeros((N, 2, 3))
HANDS[AXIAL, :, UP] = 1.0
HANDS[LATERAL, :, LEFT] = -1.0
HANDS[SAGITTAL, :, ALONG] = -1.0
HANDS[DRIVE, :, ALONG] = -LIMBS
HANDS[LIFT, :, UP] = LIMBS
HANDS[WIDTH, :, LEFT] = LIMBS
HOT = np.eye(N)
#: At rest: along the floor the capture point's law, its ZMP REST_K / omega past the robot's capture
#: point from where it is asked - a spring REST_K omega and a damper omega + REST_K over the robot's
#: mass; its height's, its turns' and a swinging sole's as the loop has them, 1/s^2 and 1/s.
REST_K = _G['rest_1_s']
#: A limb in the air at rest, 1/s^2 and 1/s.
LIMB_KD = (_G['limb_1_s2'], _G['limb_1_s'])
#: The robot's ZMP's polygon: none, its support's, the dynamic footprint. No limit on the robot's yaw
#: momentum.
NONE, SUPPORT, FOOTPRINT, FREE = 0.0, 1.0, 2.0, 1e9
#: Each leg's hip's yaw, roll and pitch among the robot's driven joints (`rounds.LEGS`); its sagittal chain,
#: the hip's pitch, the knee and the ankle, and a radian of each's flexion on its joint - the ankle's
#: dorsiflexion (`terms`).
HIPS = np.array([leg[:3] for leg in rounds.LEGS])
CHAIN = np.array([leg[2:5] for leg in rounds.LEGS])
FLEX = np.array([terms.TERMS[pt][1] for pt in (('hip', 'flexion'), ('knee', 'flexion'), ('ankle', 'dorsiflexion'))], float)
ISCHIAL = ortho.MANIFOLDS.index('ischial')
SOLE_LEAD_S, DORSAL_LO, DORSAL_HI, DORSAL_HEAD_SPAN = 0.05, 0.35, 0.85, 0.6


def pitched(y, rot):
    """The pelvis's and the trunk's pitch along the robot's way, rad (2,): `trunk_turns`' first row alone."""
    w, x, j, k = y[QUAT].reshape(2, 4).T
    up = np.stack([2.0 * (x * j - w * k), 1.0 - 2.0 * (x * x + k * k), 2.0 * (j * k + w * x)], axis=1)
    return libm.arctan2(up @ rot[ALONG], up[:, 1])


def trunk_turns(y, rot):
    """The pelvis's and the trunk's pitch along the robot's way (`pitched`), roll - the left up - and turn
    to its left, rad, and their rates: (3, 2) each."""
    w, x, j, k = y[QUAT].reshape(2, 4).T
    left = np.stack([1.0 - 2.0 * (j * j + k * k), 2.0 * (x * j + w * k), 2.0 * (x * k - w * j)], axis=1)
    on = np.stack([2.0 * (x * k + w * j), 2.0 * (j * k - w * x), 1.0 - 2.0 * (x * x + j * j)], axis=1)
    spin = y[SPIN].reshape(2, 3)
    return (np.stack([pitched(y, rot), libm.arctan2(left[:, 1], left @ rot[LEFT]),
                      libm.arctan2(on @ rot[LEFT], on @ rot[ALONG])]),
            np.stack([spin @ rot[LEFT], spin @ rot[ALONG], spin @ rot[UP]]))


def _turned(yaw, pitch, roll):
    """Quaternions (n, 4): a turn about up, then a pitch about the left, then a roll about
    the way on, rad."""
    (cy, cp, cr), (sy, sp, sr) = libm.cos(0.5 * np.stack([yaw, pitch, roll])), libm.sin(0.5 * np.stack([yaw, pitch, roll]))
    return np.stack([cy * cp * cr + sy * sp * sr, cy * sp * cr + sy * cp * sr,
                     sy * cp * cr - cy * sp * sr, cy * cp * sr - sy * sp * cr], axis=1)


def _legs(y, rot):
    """Each leg, its hip from its ankle in the robot's way's frame (2, 3), its length and that's
    rate: the robot's hips go as its centre of mass does, an ankle as its sole."""
    leg = hip_from_ankle(y, rot)
    long = np.linalg.norm(leg, axis=1)
    return leg, long, ((y[VCOM] - y[VSOLE].reshape(2, 3)) @ rot.T * leg).sum(axis=1) / long


def hip_from_ankle(y, rot):
    """`_legs`'s first: each leg, its hip from its ankle in the robot's way's frame (2, 3)."""
    tilt = y[TILT]
    spoke = np.stack([libm.sin(tilt), 0.0 * tilt, libm.cos(tilt)], axis=1)
    inward = np.stack([libm.cos(tilt), 0.0 * tilt, -libm.sin(tilt)], axis=1)
    return (y[HIP].reshape(2, 3) - y[SOLE].reshape(2, 3)) @ rot.T - ANKLE_H * spoke + leap.MIDDLE * inward


def under(y, fr, stance):
    """(the floor under each sole's middle, m; its rise a metre along the robot's way): a plane through
    the floor's height at its point, pitched as the soles in `stance` stand on it - level under
    half `stride.EDGE_RAD`. Read level, each swing up a 10 deg ramp came down on it early, 0.05
    to 0.09 m behind the robot's centre of mass, and it ran on to 1.7 m/s and fell at 5.1 s."""
    bears = (stance + TINY) / (stance.sum() + 2.0 * TINY)
    rise = bears @ -libm.tan(rocker.pitched(fr[GROUND]))
    return fr[FLOOR] + rise * ((y[SOLE].reshape(2, 3)[:, [0, 2]] - fr[FLOOR_AT]) @ fr[ROT][[0, 2]]), rise


def shortened(legs, fr, stance):
    """The robot's axial compression and its rate: how much shorter than the robot stood on the legs in
    `stance` are - none in it, both. Each by the load it bears (not kept): the chairs fell 3 of
    3 laid, snow 2, the run leap lost its flight and the viewport's errands fell."""
    w = (stance + TINY) / (stance.sum() + 2.0 * TINY)
    return ((fr[REACH0] - w @ legs[1]) / (AXIAL_M * fr[HIPS_BY]), -(w @ legs[2]) / (AXIAL_M * fr[HIPS_BY]))


def reading(y, fr, stance):
    """(the robot's modes, their rates, its legs, its turns and their rates) as it is, the soles in
    `stance` its standing ones."""
    rot = fr[ROT].reshape(3, 3)
    place = (y[SOLE].reshape(2, 3) - y[COM]) @ rot.T
    speed = (y[VSOLE].reshape(2, 3) - y[VCOM]) @ rot.T
    turn, spun = trunk_turns(y, rot)
    legs = _legs(y, rot)
    axial = shortened(legs, fr, stance)
    z = 0.5 * blas.einsum('nia,ia->n', HANDS, place) / fr[UNIT] + fr[Z0]
    zd = 0.5 * blas.einsum('nia,ia->n', HANDS, speed) / fr[UNIT]
    z += HOT[AXIAL] * (axial[0] - z[AXIAL])
    zd += HOT[AXIAL] * (axial[1] - zd[AXIAL])
    angle = (HOT[PITCH] * (turn[0, 1] - fr[PITCH0][1]) + HOT[LIST] * turn[1, 0] + HOT[TURN] * turn[2, 0]
             + HOT[ROCK] * 0.5 * (LIMBS @ y[TILT]) + HOT[ARMS] * 0.5 * (LIMBS @ (y[ARM] - fr[ARM0]))
             + HOT[REACH] * 0.5 * (y[ARM] - fr[ARM0]).sum() + HOT[ELBOWS] * 0.5 * (y[ELBOW] - fr[ELBOW0]).sum())
    rate = (HOT[PITCH] * spun[0, 1] + HOT[LIST] * spun[1, 0] + HOT[TURN] * spun[2, 0]
            + HOT[ROCK] * 0.5 * (LIMBS @ y[TILT_RATE]))
    return z + angle / fr[UNIT], zd + rate / fr[UNIT], legs, turn, spun


def read(y, fr, stance):
    """(the robot's modes, their rates) as it is (`ortho.MODES`' order), in the units they are asked
    in; `stance` the soles that stand (the ask's STANCE)."""
    return reading(y, fr, stance)[:2]


def sensed(s, loads, y):
    """`y` filled of `wbc.sense`'s `s` - with the robot's hips' joints (`hips`, world), its shoulders'
    reach forward and its elbows' bend (`arms`, `elbows`, rad) beside it - and the robot's soles'
    `loads`, N."""
    feet, turns, head = s['feet'], s['turns'], s['head']
    y[COM], y[VCOM], y[LOAD], y[MOMENT] = s['com'], s['vcom'], loads, s['k']
    y[SOLE] = np.concatenate([f['sole'] for f in feet])
    y[VSOLE] = np.concatenate([f['J6'][3:] @ s['v'] for f in feet])
    y[QUAT] = np.concatenate([t['quat'] for t in turns])
    y[SPIN] = np.concatenate([t['w'] for t in turns])
    y[LOWEST] = [f['pts'][:, 1].min() for f in feet]
    y[HIP], y[ARM], y[ELBOW] = np.ravel(s['hips']), s['arms'], s['elbows']
    y[PROP], y[PROP_LO], y[PROP_HI] = s.get('prop', (0.0, 0.0, 0.0))
    y[PALMS] = s.get('palms', (0.0, 0.0))
    y[TILT] = [libm.arcsin(clip(-f['R'][1, 2], -1.0, 1.0)) for f in feet]
    y[TILT_RATE] = [(f['J6'][:3] @ s['v']) @ f['R'][:, 0] for f in feet]
    y[VHEAD], y[HQUAT], y[HSPIN] = head['v'], head['quat'], head['w']
    return y


def seat(y, fr, pose):
    """Each leg's hip pitch, knee and ankle (2, 3), rad, as a seat holds them: the knee as `pose` bends
    it, the hip as high over the ankle and as far aside as the robot is (`_legs`), the sole flat - the ankle
    where that chain puts it (`seated.legs`), the hip off the robot's pelvis's pitch (`pitched`)."""
    rot = fr[ROT].reshape(3, 3)
    leg = _legs(y, rot)[0]
    knee = FLEX[1] * pose[CHAIN[:, 1]]
    high = np.sqrt(leg[:, UP] * leg[:, UP] + leg[:, LEFT] * leg[:, LEFT])
    behind = np.sqrt(np.maximum(SHANK * SHANK + THIGH * THIGH + 2.0 * SHANK * THIGH * libm.cos(knee) - high * high, 0.0))
    lean = libm.arctan2(-behind, high) + libm.arctan2(THIGH * libm.sin(knee), SHANK + THIGH * libm.cos(knee))
    return np.stack([FLEX[0] * (knee - lean + pitched(y, rot)[0]), FLEX[1] * knee, FLEX[2] * lean], axis=1)


def poses(a, y, fr, posture, bend, arms, reaches, folds, knees, w, clear=0.0):
    """(each sole's place asked as it swings (2, 3), the robot's posture (driven), its turns (pelvis,
    trunk) and a swinging sole's quaternion (2, 4)) of `a`, the stack's ask's arithmetic
    (`given`): `posture` its driven joints standing, rad; `bend` how each goes with its knees'
    (`bends.crouch`), `arms` with its arms' swing (`bends.swing`), `reaches` with their reach (`bends.reach`),
    `folds` with their fold (`bends.fold`); `knees` each knee's index among them; `w` what bears it
    (`latent.MANIFOLDED`). The robot's legs as it holds them: the robot's soles, its side and its back
    each hip on a line with its ankle - the crouch's column -, a seat its thigh (`seat`); a leg let go on the same, an
    open chain (`machine.moves.emancipation`): hung with its thigh level, on the floor its foot pressed the robot's
    pelvis up off it. A palm told to bear its arm a column."""
    soles, speeds = y[SOLE].reshape(2, 3), y[VSOLE].reshape(2, 3)
    # aside across the robot's way, the coronal plane its track is kept in (`:tarsal-coronal`, a swing's
    # circumduction 0): across its pelvis's own yaw, 18 deg into a swing with its soles 0.29-0.52 m apart along,
    # a standing sole 0.18-0.21 m aside read 0.085 and the swinging one was pushed 31 mm out, to land 0.15 m
    # aside for 0.08 aimed - its walk's leap stood 57 of 100 starts on the coaxial calf, 97 on the stock's
    lat = fr[ROT].reshape(3, 3)[LEFT]
    signs = np.array([1.0, -1.0])
    dl = signs * ((soles + SOLE_LEAD_S * speeds - soles[::-1]) @ lat)
    sw_at = soles + (a[STANCE][::-1] * signs * np.maximum(clear - dl, 0.0))[:, None] * lat
    pose = posture + bend * a[BEND] + arms * a[SWUNG] + reaches * a[REACHED] + folds * a[ELBOWED]
    pose[list(knees)] += a[STANCE] * a[PREFOLD]
    pose[CHAIN] += w[ISCHIAL] * (seat(y, fr, pose) - pose[CHAIN])
    dorsal = a[BORNE] * clip((-a[WANT][1] - DORSAL_LO) / (DORSAL_HI - DORSAL_LO), 0.0, 1.0)
    headed = (1.0 - dorsal) * a[HEADED] + dorsal * (0.5 * np.pi / DORSAL_HEAD_SPAN) * a[HEADED][0]
    rolled = (1.0 - dorsal) * a[ROLLED] * (libm.sq(libm.cos(headed)))
    turns = _turned(fr[HEADING] + headed, a[WANT], rolled)
    tips = _turned(fr[HEADING] + 0.0 * a[TIPPED], a[TIPPED], 0.0 * a[TIPPED])
    return sw_at, pose, turns, tips


#: Borne, the robot's trunk sensed this far back, rad, is a recline: the chain's step holds it
#: (`chain.chained`). On the walking step the bed's long side slid the robot off its edge onto the floor at 4.8
#: s; on the chain, its hands' and soles' push capped, the bed bore the robot through the run, 12.5 s, and the
#: robot lay square on it.
RECLINED_RAD = 0.35


ST0, LG0, FL0, FD0 = STANCE.start, LET_GO.start, FOLDS.start, FOLD.start
FR0, SW0, ED0, RS0 = FOLD_RATE.start, SWINGS.start, EDGE.start, RESTS.start
_SWING_SIDES = ((), (0,), (1,), (0, 1))


def _no_turns(_turns):
    return ()


def _two_turns(turns):
    return (turns[0], turns[1])


def _zero_reclined(_borne, _y, _fr, _pitched):
    return 0.0


def _borne_reclined(borne, y, fr, pitched_):
    return float(borne * (pitched_(y, fr[ROT].reshape(3, 3))[1] < -RECLINED_RAD))


_TURNS_OF = (_no_turns, _two_turns)
_RECLINED = (_zero_reclined, _borne_reclined)


def given(a, y, posed, knees, bend, fr, pitched_=pitched):
    """The stack's ask (`wbc.step`) of `a` and its poses (`posed`, `poses`), by the robot's stance: a sole
    that does not stand is asked its acceleration where it is; no turn is asked with none standing;
    each knee's posture is damped toward its share (`bend`, `crouch`) of the rate the robot's knees' bend is
    told (BEND_RATE: its told rate, its told acceleration fed through the damper); `reclined`
    borne with its trunk sensed past RECLINED_RAD back along its way (`fr`; `pitched_` its C).
    A standing knee the robot's stride has off (pre-swing) is asked its fold (`poses`' PREFOLD) as a row of
    its own: through the knees' summed row and the robot's posture alone it stayed at 30 deg and the robot's
    hip was still extending, 82 deg/s, as its toes left - a woman's flexes there."""
    sw_at, pose, turns, tips = posed
    st0, st1 = float(a[ST0]), float(a[ST0 + 1])
    lg0, lg1 = float(a[LG0]), float(a[LG0 + 1])
    k0, k1 = knees[0], knees[1]
    f0, f1 = (st0 < 0.5) & (lg0 < 0.5), (st1 < 0.5) & (lg1 < 0.5)
    free = _SWING_SIDES[f0 + 2 * f1]
    folded = _SWING_SIDES[(f0 & (float(a[FL0]) > 0.5)) + 2 * (f1 & (float(a[FL0 + 1]) > 0.5))]
    pre = _SWING_SIDES[((st0 > 0.5) & (float(a[SW0]) > 0.5)) + 2 * ((st1 > 0.5) & (float(a[SW0 + 1]) > 0.5))]
    speeds, accs = y[VSOLE].reshape(2, 3), a[SOLE_ACC].reshape(2, 3)
    borne, bend_rate = float(a[BORNE]), float(a[BEND_RATE])
    return {'stance': (st0 > 0.5, st1 > 0.5), 'let_go': (lg0 > 0.5, lg1 > 0.5),
            'com_acc': a[COM_ACC].copy(), 'turns': _TURNS_OF[int(a[TURNED]) > 0](turns), 'posture': pose,
            'kdot': a[KDOT].copy(), 'knee_rate': (float(bend[k0] * bend_rate), float(bend[k1] * bend_rate)),
            'settle': a[SETTLE].reshape(2, 6).copy(), 'edge': (float(a[ED0]), float(a[ED0 + 1])),
            'strides': float(a[STRIDES]), 'borne': borne, 'rests': (float(a[RS0]), float(a[RS0 + 1])),
            'reclined': _RECLINED[borne != 0.0](borne, y, fr, pitched_),
            'swing': {i: (sw_at[i].copy(), speeds[i].copy(), accs[i].copy(), tips[i]) for i in free},
            'fold': {**{i: (pose[knees[i]] + float(a[FD0 + i]), float(a[FR0 + i]), 0.0) for i in folded},
                     **{i: (pose[knees[i]], 0.0, 0.0) for i in pre}}}
