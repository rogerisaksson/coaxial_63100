"""A figure's joints found on its mesh, and the mesh laid on the robot: trunk, legs and hung arms."""
import math
from typing import Any

from coaxial.graphics import fall
from machine.body import figure

#: A figure's arm from its shoulder to its fingertips: the shares its elbow and its wrist stand at.
ELBOW, WRIST = 0.39, 0.76
#: A figure's hip joint over its crotch, a share of its crown's height; a seam's half width at a
#: wrist, m; a sector along a limb, m - a garment's corners stand 10-20 mm apart; how far ahead
#: of its neck's front a figure's chin stands at the least, m - its face is its skin over that.
HIP_UP, SEAM_M, SECTOR, JAW_M = 0.05, 0.012, 0.03, 0.02
#: A shoulder's fall from the arms out to the arms hung, m: a clavicle 150 mm long turns 10-15
#: deg, its end 26-39 mm; a figure posed arms out, hung without it, stands square-shouldered.
SHRUG_M = 0.03
#: How a figure's joints are sought, shares of its reach to a fingertip: from where on it is arm, the stretch its arm's
#: thickness is told over, how far out its armpit may lie; shares of its height: over what its armpit lies and under what
#: its legs, from where up its crotch is, and where its ankle may be.
ARM_FROM, THICK_FROM, THICK_TO, PIT_TO = 0.6, 0.55, 0.8, 0.6
PIT_OVER, LEGS_UNDER, CROTCH_OVER, ANKLE_FROM, ANKLE_TO = 0.6, 0.65, 0.3, 0.03, 0.2
#: ... m: a slice of its arm, how near its middle a thigh comes where the legs meet, how far under the crotch a leg's axis
#: is told, half a slab its hips' reach is told in.
SLICE_M, MET_M, AXIS_UNDER_M, HIPS_SLAB_M = 0.02, 0.006, 0.04, 0.02
#: The last of a limb's 128 sectors a corner is laid in, 3.8 m along it: the one past it parts it from the next limb's.
LAST_SECTOR = 126
#: Half and all of the stretch a bend is blended over, at the crotch and at the elbow, m; past the joint where a corner is
#: all its arm's, and how far under the armpit's line its share starts and over what it grows, m.
BEND_HALF_M, BEND_M, ARM_ALL_M, ARM_UNDER_M, ARM_GROWS_M = 0.03, 0.06, 0.03, 0.025, 0.02


def joints(v) -> dict[str, Any]:
    """A T-posed figure's joints found on its corners `v` (no hair, none left out), m: its crown,
    its arms' axis (y, z), fingertip, armpit, elbow and wrist (x), its crotch, hip, knee and
    ankle (y), its leg's axis at the hip and at the ankle (x, z)."""
    from coaxial.model.blocks import numpy as np
    slices, left = fall.slices, v[v[:, 0] > 0.0]
    crown, tip = float(v[:, 1].max()), float(left[:, 0].max())
    arm = left[left[:, 0] > ARM_FROM * tip]
    arm_y, arm_z = float(np.median(arm[:, 1])), float(np.median(arm[:, 2]))
    thick = float(np.median([np.ptp(s[:, 1]) for _at, s in slices(left, 0, THICK_FROM * tip, THICK_TO * tip, SLICE_M) if len(s)]))
    pit = float(max(at for at, s in slices(left[left[:, 1] > PIT_OVER * crown], 0, 0.1 * tip, PIT_TO * tip)
                    if len(s) and s[:, 1].min() < arm_y - 1.5 * thick))
    low = v[(v[:, 1] < LEGS_UNDER * crown) & (np.abs(v[:, 0]) < pit)]
    # The legs stand apart from the floor up to the crotch: the first slice nothing parts.
    crotch = next(at for at, s in slices(low, 1, CROTCH_OVER * crown, LEGS_UNDER * crown, 0.01)
                  if len(s) and np.abs(s[:, 0]).min() < MET_M)
    leg = low[low[:, 0] > 0.0]
    ankle = min(((np.ptp(s[:, 0]), at) for at, s in slices(leg, 1, ANKLE_FROM * crown, ANKLE_TO * crown) if len(s)))[1]

    def axis(at):
        s = leg[np.abs(leg[:, 1] - at) < 0.01]
        return (float(s[:, 0].min() + s[:, 0].max()) / 2.0, float(s[:, 2].min() + s[:, 2].max()) / 2.0)
    hip = float(crotch + HIP_UP * crown)
    return {'crown': crown, 'arm': (arm_y, arm_z), 'tip': tip, 'pit': pit, 'elbow': pit + ELBOW * (tip - pit),
            'wrist': pit + WRIST * (tip - pit), 'crotch': float(crotch), 'hip': hip,
            'knee': (hip + float(ankle)) / 2.0, 'ankle': float(ankle), 'leg': axis(crotch - AXIS_UNDER_M), 'foot': axis(ankle)}


def under_garment(v, j, clothed):
    """Whether each corner of `v` stands under a garment's (`clothed`, its corners among `v`): about
    its limb's axis - the trunk's, a leg's, an arm's - a garment's corner in its sector, SECTOR along
    and a twelfth round, or in the one beside it round - a thinned garment's corners stand 14 mm
    apart, and a sector with none left the skin under it bare -, further out; and the corner
    between that garment's ends along the limb there - an end within SECTOR of the limb's own, a
    leg's at the crotch, an arm's at the armpit, is none. Told by sectors alone a neck stood
    covered 17 mm over its collar."""
    from coaxial.model.blocks import numpy as np
    x, y, z = v[:, 0], v[:, 1], v[:, 2]
    arm, leg = np.abs(x) > j['pit'], (y < j['crotch']) & (np.abs(x) <= j['pit'])
    lx, lz = (np.interp(y, [j['ankle'], j['hip']], [j['foot'][i], j['leg'][i]]) for i in (0, 1))
    limb, along = (arm | leg) * (1 + arm * 2 + (x > 0.0)), np.where(arm, np.abs(x), y)
    across = np.where(arm, y - j['arm'][0], np.where(leg, np.abs(x) - lx, x))
    ahead = z - np.where(arm, j['arm'][1], np.where(leg, lz, j['leg'][1]))
    row, about = limb * 128 + np.clip(along / SECTOR, 0, LAST_SECTOR).astype(int), (
        (np.arctan2(ahead, across) + math.pi) / (math.pi / 6.0)).astype(int) % 12
    reach, out, ends = np.hypot(across, ahead), np.zeros((5 * 128, 12)), np.full((2, 5, 12), np.inf)
    np.maximum.at(out, (row[clothed], about[clothed]), reach[clothed])
    for end, sign in ((0, 1.0), (1, -1.0)):
        np.minimum.at(ends[end], (limb[clothed], about[clothed]), sign * along[clothed])
    out, ends = (np.stack([np.roll(told, turn, -1) for turn in (-1, 0, 1)]) for told in (out, ends))
    bounds = np.array([(j['crotch'], j['crown']), (0.0, j['crotch']), (0.0, j['crotch']), (j['pit'], j['tip']),
                       (j['pit'], j['tip'])])
    first = np.where(ends.min(axis=0)[0] < bounds[:, :1] + SECTOR, -np.inf, ends.min(axis=0)[0])
    last = np.where(-ends.min(axis=0)[1] > bounds[:, 1:] - SECTOR, np.inf, -ends.min(axis=0)[1])
    return (out.max(axis=0)[row, about] > reach) & (along >= first[limb, about]) & (along <= last[limb, about])


def _turned(q, deg):
    """Rows `q` turned about z by `deg`, a row its own."""
    from coaxial.model.blocks import numpy as np
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.stack([c * q[:, 0] - s * q[:, 1], s * q[:, 0] + c * q[:, 1], q[:, 2]], 1)


#: Where one part is cut from the next, m: a hand over its wrist's joint, a forearm over its elbow's, the head under its
#: joint and the neck under its own, the torso under its own, the pelvis under its own, a thigh over its knee's.
CUT_HAND_M, CUT_FOREARM_M, CUT_HEAD_M, CUT_TORSO_M, CUT_PELVIS_M, CUT_KNEE_M = 0.015, 0.03, 0.02, 0.035, 0.11, 0.035


def rest_frames():
    """({segment: (its place, its turn)} of the robot at rest, its upper arm's and its forearm's length, m)."""
    from coaxial.model.blocks import numpy as np
    frames = {seg: (np.array(place), np.array(turn)) for seg, (place, turn) in figure.frames(
        {}, (0.0, 0.0, 0.0), figure.IDENT).items()}
    upper, fore = (float(np.linalg.norm(frames['left_' + b][0] - frames['left_' + a][0]))
                   for a, b in (('upper_arm', 'forearm'), ('forearm', 'hand')))
    return frames, upper, fore


def segmented(mid, reach, rested):
    """The segment each triangle moves with, by its middle `mid` at rest and how far along its arm it stands, `reach` (under
    -0.5 on no arm), on the robot `rested` (`rest_frames`)."""
    from coaxial.model.blocks import numpy as np
    frames, upper, fore = rested
    side, y = np.where(mid[:, 0] > 0.0, 'left_', 'right_'), mid[:, 1]
    limb = np.where(reach > upper + fore - CUT_HAND_M, 'hand', np.where(reach > upper - CUT_FOREARM_M, 'forearm', 'upper_arm'))
    high = np.where(y > frames['head'][0][1] - CUT_HEAD_M, 'head', np.where(
        y > frames['neck'][0][1] - CUT_HEAD_M, 'neck', np.where(
            y > frames['torso'][0][1] - CUT_TORSO_M, 'torso', np.where(
                y > -CUT_PELVIS_M, 'pelvis', np.where(
                    y > frames['left_shank'][0][1] + CUT_KNEE_M, 'thigh', 'shank')))))
    return np.where(reach > -0.5, np.char.add(side, limb), np.where(
        np.isin(high, ('thigh', 'shank')), np.char.add(side, high), high))


def fitted(v, j):
    """(corners in the robot's pelvis frame at rest, each corner's place along its arm past the
    shoulder - m of the robot's, -1 on the trunk -, the share of its arm's turns each takes, the
    corners with its arms out): the figure's `v` at its joints `j` laid on the robot's, its arms
    hung."""
    from coaxial.model.blocks import numpy as np
    at = {seg: np.array(place) for seg, (place, _turn) in figure.frames(
        {}, (0.0, 0.0, 0.0), figure.IDENT).items()}
    hip, knee, ankle = (at['left_' + seg] for seg in ('thigh', 'shank', 'foot'))
    shoulder, elbow, wrist = (at['left_' + seg] for seg in ('upper_arm', 'forearm', 'hand'))
    k = float((shoulder[1] - hip[1]) / (j['arm'][0] - j['hip']))
    x, y, z = v[:, 0], v[:, 1], v[:, 2]
    up = np.where(y >= j['hip'], hip[1] + k * (y - j['hip']), np.where(
        y >= j['knee'], hip[1] + (y - j['hip']) * (hip[1] - knee[1]) / (j['hip'] - j['knee']),
        knee[1] + (y - j['knee']) * (knee[1] - ankle[1]) / (j['knee'] - j['ankle'])))
    # A shoulder's joint stands a sleeve's radius past the armpit, on the arm's axis: the trunk as
    # wide between its arms as the robot's is. With the armpit's line laid on the joint the arms
    # hung half within the trunk's sides, 45 mm, and stood through its top's.
    base, rim, spine = j['neck']
    sleeve = j['arm'][0] - j['under']
    joint = j['pit'] + sleeve
    # The figure's hips and legs no wider than the robot's own (`figure.BODY`: a thigh's reach
    # aside of its hip's joint): 38 mm wider a side, they stood the tee's hem into the forearms.
    out = float(np.abs(x[np.abs(y - j['crotch']) < HIPS_SLAB_M]).max()) - j['leg'][0]
    slim = min(k, max(abs(f[0]) + r for seg, r, f, _to in figure.BODY if seg == 'thigh') / out)
    wide = np.interp(y, [j['hip'], j['arm'][0], base], [
        (hip[0] + slim * out) / (out + j['leg'][0]), shoulder[0] / joint, k])
    lx, lz = (np.interp(y, [j['ankle'], j['hip']], [j['foot'][i], j['leg'][i]]) for i in (0, 1))
    legs = np.clip((j['crotch'] + BEND_HALF_M - y) / BEND_M, 0.0, 1.0)[:, None]
    # The figure's spine on the robot's: its arms' axis on the shoulders' joints, its neck's middle on the
    # axis the head turns about - 30 and 42 mm ahead of where its own stood over its hips: a head
    # turned about an axis before its neck slid off it.
    lean = np.interp(y, [j['hip'], j['arm'][0], base], [0.0, shoulder[2] - k * (j['arm'][1] - j['leg'][1]),
                                                       at['head'][2] - k * (spine - j['leg'][1])])
    trunk = np.stack([wide * x, up, k * (z - j['leg'][1]) + lean], 1)
    out = legs * np.stack([np.sign(x) * (hip[0] + slim * (np.abs(x) - lx)), up, slim * (z - lz)], 1) + (1.0 - legs) * trunk
    # The arms: along the arm to the robot's lengths, their girth by k; hung by the robot's rest.
    a, bent, hand = np.abs(x) - joint, j['elbow'] - joint, j['wrist'] - joint
    upper, fore = math.dist(shoulder, elbow), math.dist(elbow, wrist)
    along = np.where(a < bent, a * upper / bent, np.where(
        a < hand, upper + (a - bent) * fore / (hand - bent), upper + fore + k * (a - hand)))
    hang, bend = (math.degrees(math.atan2(d[1], d[0])) for d in (elbow - shoulder, wrist - elbow))
    # The shoulders fall as the arms are hung: what stands by the neck comes SHRUG_M higher over
    # the joints than with the arms out - none of it at the armpit's width, all within a
    # collar's rim about the neck (`j['neck']`: where the neck leaves the shoulders, that rim).
    span = base - j['arm'][0]
    out[:, 1] += k * SHRUG_M * max(-hang, 0.0) / 90.0 * np.clip((y - j['arm'][0] + span) / (2.0 * span), 0.0, 1.0) * (
        np.maximum(np.clip((j['pit'] - np.abs(x)) / (j['pit'] - rim), 0.0, 1.0), np.clip((y - base) / span, 0.0, 1.0)))
    q = np.stack([along, k * (y - j['arm'][0]), k * (z - j['arm'][1])], 1)
    q = (upper, 0.0, 0.0) + _turned(q - (upper, 0.0, 0.0), (bend - hang) * np.clip((along - upper + BEND_HALF_M) / BEND_M, 0.0, 1.0))
    # An arm's share of a corner: none at the armpit's line, all 30 mm past the joint, and none
    # under the armpit (`j['under']`, a sleeve's underside) - a top's side there is the trunk's:
    # hung with the arm, it stood out in spikes as the arm was raised. A corner takes that share
    # of the shoulder's turns too (`plated.BLENDS`, `drape`): told by its height there, the armpit tore.
    arm = np.clip((a + sleeve) / (sleeve + ARM_ALL_M), 0.0, 1.0) * np.clip((y - j['under'] + ARM_UNDER_M) / ARM_GROWS_M, 0.0, 1.0)
    hung = shoulder + _turned(q, hang * arm)
    hung[:, 0] *= np.sign(x)
    return out + arm[:, None] * (hung - out), np.where(arm > 0.0, along, -1.0), arm, out
