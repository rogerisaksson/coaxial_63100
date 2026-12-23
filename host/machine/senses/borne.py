"""What bears the robot off its soles as its skin feels it: its law's support, its step's contacts.

    prop, contacts, palms = borne.read(b, s, y, weight, hands)   # `wbc.sense`'s s, `machine.senses.edge`'s y
    named = borne.named(g)                                        # the robot's step's contacts this pass, named (`introspect`)

Each segment above the robot's soles pushed up (`edge.TOUCH`) at its touch's centre (`edge.AT`), placed
by the robot's own model as its estimate has it - a seat, a bed, the floor under a knee or the
robot's hands -: prop, the share of its weight the furniture bears and the box what bears the robot's
spans, its hands' points too, world (share, low (3,), high (3,)); contacts, each such point, its force
now (3,), the normal of what bears it (3,, `_normal`), its Jacobian (3, n) and that's drift (3,), whose force
the step finds (`machine.stack.wrench`). A contact's sensed force fed to the step instead, a stiff seat's a pass late,
the step cancelled the seat's stiffness a pass after it pushed - 695, 250, 88, 539, 131 N on it 30 ms apart, the
robot's soles' loads swinging 0 to 286 N. The robot's hands bear as the furniture does, a patch of their own
(CARPAL), out of prop's share: palms, each one's.
"""
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas
from machine.senses import edge
from machine.body import figure, gait
from machine.law import supervisor
from machine.senses import touch
from machine.law.modal import PALMS, PROP, PROP_HI, PROP_LO, PROPPED, PROPPED_BELOW, PROPPED_BOX, PROPPED_SINCE

#: A segment bears that is pushed up past this, N: the robot's skin's touch; never a wall's (`stride`'s edge).
BEARS_N, WALL_Y = edge.TOUCHED_N, gait.table('stride')['edge_rad']
#: The robot's arms' segments, upper arm to fingers, indices into its skin - its left's first: a hand braced,
#: or a forearm down on the bed as it lies back onto its elbows.
HANDS = np.array(touch.ARMS[0] + touch.ARMS[1])
#: The segments above the robot's soles (`touch.ABOVE`) and its arms', indices into its skin.
ABOVE = np.array(sorted(set(touch.ABOVE) | set(HANDS.tolist())))
#: What bears the robot's bounded where nothing does: its low and high corners, m, the bounds a touch widens.
NOWHERE = np.full(3, np.inf), np.full(3, -np.inf)
#: The robot's pelvis among them: its skin's one touch is the robot's two ischia's (`figure.SEAT_X` either
#: side), split by where it lies between them - the force-weighted point of two lines gives their shares
#: exactly - and laid on them as far as it pushes up the robot's pelvis (sat; lying on its back or
#: side the two meet at the touch). One point, a seat held the robot's roll by nothing: sat on its pelvis
#: alone it rolled off at 2e-4 rad.
PELVIS = edge.SKIN.index('pelvis')
#: What bears the robot is a surface under its skin: a bearing point's room is its segment's capsule's
#: radius round it along the floor (CAPSULES, `figure.skin_of` the segment's, a right side's mirrored; MuJoCo
#: gives a capsule one contact point). Points alone, sat on the robot's pelvis its box was the ischia's line and
#: the robot's centre of mass was asked back to it at 1.5 m/s^2.
CAPSULES = [[(r, np.asarray(a, float), np.asarray(b, float)) for r, a, b in figure.skin_of(name)] for name in edge.SKIN]
ALONG = np.array([1.0, 0.0, 1.0])


#: The robot's support's comparator, the master insert's (`supervisor`): latched from PROP_ENGAGE of the
#: robot's weight, let go under PROP_RELEASE held PROP_DWELL_S, never within PROP_BLANK_S of its strike.
_CMP = supervisor.insert()['contact-comparators']
PROP_ENGAGE, PROP_RELEASE = _CMP['schmitt-high-engage-fz'], _CMP['schmitt-low-release-fz']
PROP_DWELL_S, PROP_BLANK_S = 1e-3 * _CMP['min-state-dwell-ms'], 1e-3 * _CMP['impact-blanking-window-ms']


def skin_room(k, local):
    """(3,) m, skin segment `k`'s room round a point `local` of it (its frame): along the floor the radius of its
    capsule nearest the point, none a point."""
    gaps = []
    for r, a, b in CAPSULES[k]:
        ab = b - a
        t = float(np.clip(blas.mm(local - a, ab) / max(float(blas.mm(ab, ab)), 1e-12), 0.0, 1.0))
        gaps.append((float(blas.norm(local - (a + t * ab))) - r, r))
    return min(gaps, default=(0.0, 0.0))[1] * ALONG


def _normal(k, local, R):
    """(3,) the robot's skin's own estimate of the normal of what bears segment `k` at its touch `local` (its
    frame), world, into the robot: its capsule nearest the point outward there, by its own model
    turned (`R`), reversed - up where it has no capsule or the point lies on its axis; `read` takes it where
    the robot's edge has no contact normal (`edge.NORMAL`). Of the felt force instead, the robot's fists' 36-44 deg
    of real shear on a level seat tilted it and the robot's plan's cap and box about it set 7-21 N of the robot's
    hands' 50 up; of its pelvis's capsules on a bed it read 111 N across on 84 up."""
    best = (math.inf, math.inf, np.zeros(3))
    for r, a, b in CAPSULES[k]:
        ab = b - a
        t = float(np.clip(blas.mm(local - a, ab) / max(float(blas.mm(ab, ab)), 1e-12), 0.0, 1.0))
        q = local - (a + t * ab)
        here = float(blas.norm(q)) - r
        wins = (here < best[0]) or (here == best[0] and r < best[1])
        best = (best, (here, r, q))[wins]
    size = float(blas.norm(best[2]))
    ok = bool(CAPSULES[k]) and (size > 0.0)
    return (np.array([0.0, 1.0, 0.0]), -blas.mm(R, best[2] / (size + float(not ok))))[ok]
#: The segments one surface bears are one patch of the robot's step: the way of what bears it (`_normal`), the
#: world's axis it is most along and its sign - a seat's, a bed's or a floor's all up, a backrest's or a wall's all
#: one way across (the lodge's surfaces stand square; a yawed wall's split); by the push's way, the robot's fists'
#: shear on a seat at its friction (49 of 50 N up) took them to a patch across. Each hand a patch of its own past
#: every other's (CARPAL on, a side's apart): split as felt between them, one hand's share held what it was and the
#: asymmetry grew till it let go. A let-go foot's past both hands' (LET on): held against the floor alone - held
#: still along it too, the robot's legs sliding out as it sat braked them 102 N and threw it back over
#: its seat. Each let-go foot a patch of its own (LET on, a side's apart), its push its own cap
#: (`machine.moves.emancipation`): shed one by one.
CARPAL = 6
LET = 3 * CARPAL


def _pelvis_points(push, at):
    sat = float(np.clip(push[1] / max(float(blas.norm(push)), 1e-9), 0.0, 1.0))
    left = float(np.clip((at[0] + figure.SEAT_X) / (2.0 * figure.SEAT_X), 0.0, 1.0))
    to_left = np.array([sat * (figure.SEAT_X - at[0]), 0.0, 0.0])
    to_right = np.array([sat * (-figure.SEAT_X - at[0]), 0.0, 0.0])
    return ((left, at + to_left), (1.0 - left, at + to_right))


def _single_point(_push, at):
    return ((1.0, at),)


_POINT_PICK = (_single_point, _pelvis_points)


def _points(k, push, at):
    """((share, point in the segment's frame), ..) of skin segment `k`'s touch `push` at `at`: one, the robot's
    pelvis's two ischia's (PELVIS) - a pivot's single point let the chain's plan spin it for free and it
    pushed too little against the mattress's friction; two points slide at their box as the robot turns."""
    return _POINT_PICK[bool(k == PELVIS)](push, at)


#: (the robot's skin above its soles and the let-go feet, which of it is no hand) by the feet let go:
#: four at most.
_SKINS: dict = {}


def _skin(soled):
    skin = np.concatenate([ABOVE, soled]).astype(int)
    return skin, ~np.isin(skin, HANDS)


def _init_skin(b):
    b.skin = np.array([b.m.body(name).id for name in edge.SKIN])
    b.jacs = np.zeros((3, b.m.nv)), np.zeros((3, b.m.nv))
    return b.skin


def _cached_skin(b):
    return b.skin


_SKIN_PICK = (_cached_skin, _init_skin)


def laid(b):
    """The robot's skin's bodies in its law's model `b` and a point's Jacobian rows each way (3, nv), laid on `b` once
    (`b.skin`, `b.jacs`): what `read` walks, in python or in C (`tools.cores.borne`), and `emancipation.seated`'s
    rows."""
    return _SKIN_PICK[getattr(b, 'skin', None) is None](b)


def _add_points(b, s, borne, felt, box, contacts):
    """(N up that props the robot, the box's low and high corners): the points of one segment's push added to `contacts`,
    `borne` the segment (its index, body, frame, prop, carpal, side, let), `felt` (its push and normal in the world, give,
    push and point in its frame)."""
    k, body, R, prop, carpal, side, let = borne
    f, nrm, give, push, at_k = felt
    (low, high), (jp, jr) = box, b.jacs
    axis = int(np.argmax(np.abs(nrm)))
    patch = 2 * axis + int(nrm[axis] < 0.0) + CARPAL * (1 + side) * int(carpal) + LET * (1 + side) * let
    for share, local in _points(k, push, at_k):
        p, room = b.d.xpos[body] + blas.mm(R, local), skin_room(k, local)
        low, high = np.where(prop, np.minimum(low, p - room), low), np.where(prop, np.maximum(high, p + room), high)
        b.mj.mj_jac(b.m, b.d, jp, jr, p, body)
        J = jp[:, :b.n].copy()
        b.mj.mj_jacDot(b.m, b.d, jp, jr, p, body)
        contacts.append({'p': p, 'f': share * f, 'n': nrm, 'J': J, 'dJv': blas.mm(jp[:, :b.n], s['v']), 'carpal': carpal,
                         'side': side, 'patch': patch, 'room': float(room[0]), 'body': int(body), 'give': give})
    return f[1] * float(k not in HANDS) * prop, low, high


def _edge_normal(_k, _at_k, R, nrm_k):
    return blas.mm(R, nrm_k)


def _caps_normal(k, at_k, R, _nrm_k):
    return _normal(k, at_k, R)


_NORMAL_PICK = (_caps_normal, _edge_normal)


def _skip_points(_b, _s, _borne, _felt, box, _contacts):
    return 0.0, *box


_WALL_SKIP = (_add_points, _skip_points)


def _body_name(m, idx):
    return m.body(idx).name


def _sole_name(_m, idx):
    return 'sole%d' % (-1 - idx)


_CONTACT_NAME = (_sole_name, _body_name)


def _zero_vel(_j, _v):
    return [0.0, 0.0, 0.0]


def _jac_vel(j, v):
    return blas.mm(np.asarray(j, float), v).tolist()


_CONTACT_VEL = (_zero_vel, _jac_vel)


def read(b, s, y, weight, hands=0.0, let_go=(0.0, 0.0)):
    """(prop, contacts, palms) of `y`'s touch above the robot's soles: its model `b`'s data posed as
    `wbc.sense` left it for `s`, `weight` the robot's own, N; its hands' contacts where the robot's
    text tells them to bear (`hands`, their share told, `ortho.PALMAR`) - untold, an arm swinging over a seat
    holds no hand still on it, its push its palms' -, a let-go leg's foot too, not its toes (`let_go`,
    `machine.moves.emancipation`): no contact, the step took that leg for hanging on the floor; its toes held
    still, their passive joint was asked 500-835 rad/s^2 and the whole ask shrank to nothing. Each contact its
    segment's give, m/s^2 a N: the solver's impedance on its support's normal rows as the robot's skin feels
    it (`edge.GIVE`; a_n = a_ref - rot f_n, a force asked past what is felt costs acceleration into the
    support), the closed chains' QP holding it giving so (`chain.gives_of`) - as the foam's give past the
    floor's, a chair's was none and the plan split the robot's seat's load as it pleased at a_n = 0, believing
    a scoot it never drove -; the robot's regime's own foam 27.9. The robot's drives' wind-up is no give of
    the contact's: its hand's push on a seat rises as the rotor winds the box up while the hand stays
    still, so the plan may plan it (counted as the contact's give it tied the hands' push to what they felt
    and the robot's bench fell from 3 of 6 met to 1). The robot's thighs and shanks on what bears the robot's
    are contacts like its pelvis (its sled's, `chain_qp.unknowns`): skipped while the robot
    sat, their static friction - 24 N against its hands' 93 on a chair's seat - braked a scoot the
    robot's plan believed it drove."""
    d = b.d
    ids = laid(b)
    pushes, at, nrms = y[edge.TOUCH].reshape(-1, 3), y[edge.AT].reshape(-1, 3), y[edge.NORMAL].reshape(-1, 3)
    up, low, high, contacts, palms = 0.0, NOWHERE[0], NOWHERE[1], [], np.zeros(2)
    soled = [touch.SOLES[k][0] for k in filter(lambda k: let_go[k] > 0.5, (0, 1))]
    foot = {touch.SOLES[k][0]: k for k in (0, 1)}
    skin, handless = _SKINS.get(tuple(soled)) or _SKINS.setdefault(tuple(soled), _skin(soled))
    pushed, untold = skin[pushes[skin].any(axis=1)], (set(skin[~handless].tolist()), set())[bool(hands > 0.0)]
    bearing = [(k, d.xmat[ids[k]].reshape(3, 3), blas.mm(d.xmat[ids[k]].reshape(3, 3), pushes[k])) for k in pushed]
    eligible = []
    for k, rot, f in filter(lambda item: item[2][1] > BEARS_N, bearing):
        let = int(k in soled)
        side = int(k in HANDS[len(touch.ARMS[0]):]) + let * foot.get(k, 0)
        carpal = float(k in HANDS)
        palms[side] += f[1] * carpal
        eligible.append((k, rot, f, float(k not in soled), let, side, carpal))
    for k, rot, f, prop, let, side, carpal in filter(lambda row: row[0] not in untold, eligible):
        give = float(y[edge.GIVE][k])
        nrm = _NORMAL_PICK[bool((nrms[k] != 0.0).any())](k, at[k], rot, nrms[k])
        nrm = nrm / math.sqrt((float(nrm[0]) * float(nrm[0]) + float(nrm[1]) * float(nrm[1])) + float(nrm[2]) * float(nrm[2]))
        dot = (float(nrm[0]) * float(f[0]) + float(nrm[1]) * float(f[1])) + float(nrm[2]) * float(f[2])
        nrm = (nrm, -nrm)[dot < 0.0]
        du, low, high = _WALL_SKIP[float(nrm[1]) <= WALL_Y](
            b, s, (k, ids[k], rot, prop, carpal, side, let), (f, nrm, give, pushes[k], at[k]), (low, high), contacts)
        up += du
    held = np.isfinite(low[0])
    return (up / weight, np.where(held, low, 0.0), np.where(held, high, 0.0)), contacts, palms / weight


def latched(y, rot, a, dt):
    """(the robot's support off its soles, 0 or 1; (its box's low and high corners along and across in
    the robot's way's frame, that support)): what bears it - a seat, a bed, a knee's floor - on the
    robot's support's comparator, kept in `a` and stepped `dt` s on; its box held while what bears the robot
    is under its release; the robot's hands' share with the furniture's (`borne`): the furniture's alone, a
    hitch on its hands let it go under the release and the robot's soles stood under it again.
    The furniture's share ramped to PROP_ON, a brush of the bed's frame at the dock, 0.07 of the robot,
    counted 0.07, its parry stepped it back into it and over the edge; reclining on the bed's
    edge it went 0.66, 0, 0.17, 0.71 in a second, each zero dropped the bed from the robot's support, the
    robot's soles lifted in turn and it slid onto the mattress. A palm still bearing on what bears the robot holds
    its support however little it bears that pass: let go under the release while the robot's hands rested on the
    seat at 8-15 N after a dip, its capture point stepped it out of the crouch onto one sole (test_errands' chair)."""
    share, latched = y[PROP] + y[PALMS].sum(), a[PROPPED]
    on = (1.0 - latched) * (share >= PROP_ENGAGE)
    under = latched * (share < PROP_RELEASE) * (y[PALMS].sum() <= 0.0)
    a[PROPPED_BELOW] = under * (a[PROPPED_BELOW] + dt)
    a[PROPPED_SINCE] = (1.0 - on) * (a[PROPPED_SINCE] + dt)
    off = under * (a[PROPPED_SINCE] >= PROP_BLANK_S) * (a[PROPPED_BELOW] >= PROP_DWELL_S)
    a[PROPPED] = latched + on - off
    xs, zs = np.array([y[PROP_LO][0], y[PROP_HI][0]]), np.array([y[PROP_LO][2], y[PROP_HI][2]])
    way = blas.mm(np.stack([np.repeat(xs, 2), np.zeros(4), np.tile(zs, 2)], axis=1), rot.T)
    box = np.concatenate([way[:, :2].min(axis=0), way[:, :2].max(axis=0)])
    a[PROPPED_BOX] = np.where(share >= PROP_RELEASE, box, a[PROPPED_BOX])
    propped = a[PROPPED].copy()
    return propped, (a[PROPPED_BOX][:2].copy(), a[PROPPED_BOX][2:].copy(), propped)


def named(g):
    """The robot's step's contacts this pass, named (`introspect`'s `contacts` layer): the contacts the robot's
    step was given (`motion.control`'s `solve_in`, else the reader's) - each its body ('sole0', 'sole1' a
    standing sole), patch, point p and felt force f, world (m, N), the normal n of what bears it, its give (m/s^2
    a N) and its point's speed v (m/s)."""
    sc = (g.get('solve_in') or (g.get('s') or {},))[0]
    m, v, out = g['body'].m, np.asarray(sc.get('v', ()), float), []
    for c in sc.get('contacts', ()):
        k = int(c.get('body', -1))
        name = _CONTACT_NAME[k >= 0](m, k)
        vel = _CONTACT_VEL[bool(len(v))](c['J'], v)
        out.append({'body': name, 'patch': int(c.get('patch', 0)),
                    'p': [float(x) for x in c['p']], 'f': [float(x) for x in c['f']], 'n': [float(x) for x in c['n']],
                    'give': float(c.get('give', 0.0)), 'v': vel})
    return out
