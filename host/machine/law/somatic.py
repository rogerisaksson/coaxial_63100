"""The kernel's Step 4 on the robot's loop: its legs' reach, its slide on what bears it, its load told.

    somatic.asked(g, s, out, told, ask)    # a pass: the step's edge, slide, fz_cap and slid_cap asks laid

somatic_interaction_core.lisp. Reachability (`modulate-kinematic-reachability`): each leg's reach, its hip to
its sole over the robot's leg's length (LEG_M), rho; from RHO[0] to RHO[1] its sole's centre of
pressure goes onto its ball (the step's `edge`), by the share of the robot the furniture is told to bear -
standing, rho 1 and nothing borne, its soles are its own. The Coulomb slide
(`drive-tangential-coulomb-slide`): the robot's text's slide (`ortho.SLIDE`, m/s along its way,
forward +) names its regime, the robot's pressing contacts' normal load capped at that regime's share of the
robot's weight (CAPS: its sit's ingress, deeper, and its egress) and the slide they may take; the
slide itself the robot's step feels and follows (`wrench._patch`, `rounds.pushed`) - a point's velocity asked
of it lifted the robot off the seat, a drag assumed of a stuck seat fought it (seat findings). What
bears the robot off its soles is capped at its told share of what is told (`ortho.MANIFOLDS`: a pan's
wrench homotopy; nothing told, no cap), never under what the robot's balance needs of it (`lever`): a rise's
lean so hands the robot to its soles as its centre of mass comes over its heels;
uncapped, the seat bore all of it through the lean and the dock's lean never ended.
"""
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np
# np.clip's own ufunc, its Python layers left out: the same bits, 3.7 -> 1.3 us a call
from numpy._core.umath import clip as CLIP  # pyright: ignore[reportAttributeAccessIssue]

from machine import blas, libm
from machine.texts import kernel, ortho
from machine.law import impedance, latent, modal, poise, stride
from machine.law.se2_gaits import DORSAL
from machine.moves import seated
from machine.senses.borne import PROP_ENGAGE
from machine.senses.observer import TINY
from machine.stack.rounds import ROOM
from machine.stack.wbc import CONTACT_K
from machine.body.figure import ANKLE_H, SHANK, THIGH

_REACH = kernel.node('modulate-kinematic-reachability', 'reachability')['equinus-morph-window']
_OPEN = kernel.node('xform-intentional-limb-emancipation', 'open-chain')['open-chain-impedance']
#: The robot's leg's length, hip to sole, m; the reach the equinus morphs over, of it.
LEG_M = ANKLE_H + THIGH + SHANK
RHO = tuple(_REACH['rho-bounds'])
#: The ankle's plantarflexion slew across the equinus reach window, rad (`modulate-kinematic-reachability`).
SLEW_LO, SLEW_HI = (float(v) for v in _REACH['talocrural-plantarflex-slew-rad'])
#: The Achilles tendon's series-elastic quality factor in the equinus window (`modulate-kinematic-reachability`).
ACHILLES_Q = float(_REACH['achilles-series-elastic-q'])
#: The talocrural pitch joints among the driven joints, and their scalar left/right indices.
ANKLES = modal.CHAIN[:, 2]
ANKLE_L, ANKLE_R = int(modal.CHAIN[0, 2]), int(modal.CHAIN[1, 2])
#: Array offsets for upright equinus ankle modulation (furniture rows, sole tilt/ground, frame rows, linear settle).
FURN0, FURN1, FURN2 = ortho.FURNITURE.start, ortho.FURNITURE.start + 1, ortho.FURNITURE.start + 2
TILT0, TRATE0, GROUND0 = modal.TILT.start, modal.TILT_RATE.start, modal.GROUND.start
ROT_AL, ROT_LF, ROT_UP = (modal.ROT.start + 3 * stride.ALONG, modal.ROT.start + 3 * stride.LEFT,
                          modal.ROT.start + 3 * stride.UP)
LIN0, LIN1, LIN2 = 3, 4, 5
#: Half EDGE_RAD deadband on sensed floor pitch (`rocker.pitched`), rad.
HALF_EDGE_RAD = 0.5 * float(stride.EDGE_RAD)
#: The standing sole's pitch natural frequency, rad/s (`stride.FLAT_K`).
OMEGA_A = math.sqrt(float(stride.FLAT_K))
#: The robot's sit's ingress and its egress (`bind-funnel-transition-executors`): the Coulomb slide's regime
#: each way.
INGRESS, EGRESS = (kernel.transition(a, b, 'coulomb-slide')
                   for a, b in ((':bipedal-upright', ':ischial-seated'), (':ischial-seated', ':bipedal-upright')))
#: A pressing contact's load while the robot slides over it, of the robot's weight: sliding backward (deeper),
#: forward.
CAPS = np.array([INGRESS['normal-load-governor']['cap-fz-ratio'], EGRESS['normal-load-governor']['cap-fz-ratio']])
FIST_STATE_LEN = 14
#: The egress slide along the robot's way, m/s: forward off the seat through a rise's lean (`acts`).
EGRESS_M_S = float(EGRESS['tangent-velocity-attractor'][0])
#: The seated butt-scoot's clock, turns a minute (`xform-locomotion-seated-butt-scoot`): the robot's heels step in
#: turn at it.
ROW_BPM = float(kernel.said('xform-locomotion-seated-butt-scoot', 'bpm'))


ALONG_SL = slice(modal.ROT.start + 3 * stride.ALONG, modal.ROT.start + 3 * stride.ALONG + 3)


def _buffers(g):
    """(the step's edge's buffer, the fists' latch), laid at the first ask."""
    edge_buf, fists = g.get('_edge_buf'), g.get('fists')
    if edge_buf is None:
        edge_buf = g['_edge_buf'] = np.empty(2)
    if fists is None:
        fists = g['fists'] = np.zeros(FIST_STATE_LEN)
    return edge_buf, fists


def _asks(tw):
    """Whether the twist `tw` asks the robot to go."""
    return bool(tw) and ((tw[0] != 0.0 or tw[1] != 0.0 or tw[2] != 0.0) if len(tw) == 3 else any(float(v) != 0.0 for v in tw))


def _leg_slew(hip, sole, furn, not_dorsal):
    """(equinus window share, plantarflexion slew rad) for one leg from `hip` and `sole` 3-vectors."""
    dx, dy, dz = float(hip[0]) - float(sole[0]), float(hip[1]) - float(sole[1]), float(hip[2]) - float(sole[2])
    up = float(dy > seated.POPLITEAL) * not_dorsal
    if up <= 0.0:
        return 0.0, 0.0
    rho = math.sqrt(dx * dx + dy * dy + dz * dz) / LEG_M
    eq = furn * up * min(max((rho - RHO[0]) / (RHO[1] - RHO[0]), 0.0), 1.0)
    return eq, SLEW_LO + (SLEW_HI - SLEW_LO) * eq


def _settle_leg(settle, y, fr, k, st_k, slew_k):
    """Add ball-pivot angular and linear acceleration for standing leg `k` into `settle` (`ACHILLES_Q`)."""
    if st_k <= 0.0:
        return
    tilt, tilting, gnd = float(y[TILT0 + k]), float(y[TRATE0 + k]), float(fr[GROUND0 + k])
    ground = gnd * min(max((abs(gnd) - HALF_EDGE_RAD) / HALF_EDGE_RAD, 0.0), 1.0)
    flatten = st_k * (stride.FLAT_K * (slew_k - (tilt - ground)) + (CONTACT_K - OMEGA_A / ACHILLES_Q) * tilting)
    ct, st_sin = float(libm.cos(tilt)), float(libm.sin(tilt))
    arm = st_k * poise.HALF_M
    tang, cent = flatten + st_k * CONTACT_K * tilting, tilting * tilting
    r_al, r_up = arm * (tang * st_sin + cent * ct), arm * (tang * ct - cent * st_sin)
    settle[k, 0] = float(settle[k, 0]) + flatten * float(fr[ROT_LF])
    settle[k, 1] = float(settle[k, 1]) + flatten * float(fr[ROT_LF + 1])
    settle[k, 2] = float(settle[k, 2]) + flatten * float(fr[ROT_LF + 2])
    settle[k, LIN0] = float(settle[k, LIN0]) + r_al * float(fr[ROT_AL]) + r_up * float(fr[ROT_UP])
    settle[k, LIN1] = float(settle[k, LIN1]) + r_al * float(fr[ROT_AL + 1]) + r_up * float(fr[ROT_UP + 1])
    settle[k, LIN2] = float(settle[k, LIN2]) + r_al * float(fr[ROT_AL + 2]) + r_up * float(fr[ROT_UP + 2])


def _posture_leg(g, s, ask, posture, leg):
    """Shift open-chain ankle `ank` in plantarflexion by `slew_k` with `ACHILLES_Q` rate lead."""
    ank, active_k, eq_k, slew_k = leg
    if active_k <= 0.0:
        return
    add = active_k * slew_k
    if 'v' in s and 'M' in s and 'body' in g:
        kp, kd, _ = ask.get('open', (_OPEN['kp'], _OPEN['kd'], None))
        act_k = int(g['body'].act[ank])
        kd_q = math.sqrt(float(kp) * float(s['M'][act_k, act_k])) / ACHILLES_Q
        add = add + active_k * float(eq_k > 0.0) * ((float(kd) - kd_q) / max(float(kp), TINY)) * float(s['v'][act_k])
    val = float(posture[ank]) + add
    q_lo, q_hi = g.get('q_lo'), g.get('q_hi')
    posture[ank] = min(max(val, float(q_lo[ank])), float(q_hi[ank])) if q_lo is not None and q_hi is not None else val


def equinus_ankle(g, s, told, ask):
    """Drive the robot's talocrural plantarflexion slew (`SLEW_LO`..`SLEW_HI`) and Achilles elastic `ACHILLES_Q`
    over the upright equinus reach window (`RHO`), leaving supine and unborne stances untouched."""
    furn = float(told[FURN0]) + float(told[FURN1]) + float(told[FURN2])
    y = g.get('y')
    if furn <= 0.0 or y is None:
        return
    not_dorsal = 1.0 - float(float(told[DORSAL]) > 0.0)
    if not_dorsal <= 0.0:
        return
    hips, feet = s['hips'], s['feet']
    eq0, slew0 = _leg_slew(hips[0], feet[0]['sole'], furn, not_dorsal)
    eq1, slew1 = _leg_slew(hips[1], feet[1]['sole'], furn, not_dorsal)
    if not (eq0 > 0.0 or eq1 > 0.0):
        return
    settle, stance = ask.get('settle'), ask.get('stance', (False, False))
    st0, st1 = float(bool(stance[0])), float(bool(stance[1]))
    if settle is not None and (st0 > 0.0 or st1 > 0.0):
        unstriding, fr = 1.0 - float(ask.get('strides', 0.0)), g['fr']
        _settle_leg(settle, y, fr, 0, unstriding * st0 * float(eq0 > 0.0), slew0)
        _settle_leg(settle, y, fr, 1, unstriding * st1 * float(eq1 > 0.0), slew1)
    posture = ask.get('posture')
    if posture is not None and len(posture) > max(ANKLE_L, ANKLE_R):
        hang = ask.get('hang', (0.0, 0.0))
        _posture_leg(g, s, ask, posture, (ANKLE_L, (1.0 - st0) * (1.0 - float(hang[0])), eq0, slew0))
        _posture_leg(g, s, ask, posture, (ANKLE_R, (1.0 - st1) * (1.0 - float(hang[1])), eq1, slew1))


def asked(g, s, out, told, ask):
    """`ask` with the step's `edge` rolled onto the ball as each leg reaches, `slide` the robot's text's along
    the robot's way (world: the slide its contacts may take), `fz_cap`, what bears its told
    share of its weight, no less than its balance needs of it (`lever`), and `slid_cap`, a
    sliding contact's load's cap, that slide's regime's share (said, the cap stepped 260 -> 214 N on a seat
    feeling 190-270 and the lean struck), `hand_cap` what the robot's hands bear's, their told share - folded
    on the floor all of it, sat there (`g['sat']`) no more than its balance needs of them
    (`propped`) or their told share: `s` its sensed state (hips, feet, com, contacts), `out` the
    robot's latent's, `told` what bears it as told (`latent.MANIFOLDED`), the furniture's its shares
    between the robot's soles' and its hands' (`ortho`); and its fists kept on the seat they
    are told to bear on (`seated.kept`, `g['fists']` their latch)."""
    fr = g['fr']
    way, weight = fr[ALONG_SL], fr[modal.WEIGHT]
    edge_buf, fists = _buffers(g)
    e_in = ask['edge']
    edge_buf[0], edge_buf[1] = e_in[0], e_in[1]
    edge, ask['slide'], ask['fz_cap'], ask['hand_cap'], ask['slid_cap'] = g.get('capped', capped)(
        s['hips'], s['feet'][0]['sole'], s['feet'][1]['sole'], told, edge_buf, fr[modal.ROT],
        out[latent.SLID], weight, g['sat'], *g.get('leaned', leaned)(s, way, weight))
    ask['edge'] = (float(edge[0]), float(edge[1]))
    palmar = float(told[ortho.PALMAR])
    if palmar > 0.0 or float(fists[3]) != 0.0 or float(fists[10]) != 0.0 or float(fists[4]) != 0.0 or float(fists[11]) != 0.0:
        ask['posture'], g['fists'] = g.get('kept', seated.kept)(g['y'], fr, palmar, ask['posture'], s['q'], fists)
    equinus_ankle(g, s, told, ask)
    # something bearing the robot now off its soles (`borne`'s prop at impedance.PROP_ON), not its
    # support's latch: the way chosen takes a swing to its closed chains only lying on it (`chain.chained`)
    ask['propped'] = float(s.get('prop', (0.0,))[0]) >= impedance.PROP_ON
    # the twist told the robot (WASD) where no program plays: the closed chains' step carries its pelvis along
    # it, the robot's heels stepping in turn - the crawl take's knees alternate (r -0.63) - at the seated butt-scoot's
    # clock, the one in its swing free for the robot's posture to set back (held, one stroke stalled at 0.235 m, its
    # limbs at their range)
    tw = g.get('twist')
    told = g.get('played') is None and _asks(tw)
    now = g.get('t', 0.0)
    phase, last = g.get('_row', (0.0, now))
    phase = (phase + (now - last) * ROW_BPM / 60.0) % 1.0 if told else 0.0
    g['_row'] = (phase, now)
    # none told, the robot's text's slide over what bears it along its way (its egress) the
    # robot's sled's twist, driven only as far as its soles do not yet bear what its legs weigh
    # (`seated.RESTS`): the closed chains' step drives what it sits on at it - the upright step's slide frees
    # its friction alone, 1.2 cm in 5.2 s -; driven on the robot's low chair's bearing soles it pushed the robot off
    # its seat
    soles = (g['loads'][0] + (0.0 + g['loads'][1])) / weight     # numpy's sum of the two, in its order
    sl = ask['slide']
    slide_along = (float(sl[0]) * float(way[0]) + float(sl[1]) * float(way[1])) + float(sl[2]) * float(way[2])
    driven = slide_along * min(max(1.0 - soles / (2.0 * seated.RESTS), 0.0), 1.0)
    ask['twist'] = tuple(tw) if told else (driven, 0.0, 0.0)
    ask['free'] = (told and phase >= 0.5, told and phase < 0.5)
    return ask


def capped(hips, sole0, sole1, told, edge, rot, along, weight, sat, lever_, propped_):
    """(each sole's edge (2,), the slide the robot's contacts may take (world), fz_cap, hand_cap, slid_cap):
    `asked`'s arithmetic of its law's arrays alone - `lever_` and `propped_` what bears it must take of its
    weight -, numpy's, so compiled (`motion.laid`'s g['capped']): in numpy its ask's caps took 70 of `asked`'s
    100 us."""
    rho = np.linalg.norm(hips - np.stack([sole0, sole1]), axis=1) / LEG_M
    equinus = told[ortho.FURNITURE].sum() * np.clip((rho - RHO[0]) / (RHO[1] - RHO[0]), 0.0, 1.0)
    local, said = np.zeros(3), told.sum()
    local[stride.ALONG] = along
    told_cap = np.where(said > 0.0, weight * told[ortho.FURNITURE].sum() / np.maximum(said, TINY), np.inf)
    told_hand = np.where(said > 0.0, weight * told[ortho.PALMAR] / np.maximum(said, TINY), 0.0)
    braced = np.maximum(told_hand, propped_ * weight)
    # told to bear on its soles and its hands alone, the robot's hands bear what its balance needs of them (`propped`)
    # and no less than latches them as its support (PROP_ENGAGE), their told share at most: the whole of it, a loose
    # chair's seat bore 150 N of its fists with its centre of mass over its soles and tipped; its balance's alone,
    # its fists unloaded off the seat, its support let go and its capture point stepped it from its crouch
    alone = (told[ortho.FURNITURE].sum() <= 0.0) & (told[ortho.PALMAR] > 0.0)
    folded = np.where(rho.mean() < THIGH / LEG_M, sat * braced + (1.0 - sat) * weight * (told[ortho.PALMAR] > 0.0),
                      told_hand)
    return (np.clip(edge + equinus, -1.0, 1.0), blas.mm(rot.reshape(3, 3).T, local), np.maximum(told_cap, lever_ * weight),
            np.where(alone, np.minimum(told_hand, np.maximum(propped_, PROP_ENGAGE) * weight), folded),
            np.where(np.abs(along) > 0.0, np.where(along > 0.0, CAPS[1], CAPS[0]) * weight, np.inf))


def leaned(s, way, weight):
    """(`lever`, `propped`) of the robot's sensed state `s` along its `way`, of its `weight`: what bears the robot
    but its hands must take of it, its hands' share for its balance - in C on borne's contacts where the robot's
    law laid it (`tools.cores.borne.leaned`, `g['leaned']`)."""
    return lever(s, way, weight), propped(s, way)


def propped(s, way):
    """The share of the robot's weight its hands must take for its balance, by the lever's rule: its capture
    point along its `way` behind what else bears it - its seat's contacts (`borne`'s body patches and its told seat
    lying on the floor, `emancipation.lying`), else its soles' polygon's rear edge (ROOM[1] behind their middle,
    `lever`'s) - toward its hands' middle, the robot's pendulum's omega over that support's height; none with no
    hands. Off a seat onto its soles, its centre of mass 10-12 cm behind their middle and its hands told none,
    its capture point stepped the robot out of its crouch onto one sole (test_chair_seated). Folded on the
    floor the robot's hands took up to all of it as it sat too, carried it a millimetre over
    its seat and it bore 0 N; by the robot's centre of mass alone they let it roll back over the
    robot's buttocks onto the floor."""
    from machine.senses.borne import CARPAL
    seat = [c['p'] for c in s.get('contacts', ()) if c.get('patch', 0) < CARPAL]
    hands = [c['p'] for c in s.get('contacts', ()) if c.get('carpal')]
    if not len(hands):
        return 0.0
    middle = _middle(seat or [f['sole'] for f in s['feet']])
    at, palm = blas.mm(way, middle) - (0.0 if seat else ROOM[1]), blas.mm(way, _middle(hands))
    c, v = np.asarray(s['com'], float), np.asarray(s['vcom'], float)
    xi = c + v / np.sqrt(modal.G / max(float(c[1]) - float(middle[1]), ANKLE_H))
    return float(CLIP((at - blas.mm(way, xi)) / np.maximum(at - palm, 1e-3), 0.0, 1.0))


def lever(s, way, weight):
    """The share of the robot's weight the furniture bearing it off its soles must take for the
    robot's balance, by the lever's rule: its centre of mass along its `way` between its points'
    middle and the robot's soles' polygon's rear edge (ROOM[1] behind their middle), less what its hands
    bear (`borne.CARPAL`) of its `weight`; 0 with nothing borne, or its centre of mass over the
    robot's soles. Capped under it the step planned the robot's soles 20/19 N where 250 came and let it
    drop."""
    contacts = [c for c in s.get('contacts', ()) if not c.get('carpal')]
    hands = sum(max(float(c['f'][1]), 0.0) for c in s.get('contacts', ()) if c.get('carpal')) / weight
    if not len(contacts):
        return 0.0
    seat = blas.mm(way, _middle([c['p'] for c in contacts]))
    rear = blas.mm(way, _middle([f['sole'] for f in s['feet']])) - ROOM[1]
    gap = rear - seat
    need = np.where(gap > 0.0, CLIP((rear - blas.mm(way, np.asarray(s['com']))) / np.maximum(gap, TINY), 0.0, 1.0), 0.0)
    return np.maximum(need - hands, 0.0)


def _middle(points):
    """`points`' mean as numpy's `np.mean(points, axis=0)` takes it, without its layers: their sum a row at a time
    over their count - its wrappers were 4 us of each of the five a law pass seated."""
    return np.add.reduce(np.array(points), axis=0) / len(points)
