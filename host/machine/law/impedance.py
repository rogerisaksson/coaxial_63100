"""The robot's modes' springs on its body: `latent.step`'s out rendered, the whole-body loop's ask.

    a = impedance.ask(out, y, fr, a)        # flat, `machine.law.modal`'s layouts; a pass

Arrays in, arrays out and no branch (tests/test_ortho.py). Each mode is a mass on a spring and a
damper to its reference: the sum's on the robot's whole mass, the difference's on a limb's, a turn's on
its trunk's; what the sum's springs ask is its centre of mass's acceleration, its ZMP in its
soles (`machine.law.poise`), up no harder than its legs throw it. A sole that does not
stand is sprung to the place the robot's modes give it from the soles that do - none standing, from its
centre of mass as it falls -, each axis on the difference's impedance: the drive's along, the width's
across, the lift's up; striding, it is the stride's (`machine.law.stride`), and aloft the swing that
lands first (`stride.flown`) strides on falling with it, the other hung (`swing.hung`). Hung plumb
under the robot, a leap's landing sole came down 5-8 cm ahead of it for a capture point 0.2-0.3 m on and
it fell a step later (its walk's leap 3 of 9, 9 so; the gym's walk, hop and stand 5, 9); both
soles striding aloft, the push leg behind it was thrown on (the run's leap 18 stumbles, the gym's jog,
hop and stand 0 of 9). The loop finds the torques and clips them to the drives (`machine.stack.wbc`,
`machine.stack.wrench`).
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.body import gait
from machine.senses import borne
from machine.law import landings, latent, placing, poise, rocker, rocking, softly, soled, stride, swing, vault
from machine.law.posed import posed
from machine.law.modal import ANKLE_H, AXIAL, AXIAL_M, BEGUN, BORNE, CALF, CLEAR_M, COM, COM_ACC, DRIVE, DT, DUCKING, EDGE, FLOOR, FOOTPRINT, G, GOING, GRIP, GROUND, HANDS, DIP, AIM, STRODE, HEELED, HIP, HIPS_BY, HOT, KNEE, LATERAL, LEAD, LET_GO, LIFT, LOAD, LOWEST, MASS, NEED, OUTSIDE, PITCH, PITCH_RAD, PLACED, PROP, RAISE, REACH0, REST_AT, REST_ON, RESTS, ROCK, ROT, SAGITTAL, SOLE, SOLE_ACC, SOLED, SPLIT, STANCE, STRIDES, SWINGS, TAKEN, TILT, TIPPED, TREAD, UNIT, VCOM, VHEAD, VSOLE, W0, WEIGHT, WIDTH, reading, shortened, under
from machine.law.poise import HALF_M, TINY
from machine.law.stride import ALONG, LEFT, LIMBS, UP
from machine.law.swing import BETWEEN, FREE_BY, HOT3

#: The robot's springs' numbers, its build's (`[gait.impedance]`: each with what it was found at,
#: `machine.body.gait`).
_G = gait.table('impedance')
#: A sole asked up leaves only while the robot sways as asked, within ON of its lateral shift and rate.
ON = (_G['on_shift'], _G['on_shift_1_s'])
#: The going: the soles' speed along the way, meaned over GOING_S.
GOING_S = _G['going_s']
#: The centre of mass is asked up no harder than this, m/s^2.
THROW_M_S2 = _G['throw_m_s2']
#: The height no lower than this for omega; a hip no lower over its ankle than this of its leg.
LOW_M, LOW_LEG = _G['low_m'], _G['low_leg']
FALLS = np.array([0.0, 0.0, -G])


#: Borne off the robot's soles this share of its weight, it is supported there wholly: its support
#: region spans where, its centre of mass asked of its springs, not let fall.
PROP_ON = _G['prop_on']
ACROSS_GAIN, DV2_REG, LIFT_CAP, DVH_REG = _G['across_gain'], _G['dv2_reg'], _G['lift_cap'], _G['dvh_reg']
REST_LAT_REACH_SHARE = _G['rest_lat_reach_share']


def ask(out, y, fr, a):
    """`a`, the loop's ask this pass: `out` (`latent.step`) rendered on the robot as it is sensed."""
    rot = fr[ROT].reshape(3, 3)
    stood, begun, was, thrown = a[STANCE].copy(), a[BEGUN].copy(), a[SWINGS].copy(), 1.0 - poise.clip(out[latent.HELD], 0.0, 1.0)
    z, zd, legs, turn, spun = reading(y, fr, stood)
    turns, sway, psi = out[latent.TURNS], out[latent.SWAY], out[latent.PSI]
    c, v, vh = blas.mm(rot, y[COM]), blas.mm(rot, y[VCOM]), blas.mm(rot, y[VHEAD])
    om = np.sqrt(G / np.maximum(c[UP] - fr[FLOOR], LOW_M))
    soles, shod = y[SOLE].reshape(2, 3), blas.mm(y[VSOLE].reshape(2, 3), rot.T)
    tilt = y[TILT]
    flat, xi = blas.mm(soles, rot.T)[:, :2], c[:2] + v[:2] / om
    low, high = poise.boxes(flat, a[EDGE], tilt)
    floors, rise = under(y, fr, stood)
    propped, prop = borne.latched(y, rot, a, fr[DT])
    ref, rate, acc = _told(out)
    up = LIMBS * ref[LIFT]
    still, beyond = _needed(out, y, a, xi, flat, sway, up, floors=floors, stood=stood, propped=propped, prop=prop)
    ref, rate, acc, placed = placing.led((ref, rate, acc), z, still * stood.min() * (1.0 - propped), (y, fr, a, rot, c, v, om))
    phi_w, lat0 = stride.swings(sway[DRIVE], turns, a[GOING]), ref[LATERAL] - sway[LATERAL] * libm.sin(psi[LATERAL])
    stepping, way, sweep, phi, at, on, off, u, flying, swung = stride.beat(
        sway[DRIVE], psi[DRIVE], sway[LATERAL], psi[LATERAL], turns,
        a[SWINGS], a[NEED], at=a[SOLED], lead=a[LEAD], split=a[SPLIT], begun=begun, stood=stood, phi_w=phi_w, thrown=thrown, lat=lat0)
    a[SWINGS], a[SPLIT] = off, stride.split(a[SPLIT], out[latent.HELD], turns, fr[DT], stride.first(a[NEED], still, out[latent.RATE], a[SWINGS], stood, sway[DRIVE], out[latent.ASKED][DRIVE], lat=lat0, beyond=beyond, loads=y[LOAD], phi=phi, phi_w=phi_w))
    driven, swung, kp, kd = _springs(out, fr[MASS], sway, om, swung, begun)
    hurry = _hurries(out, fr, a, (xi, c, flat), (on, u, flying, swung), beyond=beyond, still=still, stood=stood, om=om, kp=kp)
    limbs = np.maximum(stepping, off)     # as far as the stride or its own swing has it
    lat_dc = stepping * lat0
    cruise, across, rest = _resting(fr, rot, xi, turns, a[GOING], stride.cruises(way, sway[DRIVE], turns, a[GOING], phi_w), ACROSS_GAIN * lat_dc)
    ref, z, zd, dvh = _speeds(fr, (v, vh), (cruise, across), ref, rate, z, zd,
                              stood=stood, still=still, propped=propped, thrown=thrown, stepping=stepping)
    zdd = acc + kp * (ref - z) + kd * (rate - zd)
    hands, both = _placed(fr, zdd)
    swaying = (np.abs(ref[LATERAL] - lat_dc - z[LATERAL]) < ON[0]) & (np.abs(rate[LATERAL] - zd[LATERAL]) < ON[1])
    hips, long, short_h = _legs(y, fr, rot, ref, floors, propped)
    up = up + thrown * short_h / CLEAR_M
    a[TAKEN] = softly.taken(a[TAKEN], stood, phi, phi_w, turns, calf=fr[CALF], dt=fr[DT])
    at, zmp = poise.stands(poise.ignited(c[:2] + both[:2] / (om * om), xi, flat, om, (sweep, phi, phi_w, turns, stepping), stood, was, need=a[NEED], own=stride.ignites(sway[DRIVE], out[latent.ASKED][DRIVE], lat0, 1.0 * (out[latent.HELD] > 1.0)), spot=stride.on_spot(out[latent.ASKED][DRIVE])), xi, low, high, om, out[latent.HELD], up, swaying=swaying,
                               beat=(sweep, off, flying, 1.0 * (tilt - rocker.pitched(fr[GROUND]) >= stride.HEEL_RAD)),
                               bears=(y[LOAD], y[LOWEST] - floors, y[LOWEST] - fr[FLOOR], y[VCOM][1], y[PROP] * fr[WEIGHT]), at=at, prop=prop, driven=driven, placed=a[PLACED], taken=a[TAKEN])
    at, stance, grounded, aloft, upright = _held(at, a[LET_GO], propped)
    flew = swing.flew(thrown, grounded, v, y[LOWEST] - floors, shod)
    bears = (stance + TINY) / (stance.sum() + 2.0 * TINY)
    along, reach = _gripped(y, (om * om) * (c[:2] - zmp), c[UP] - fr[FLOOR], np.abs(v[ALONG]) / om, om * np.pi / np.maximum(turns, TINY))
    rolled = stride.rolls(sway[ROCK])
    cruise, _meet, top, land, adj, cleared, _apart, (lower, sinking) = landings.on_floor(y, fr, a, rot, c, flat, xi - np.array([(fr[TREAD] - fr[CALF]) * rolled * softly.TREAD_BACK_M, 0.0]), cruise=cruise, asked=out[latent.ASKED][DRIVE], om=om, turns=turns, wide=2.0 * fr[W0] * (1.0 + ref[WIDTH]), across=across, reach=reach, stood=stood, u=u, flying=flying, flown=flew, rest=rest, strides=1.0 - placed, share=stride.lands(rolled * (1.0 - fr[TREAD])))
    rock, reach_h = rocking.rocked(y, fr, a, rot, (ref, rate, acc), (soles, hips[:, ALONG], floors, long - lower), (off, u, np.maximum(stepping, placed)), stance=stance, dip=stride.dips(rolled))
    com = _risen(out, y, fr, a, (legs, (adj, sinking), hips, shod, floors, reach_h), (z, zd, ref, rate, acc, kp, kd), (stance, stood, bears, aloft, upright, grounded, propped),
                 v=v, along=along, dvh=dvh, short_h=short_h, flying=flying, sunk=softly.sinks(phi[0], turns, fr[CALF] * stepping * softly.TREAD_SINK_M))
    lift2, clear = _cleared(out, fr, a, (phi, turns, limbs, phi_w), (u, flying, off, swung), (rock[0], rock[1], tilt), (top, land),
                            hurry=hurry, propped=propped, aloft=aloft, short_h=short_h)
    free, frame = swing.free(y, fr, (rot, v, om, shod, floors, rise), (ref, rate, acc, kp, kd, hands), clear, stance, cruise,
                             grounded=grounded, propped=propped, leads=1.0 - placed)
    (free, went, strides, level), fell = swing.hung(free, (stride.goes(a[AIM].reshape(2, 2), flat, shod, v, u, off, turns * np.sqrt(hurry) / (1.0 - begun), kp=kp[FREE_BY][:2], kd=kd[FREE_BY][:2], phi_w=phi_w, below=poise.clip(-land / stride.DROP_M, 0.0, 1.0)), a[AIM].reshape(2, 2), flat, v, stride.eased(u, off)),
                                                    limbs * np.maximum(grounded, stride.flown(a[STRODE], off, stood, u, thrown, 1.0 * (v[UP] > 0.0))), flew, (lift2, y[LOWEST] - floors, shod), (kp, kd)), blas.mm((1.0 - grounded) * com, rot)
    a[SOLE_ACC] = ((1.0 - strides) * (blas.mm(free, frame) + blas.mm((1.0 - grounded * BETWEEN) * com, rot)) + strides * (fell + blas.mm(went, rot))).ravel()
    a[SOLE_ACC], a[RESTS] = swing.rested(a[SOLE_ACC], out, (grounded, aloft, strides), (kp, kd), (floors, y, shod, rot))
    a[TIPPED] = rocking.pitch_asked(y, fr, aloft * stride.eased(u, off), level, rocking.held(rock, cleared), (kp[ROCK], kd[ROCK]), bears)
    a[GOING] += fr[DT] / GOING_S * (blas.mm(y[VSOLE].reshape(2, 3), rot[ALONG]).mean() - a[GOING])
    a[SOLED], a[STANCE], a[COM_ACC], a[STRIDES], a[BORNE], a[BEGUN], a[DIP], a[STRODE] = at, stance, blas.mm(com, rot), stepping, propped, stride.begins(begun, was, stood, stance, on, off, phi, phi_w=phi_w, thrown=thrown), reach_h - (hips[:, UP] - floors), strides[:, 0]
    posed(out, y, fr, a, (z, ref, rate, acc, kp, kd), (turn, spun), up, folds=aloft * (1.0 - limbs) * (1.0 - placed), still=still)
    return a


def _needed(out, y, a, xi, flat, sway, up, *, floors, stood, propped, prop):
    """(how still the robot's rhythm is, 0 to 1, its capture point past the soles that stood): past its ZMP's margin in
    them it steps the robot (`a[NEED]`) while the rows hold the polygon - let go, a push stepped a sole at its end (0/497 N)."""
    still = 1.0 - poise.clip(blas.norm(sway) / TINY, 0.0, 1.0)
    out_of = poise.BIG * (1.0 - stood)[:, None]
    lifted = out_of * np.maximum(1.0 - still, np.maximum(a[SWINGS], np.maximum(up > poise.LIFT_EPS, y[LOWEST] - floors > 0.5 * CLEAR_M)))[:, None]
    lo, hi = poise.boxes(flat, 0.0 * a[EDGE], y[TILT])
    beyond = xi - poise.clip(xi, *poise.spanned((lo + out_of).min(axis=0), (hi - out_of).max(axis=0), prop))
    past = blas.norm(xi - poise.clip(xi, *poise.spanned((lo + lifted).min(axis=0), (hi - lifted).max(axis=0), prop)))
    a[NEED] = (1.0 - propped) * stood.max() * poise.clip(past / poise.MARGIN_M, 0.0, 1.0) * poise.clip(np.minimum(out[latent.HELD], out[latent.HELD_TO]), 0.0, 1.0)
    return still, beyond


def _held(at, let_go, propped):
    """(where each sole is in its step, a leg let go whole raised; the stance, less by degrees as a leg is let go; whether anything bears the robot;
    how far each sole is aloft; whether its soles alone bear it)."""
    at = np.where(let_go >= 1.0, soled.RAISED, at)
    stance = soled.bears(at) * (1.0 - let_go)
    grounded = np.maximum(stance.max(), propped)
    return at, stance, grounded, 1.0 - stance, stance.max() * (1.0 - propped)


def _hurries(out, fr, a, where, beat, *, beyond, still, stood, om, kp):
    """How far ahead of its rhythm each swing goes: as far as lands it before the robot's capture point is a reach across
    past the soles that stood, its own side of them - along the way too while its rhythm is still, no stride pacing its
    steps: landed from the run's held leap its capture point ran on at 1.6 m/s, a swing at the still rhythm's pace took
    0.40 s and the robot went over a sole's ball; told to stop, before it vaults a reach past one (`vault.vaulted`)."""
    (xi, c, flat), (on, u, flying, swung) = where, beat
    aside = stood.max() * np.maximum(np.maximum(LIMBS * beyond[LEFT], 0.0), still * np.abs(beyond[ALONG]))
    # past a lone standing sole's own side no swing reaches: never in a plain walk
    a[OUTSIDE] = blas.mm(stood * (stood.sum() < 1.5), np.maximum(LIMBS * beyond[LEFT], 0.0))
    hurry = 1.0 + flying * (stride.hurried(aside, om, u, swung, kp[FREE_BY][:2], vault.vaulted(xi, c, flat, stood, om, out[latent.ASKED][DRIVE])) - 1.0)
    a[LEAD] = on * (a[LEAD] + fr[DT] * swung * (hurry - 1.0))
    return hurry


def _speeds(fr, moving, told, ref, rate, z, zd, *, stood, still, propped, thrown, stepping):
    """(the modes' references, places and rates off the robot's speeds, its head's lag): `moving` its centre's and its
    head's, `told` its cruise and its speed across; its height lifted by what they leave of it over a still rhythm."""
    (v, vh), (cruise, across) = moving, told
    dv2 = libm.sq(v[ALONG] - cruise - HALF_M * rate[SAGITTAL]) + libm.sq(v[LEFT] - across - fr[W0] * rate[LATERAL])
    dvh = np.array([vh[ALONG] - v[ALONG] - HALF_M * PITCH_RAD * rate[PITCH], vh[LEFT] - v[LEFT], vh[UP] - v[UP]])
    dvh4 = libm.sq(dvh * dvh)
    # the robot's head's lag on its trunk's asked pitch is no speed of its centre's while something bears it;
    # thrown into a leap, horizontal head lag is gated while vertical head lift remains active.
    dvh = 0.5 * still * (1.0 - propped) * np.array([1.0 - thrown, 1.0 - thrown, 1.0]) * dvh * dvh4 / (dvh4 + DVH_REG)
    ref = ref + HOT[AXIAL] * stood.max() * still * poise.clip(0.5 * dv2 * (dv2 * dv2 / (dv2 * dv2 + DV2_REG)) / (G * AXIAL_M), 0.0, LIFT_CAP)
    z = z - propped * HOT[LATERAL] * z[LATERAL]
    zd = (zd + HOT[SAGITTAL] * ((v[ALONG] - cruise + dvh[0]) / HALF_M - zd[SAGITTAL])
          + np.maximum(stepping, propped) * HOT[LATERAL] * ((v[LEFT] - across) / fr[W0] - zd[LATERAL])
          + HOT[LATERAL] * (dvh[1] / fr[W0]))
    return ref, z, zd, dvh


def _risen(out, y, fr, a, limbs, modes, held, *, v, along, dvh, short_h, flying, sunk):
    """The robot's centre of mass's acceleration asked, m/s^2 (3,), `modes`' axial place and rate told its legs' in place:
    up as its height's spring asks of its standing legs' length: each leg's acceleration along itself, less what its going
    over it gives it, by how far over its ankle its hip is - its centre of mass less than its hips -; its heel asked up
    as holds its hip at the height it rises for (`vault.vaults`). A leg's length is read longer by what a told floor
    has it (`landings.on_floor`), and its rate and the hold's from how fast a flight down lowers it; `sunk` how far its step has the hip sink (`softly.sinks`)."""
    (legs, (adj, sinking), hips, shod, floors, reach_h), (z, zd, ref, rate, acc, kp, kd) = limbs, modes
    stance, stood, bears, aloft, upright, grounded, propped = held
    axial, (a[DUCKING], duck) = shortened((legs[0], legs[1] + adj, legs[2] + sinking), fr, stance), stride.ducked(out[latent.DUCKED], a[DUCKING], stance, stood, fr[DT])
    air = propped * aloft
    z += HOT[AXIAL] * (axial[0] - blas.mm(bears, air * np.maximum(y[LOWEST] - floors, 0.0)) / (AXIAL_M * fr[HIPS_BY]) - z[AXIAL])
    zd += HOT[AXIAL] * (axial[1] - (blas.mm(bears, air * shod[:, UP]) + stance.max() * dvh[2]) / (AXIAL_M * fr[HIPS_BY]) - zd[AXIAL])
    pressed = acc[AXIAL] + kp[AXIAL] * (ref[AXIAL] + duck[0] / AXIAL_M - short_h / (AXIAL_M * fr[HIPS_BY]) - z[AXIAL]) + kd[AXIAL] * (rate[AXIAL] + duck[1] / AXIAL_M - zd[AXIAL])
    pressed = pressed + (sunk[2] + kp[AXIAL] * sunk[0] + kd[AXIAL] * sunk[1]) / AXIAL_M
    risen = vault.vaults(legs, v, shod, along, propped, pressed, AXIAL_M, hips_by=fr[HIPS_BY], low=LOW_LEG * fr[REACH0], high=hips[:, UP] - floors, reach=reach_h, duck=(duck[0] - sunk[0], duck[1] - sunk[1] - sinking / fr[HIPS_BY]), heeled=a[HEELED],
                         striding=poise.clip(out[latent.HELD], 0.0, 1.0) * flying[::-1], asked=out[latent.ASKED][DRIVE], kp=kp[AXIAL], kd=kd[AXIAL], full=fr[REACH0] / libm.cos(0.5 * fr[KNEE]), dt=fr[DT], hold=out[latent.HELD])
    # borne off the robot's soles alone (propped, its floor sit's legs threw it back at 110-330 N), up as its
    # height asks
    lifted = upright * blas.mm(bears, risen) / fr[HIPS_BY] - (1.0 - upright) * AXIAL_M * pressed
    return grounded * np.array([along[0], along[1], poise.clip(lifted, -G, THROW_M_S2)]) + (1.0 - grounded) * FALLS


def _cleared(out, fr, a, rhythm, beat, pitch, floor, *, hurry, propped, aloft, short_h):
    """(how high each swing lifts, m, what it clears by): what a sole met (`machine.senses.touch`) the robot's swings clear,
    for a turn of its rhythm; borne off its soles, a sole off the floor is no swing: it hovers CLEAR_M over the floor
    under it - clearing what it met, sat with one sole lifted as the seat struck, that sole rose 16 cm and the robot fell."""
    (phi, turns, limbs, phi_w), (u, flying, off, swung), (tip, tipping, tilt), (top, land) = rhythm, beat, pitch, floor
    late = stride.lates(phi, turns, limbs, phi_w)
    a[RAISE] -= fr[DT] * turns / (2.0 * np.pi) * a[RAISE]
    lift2 = np.maximum(CLEAR_M * (1.0 + np.abs(out[latent.SWAY][LIFT])) + a[RAISE], top + 2.0 * CLEAR_M) * (1.0 - propped) + CLEAR_M * propped
    return lift2, aloft * (stride.clears(u, np.maximum(flying, off), swung, lift2, tip, tipping, tilt, late=late, land=land, hurry=hurry, tread=fr[TREAD])
                           + HOT3[ALONG][:, None] * short_h)


def _told(out):
    """The modes' references, rates and accelerations told, the lift's own rhythm off them: it is the stride's clearance,
    not a sole's place."""
    turns, beat = out[latent.TURNS], out[latent.PSI][LIFT]
    tone = out[latent.SWAY][LIFT] * np.array([libm.sin(beat), turns * libm.cos(beat), -turns * turns * libm.sin(beat)])
    return (out[part] - HOT[LIFT] * t for part, t in zip((latent.REF, latent.RATE, latent.ACC), tone))


def _placed(fr, zdd):
    """(the robot's limbs' places a unit of each of its modes, their sum's acceleration (2, 3)): its centre of mass's, the
    other way; its ZMP into its soles, and which of them stand, are read off it."""
    hands = HANDS * fr[UNIT][:, None, None]
    return hands, blas.einsum('nia,n->ia', hands, zdd).mean(axis=0)


def _legs(y, fr, rot, ref, floors, propped):
    """(each hip in the robot's way's frame, how long each leg is asked, how much higher, m, a prop bears the robot than its legs are asked so: it lifts
    its soles once the polygon is let go and eases its height's spring (`_risen`'s `pressed`) - down the soles bore 0.61 of the robot on the bed)."""
    hips = blas.mm(y[HIP].reshape(2, 3), rot.T)
    long = fr[REACH0] - AXIAL_M * fr[HIPS_BY] * np.maximum(ref[AXIAL], 0.0)
    return hips, long, propped * np.maximum((hips[:, UP] - floors).mean() - (ANKLE_H + long), 0.0)


def _gripped(y, along, high, lead, turn):
    """(the robot's acceleration `along` the floor, how far from the robot a sole may land, m): bounded by the least
    grip either sole feels (`y[GRIP].min()`, `situation.readings`) so a sole that just slid on ice holds the other's
    push and landing reach inside that friction cone - the reach no shorter than holds the robot's pace: its capture
    point `lead` m ahead and a step `turn` long (omega T), a sole pressed at its front holds the pace from
    tanh(turn / 2) of that lead less its half length inside its margin. Cut to the cone alone, a walk of 0.48 m/s that
    slid once on a slick patch landed each sole under its centre, its capture point 0.14 to 0.28 m ahead, ran to
    1.35 m/s and fell 1.4 m past the patch, on a floor that held."""
    grip = np.min(y[GRIP])
    along = along * np.minimum(1.0, grip * G / np.maximum(blas.norm(along), TINY))
    holds = lead * (1.0 - 2.0 / (libm.exp(turn) + 1.0)) - (poise.HALF_M - poise.MARGIN_M)
    return along, np.minimum(stride.REACH_M, np.maximum(grip * high, holds))


def _springs(out, mass, sway, om, swung, begun):
    """Drive share, freed swing pace, and mode springs per unit mass with held stride unheld."""
    driven = poise.clip(np.abs(sway[DRIVE]) / stride.STIRS, 0.0, 1.0)
    unheld = 1.0 * (out[latent.HELD] >= FOOTPRINT) * driven * HOT[SAGITTAL]
    kp, kd = out[latent.KS] / mass, out[latent.DS] / mass
    return driven, swung / (1.0 - begun), kp * (1.0 - unheld), np.maximum(kd, unheld * om)


def _resting(fr, rot, xi, turns, going, cruise, across):
    """The robot's `cruise` and `across`, and a point told it to come to rest over (`landings.meets`), its way's frame
    as `xi`: told, its cruise closes its capture point's gap to it in a step, no faster than its `going`'s own, and
    no speed aside - its rhythm's sway steps it there; along, its law held it 11 cm short without that cruise. Along
    the way the centre of mass is damped to the cruise, not to the soles' middle: damped to that it stopped between steps
    and each sole waited for its."""
    at = fr[REST_AT]
    rest = np.array([rot[ALONG][0] * at[0] + rot[ALONG][2] * at[1], rot[LEFT][0] * at[0] + rot[LEFT][2] * at[1]])
    rate = np.maximum(turns, TINY) / np.pi
    step_a = poise.clip(rest[ALONG] - xi[ALONG], -0.5 * stride.REACH_M, 0.5 * stride.REACH_M)
    closing = poise.clip(step_a * rate, going - stride.AHEAD_M_S, going + stride.AHEAD_M_S)
    lat_cap = REST_LAT_REACH_SHARE * stride.REACH_M
    closing_l = poise.clip(rest[LEFT] - xi[LEFT], -lat_cap, lat_cap) * rate
    return cruise + fr[REST_ON] * (closing - cruise), across + fr[REST_ON] * (closing_l - across), rest
