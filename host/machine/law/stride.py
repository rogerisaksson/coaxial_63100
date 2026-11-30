"""The robot's stride on its latent loop: when a limb swings, where its sole lands, how a sole rolls.

    phi_w = stride.swings(drive, turns, going)              # rad: how far round the robot's rhythm a limb swings
    stepping, way, sweep, phi, on, off, u, flying, swung = stride.beat(drive, psi, sway, lateral, turns, was, need, lead, split, begun, stood, phi_w, thrown)
    start = stride.first(need, still, rate, was, beyond, loads, phi, phi_w)    # rad: a step begun at once
    split = stride.split(split, support, turns, dt, start)   # rad: each limb's own shift
    hurry = stride.hurried(aside, om, u, swung, kp)                  # (2,), 1 unhurried
    cruise = stride.cruises(way, drive, turns, going, phi_w)    # the speed its drive makes of its steps
    meet = stride.meets(xi, c, flat, cruise, om, turns, wide)       # where each sole lands (2, 2)
    clear = stride.clears(u, flying, swung, high, tip, tipping, tilt, late)     # (3, 2), over the floor
    acc = stride.goes(meet, flat, shod, v, u, off, turns, kp, kd, phi_w)   # a striding sole's, along and across

Arrays in, arrays out and no branch (tests/test_ortho.py); `machine.law.modal` renders with it. The
robot's stride is its drive's: a limb swings SWING of a turn (SWING_FAST at its march's pace, `swings`),
about where its drive carries it on fastest, and stands the rest; how a sole rolls is
`machine.law.rocker`'s. From where the other's swing ends a limb stands over its ball, its heel rising,
the robot's ZMP in the other sole; it leaves as its own swing begins, or as its heel is up as far as a
woman's as its toes leave - its swing then from there to its landing. In the air a limb's lowest point is
held clear of the floor, its sole pitched as the robot's rock asks - the heel up behind it, the
toes up ahead -, and it goes to where it meets the robot's capture point.
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import libm
from machine.body import drives as _drives, gait
from machine.body.figure import TOE_M
from machine.law.poise import EARLY, HALF_M, TINY, clip

SEA_ROLL = float(_drives.track('left_ankle_roll') > 0.0)

#: The robot's stride's numbers, its build's (`[gait.stride]`: each with what it was found at,
#: Froude-similar on another leg, `machine.body.gait`).
_G = gait.table('stride')
#: A limb's place, the robot's way's frame: along, to its left, up; its limbs' mirrors, the first its left.
ALONG, LEFT, UP = 0, 1, 2
LIMBS = np.array([1.0, -1.0])
#: The robot's way as each sole was planted in, turned since: none.
UNTURNED = np.zeros(2)
#: No point told.
UNTOLD = np.zeros(2)
#: A unit of the robot's drive, a limb's place from its centre of mass along its way, m; of its
#: soles' rock, a sole's pitch, rad.
STRIDE_M, ROCK_RAD = _G['stride_m'], _G['rock_rad']
#: The robot's drive's amplitude over STIRS, it strides: a limb swings SWING of a turn at its walk's pace,
#: SWING_FAST at its march's (PACE_M_S to PACE_FAST_M_S of its drive, `swings`: the text's duty).
STIRS, SWING, SWING_FAST = _G['stirs'], _G['swing'], _G['swing_fast']
PACE_M_S, PACE_FAST_M_S = _G['pace_m_s'], _G['pace_fast_m_s']
PHI_W = np.pi * SWING
#: The robot's sway a quarter turn behind its drive, past BACK of it, it goes the other way.
BACK = _G['back']
#: The robot's going: its centre of mass asked no more than AHEAD_M_S faster or slower than its
#: soles have made of late.
AHEAD_M_S = _G['ahead_m_s']
#: A striding sole lands no further than REACH_M from the robot along its way, APART_M and more its own side
#: of the other; its spring stiffens till SOON_S before it is there. The sole is up over the first RISE_U of
#: its swing, comes down over the last FALL_U and is over its landing ARRIVE_U through it.
REACH_M, APART_M, SOON_S = _G['reach_m'], _G['apart_m'], _G['soon_s']
RISE_U, FALL_U, ARRIVE_U = _G['rise_u'], _G['fall_u'], _G['arrive_u']
#: And further on by LEADS of the robot's speed past its cruise, over omega.
LEADS = _G['leads']
#: And LAND_SHARE of the step's offset short of the robot's capture point along its going, the linear
#: inverted pendulum's step at its cruise: 1 the walk whose centre of mass passes over the sole it
#: lands.
LAND_SHARE = _G['land_share']
#: A sole not down past its swing reaches on down at REACH_M_S, for REACH_S at most.
REACH_M_S, REACH_S = _G['reach_m_s'], _G['reach_s']
#: A standing sole is turned about the edge it stands on, 1/s^2: flat, or over its ball as the stride has it.
FLAT_K = _G['flat_1_s2']
#: A standing sole's heel rises no further than HEEL_RAD, no faster than HEEL_RAD_S, as the robot's hip goes
#: ahead of it: its hip let DIP_M down from where it stood over a sole first. The sole is on its edge in full
#: from EDGE_RAD of pitch.
HEEL_RAD, HEEL_RAD_S, DIP_M, EDGE_RAD = np.radians(_G['heel_deg']), _G['heel_rad_s'], _G['dip_m'], _G['edge_rad']
#: A standing sole the stride has off folds its knee as its load leaves it, FOLD_RAD with none on it - its leg
#: that much shorter for its heel's rise, the robot's knees' row told.
FOLD_RAD = _G['fold_rad']
#: A swinging sole's pitch is the rock's: its heel HEEL_UP further up behind the robot, its toes as much less
#: up ahead.
HEEL_UP = _G['heel_up']


def swings(drive, turns, going):
    """How far round the robot's rhythm each limb swings, rad (PHI_W at its walk's pace): SWING of a turn up
    to PACE_M_S of its pace - its drive's, STRIDE_M 2/pi |drive| turns (its cruise before the swing's own
    sine), no further than AHEAD_M_S from its `going`, the speed its soles have made of late (`cruises`' band)
    -, SWING_FAST from PACE_FAST_M_S, between them in line (the text's duty, 1 - the share). A swing's
    accelerations go as one over its time squared: at 1.3 Hz on 0.40 the robot's hip passed its clamp 190-460
    times, at 1.25 Hz on 0.48 12, 1.42 m/s; its walk on 0.43 went 1.06 m/s for 1.19, on 0.46 fell stopping. By
    the robot's drive alone, marched 2 s out of a walk back its swings went long at 0.3 m/s, it stamped 2.1 of
    its weight stopping and fell; cut by its going or its centre's speed outright, their swing within a step
    flickered the share and its march's hip passed its clamp 70-127 times for 12."""
    pace = 2.0 / np.pi * STRIDE_M * np.abs(drive) * turns
    pace = clip(pace, np.abs(going) - AHEAD_M_S, np.abs(going) + AHEAD_M_S)
    return np.pi * (SWING + (SWING_FAST - SWING) * clip((pace - PACE_M_S) / (PACE_FAST_M_S - PACE_M_S), 0.0, 1.0))


def beat(drive, psi, sway, lateral, turns, was, need, lead, split, begun, stood, phi_w, thrown=0.0, lat=0.0):
    """The robot's stride of its drive and its sway: (whether it strides, 0 to 1, as far as its drive or
    `need` has it; its way, 1 or -1; each limb's place in its sweep, 1 its furthest on its way; its turn of
    it, 0 under the robot's going on; whether its rhythm has it off, from where the other's swing ended - or
    from where the other came down (`stood`, standing in the last FALL_U of a swing `was` while this limb
    stands at u 0) - to PHI_W past that place unless `stood` and unbegun (`was <= 0.5`, `need <= TINY`) past
    EARLY of its sweep, where `poise.stands` holds it down; and on from a swing begun till it stands, the
    other standing, its share held at 1 past its window and before it unless `thrown` (`begins`); whether its
    stride has it off; its swing's share done from `begun`, `lead` ahead (`hurried`); whether it swings; its
    rhythm's rate of that share, 1/s)."""
    stepping = np.maximum(clip(np.abs(drive) / STIRS, 0.0, 1.0), need)
    way = 1.0 - 2.0 * (libm.sin(lateral - psi) * np.copysign(1.0, sway) < -BACK)
    side = -LIMBS * np.copysign(1.0, drive) * way
    s = libm.sin(psi) * libm.cos(split) + libm.cos(psi) * libm.sin(split)
    c = libm.cos(psi) * libm.cos(split) - libm.sin(psi) * libm.sin(split)
    sweep, phi = side * s, libm.arctan2(side * s, side * c)
    u = clip((0.5 * (phi / phi_w + 1.0) - begun) / (1.0 - begun) + lead, 0.0, 1.0)
    window = (phi > phi_w - np.pi) * (phi < phi_w) * (1.0 - (stood > 0.5) * (was <= 0.5) * (need <= TINY) * (sweep > EARLY))
    side_hold = SEA_ROLL * (np.abs(drive) < 10.0 * STIRS) * (np.abs(lat) > 0.1 * STIRS) * stood * stood[::-1] * was * (phi > phi_w - np.pi - 0.5 * phi_w) * (phi <= phi_w - np.pi)
    came = np.maximum((stood * was * (u > 1.0 - FALL_U) * (u < 1.0))[::-1], side_hold) * (u <= 0.0)
    waits = was * (1.0 - stood) * stood[::-1]
    on = np.maximum(np.maximum(window * np.maximum(stood[::-1], 1.0 - stood), came), waits)
    u = np.maximum(u, waits * (1.0 - window) * (1.0 - (thrown > 0.0) * (0.5 * (phi / phi_w + 1.0) >= begun)))
    quiet = (np.abs(drive) <= TINY) * (np.abs(sway) <= TINY)
    off = np.maximum(stepping * (1.0 - quiet * (need <= 0.5)), was * (1.0 - quiet * (was <= 0.5))) * on * (1.0 - (lead > 0.0) * (u >= 1.0))
    return stepping, way, sweep, phi, on, off, u, off * (u > 0.0), 0.5 * turns / phi_w


def split(split, support, turns, dt, start=0.0):
    """Each limb's own shift of its place in the robot's rhythm a pass on, rad: relaxed to the nearest turn
    apart while its `support` holds, both turned `start` (`first`). Held - a throw, a flight, the robot's
    support asked none - each limb keeps its rhythm: a sole free of the floor behind the robot's centre turned
    to its swing's start, and one ahead done swinging held at its end for the floor, landed a run's leap with
    its limbs 1.86 rad off it; relaxed over a turn its steps overlapped, it left both soles 1.5 s on and fell
    (the player's run leap 0 of 9, 9 of 9 so; the gym's jog, hop and stand 0 of 9, 9 of 9; its walk, hop and
    stand 3 of 9, 5). The robot's whole rhythm is never turned to a landing: turned so, its stride left its
    sway behind and it fell."""
    held, gap = 1.0 - clip(support, 0.0, 1.0), split[0] - split[1]
    return split + start - (1.0 - held) * (0.5 * (gap - 2.0 * np.pi * np.round(gap / (2.0 * np.pi))) * LIMBS) * min(1.0, turns * dt / (2.0 * np.pi))


def first(need, still, rate, was, stood, drive, asked, lat, beyond, loads, phi, phi_w):
    """The rhythm's turn, rad, to the swing's start on a fresh `need` at rest or a sidestep's leading sole."""
    key = LIMBS * beyond[LEFT] - TINY * loads
    pick = 1.0 * (key > key[::-1]) + 1.0 * (key == key[::-1]) * (LIMBS > 0.0)
    fresh = still * (1.0 - clip(np.linalg.norm(rate) / TINY, 0.0, 1.0)) * (need > 0.5) * (np.max(was) < 0.5)
    side = (1.0 * (np.min(stood) > 0.5) * (np.max(was) < 0.5) * (np.abs(drive) < 0.5 * STIRS)
            * (np.abs(asked) > TINY) * (np.abs(asked) < 4.0 * STIRS) * (np.abs(lat) > 0.1 * STIRS))
    turn = -1.05 * phi_w - phi
    return (fresh * (pick @ np.mod(-phi_w - phi, 2.0 * np.pi))
            + (1.0 - fresh) * side * ((1.0 * (LIMBS * lat > 0.0)) @ (turn - 2.0 * np.pi * np.round(turn / (2.0 * np.pi)))))


def hurried(aside, om, u, rate, kp):
    """How many times its rhythm's `rate` (1/s) each swing's share `u` goes: 1, or as fast as lands it before
    the robot's capture point - `aside` m across past the soles that stood, its own side of them, growing as
    e^(omega t) - is a leg's reach (REACH_M) past them, in its spring's own time at the soonest (`kp`, 1/s^2:
    `goes`). Along the robot's way its capture point runs past them every step of a walk, and hurried swings
    from 10 s of its plain walk on; with no sole standing it read 1000 m, a swing slammed down 3 times its
    pace and the robot fell. A limb's stance let go, a turn reversed landed its swing 0.54 s on and the robot
    fell; its whole rhythm hurried for it turned its pelvis with it and spun it 1.9 rad."""
    due = libm.log(np.maximum(REACH_M / np.maximum(aside, TINY), 1.0)) / om
    return np.maximum(1.0, (1.0 - u) / (np.maximum(rate, TINY) * np.maximum(due, np.sqrt(6.0 / kp))))


def cruises(way, drive, turns, going, phi_w):
    """The speed the robot's drive makes of its steps - a step its sweep from landing to landing, two a turn
    -, no further than AHEAD_M_S from its `going`, the speed its soles have made of late: asked 0.48 m/s under
    a sway its soles refused, it leant to its toes' edge standing and went over them; damped to its going
    alone it never set out."""
    cruise = way * 2.0 / np.pi * STRIDE_M * np.abs(drive) * libm.sin(phi_w) * turns
    return clip(cruise, going - AHEAD_M_S, going + AHEAD_M_S)


def meets(xi, c, flat, cruise, om, turns, wide, across=0.0, reach=REACH_M, apart=APART_M, planted=UNTURNED,
          rest=UNTOLD, on=0.0):
    """Where each sole lands (2, 2: along, across): meeting the robot's capture point `xi`, a step's offset
    short of it along its `cruise` and the sole's own side of it by `wide` (`e^(omega t)` on lost 0.06 m/s a
    landing; half a step ahead went 0.2 m/s). Within `reach` of `c`, and `apart` (or `wide` sidestepping) its
    own side of the other sole `flat` as planted (`planted` rad the robot's way turned since, so an inside
    sole in a begun turn never lands under its centre). Told a point `rest` (`on`, framed as `xi`): where the capture
    point meets it as the other lands."""
    step_s = np.pi / np.maximum(turns, TINY)
    grown = libm.exp(om * step_s)
    led = LEADS * np.maximum((xi[ALONG] - c[ALONG]) - cruise / om, -0.04)
    s_ac = np.sign(across)
    led_lat = s_ac * clip(s_ac * (xi[LEFT] - c[LEFT]) - 1.35 * np.abs(across) / om, -0.052, 0.042)
    meet = xi - np.stack([LAND_SHARE * (cruise * step_s / (grown - 1.0)) - led + 0.0 * LIMBS,
                          -led_lat - LIMBS * wide / (grown + 1.0)], axis=1)
    told = np.stack([(xi[ALONG] + (xi[ALONG] - rest[ALONG]) / (grown - 1.0)) + 0.0 * LIMBS,
                     (xi[LEFT] + (xi[LEFT] - rest[LEFT]) / (grown - 1.0)) + LIMBS * (0.5 * wide) / (grown + 1.0)], axis=1)
    meet = meet + on * (told - meet)
    landed = c[ALONG] + clip(meet[:, ALONG] - c[ALONG], -reach, reach)
    side = flat[::-1, LEFT] + (flat[::-1, ALONG] - landed) * libm.tan(planted[::-1])
    thresh = 0.07 - 0.06 * SEA_ROLL * (1.0 - clip(np.abs(cruise) / 0.05, 0.0, 1.0))
    w_side = clip((np.abs(across) - thresh) / 0.03, 0.0, 1.0)
    span = apart + w_side * np.maximum(wide - apart, 0.0)
    return np.stack([landed, side + LIMBS * np.maximum(LIMBS * (meet[:, LEFT] - side), span / libm.cos(planted[::-1]))], axis=1)


def guarded(meet, over, flat, apart, planted=UNTURNED):
    """Each striding sole's target (2, 2: along, across) - from `flat` to its landing `meet` as far as it
    clears the floor (`over`) - held APART_M its own side of the other sole while their middles lie within a
    sole's length along the robot's way, `apart` past it: a track narrower than its soles are wide passes the
    standing sole, then closes. As it was where far enough off. The other sole's side as `meets` reads it, as
    it was planted: read on the robot's way turned on, it held a turn's inside sole 0.2 m inside the robot's
    centre after `meets` had let it land under the robot."""
    target, other = flat + (meet - flat) * over[:, None], flat[::-1]
    overlap = clip(1.0 - np.abs(flat[:, ALONG] - other[:, ALONG]) / (2.0 * HALF_M), 0.0, 1.0)
    floor = apart + (APART_M - apart) * overlap
    side = other[:, LEFT] + (other[:, ALONG] - target[:, ALONG]) * libm.tan(planted[::-1])
    held = LIMBS * np.maximum(floor / libm.cos(planted[::-1]) - LIMBS * (target[:, LEFT] - side), 0.0)
    return np.stack([target[:, ALONG], target[:, LEFT] + held], axis=1)


def ducked(duck, held, stance, stood, dt):
    """The robot's height's sidechain (a row's `ortho.DUCK`: depth m, attack s, release s): a touchdown
    latches it, the envelope rises at the attack's rate to full, the latch lets go and it falls on the
    release's time constant. ((latch, envelope) as `held` was, (the height's duck, its rate), m): none at a
    depth of 0."""
    depth, attack, release = duck
    latch0, env0 = held
    latch = np.maximum(latch0 * float(env0 < 1.0), np.maximum(stance - stood, 0.0).max())
    env = np.minimum(env0 + latch * dt / np.maximum(attack, dt)
                     - (1.0 - latch) * env0 * np.minimum(dt / np.maximum(release, dt), 1.0), 1.0)
    return np.array([latch, env]), -depth * np.array([env, (env - env0) / dt])


def clears(u, flying, swung, high, tip, tipping, tilt, late, land, hurry=1.0):
    """A swinging sole's middle over the floor the standing soles touch, m, its rate and its acceleration (3,
    2): its lowest point `high` clear. Up over the first RISE_U of its swing, down over the last FALL_U, held
    between, on a quintic - its acceleration naught as it leaves and as it lands: on a cubic a sole let go was
    asked 6 high / RISE_U^2, 34 m/s^2 up, in the pass its swing began, the robot's hip's torque leapt +24 ->
    -120 N m and its hip turned 100 -> -188 deg/s in 40 ms; on a sine's square, 2 cm at its top, it was 9 mm
    up three quarters through and touched the floor there at 0.45 m/s, 12 cm short of where it was going. And
    over what a sole's pitch brings its heel or its toes down by (`flying`, or the stride's `off`: the pass
    the robot's stance let it go on its toes, 7 cm up, its hover asked it down 41 m/s^2 for the swing to ask
    it up 34 the next): its heel by its pitch as asked (`tip`, `tipping`) - as it was, a sole let go under 265
    N turned up on its heel, 12 deg and rising; its toes by its pitch as it is (`tilt`), where further down:
    left with its heel 12 deg up as it was let go, it caught the floor with them half way through its swing -
    its toes' TOE_M of that over the rise (`eased`): let go on its ball they are bent on the floor, and asked
    TOE_M sin(tilt), 3 cm, up in the pass its stance ended, the sole was yanked to 1.2 m/s and its hip swung
    it at 124 N m. A sole's swing out and nothing under it (`late` s), it reaches on down: held at the floor's
    height, a sole 13 cm ahead of the robot bore nothing for 0.3 s past its swing and the robot went from 0.7
    to 1.05 m/s over the one behind it. Down over the last FALL_U to `land` over the floor, a tread's
    height."""
    on, by = clip(u / RISE_U, 0.0, 1.0), clip((1.0 - u) / FALL_U, 0.0, 1.0)
    eased = np.array([[on * on * on * (10.0 + on * (6.0 * on - 15.0)),
                       by * by * by * (10.0 + by * (6.0 * by - 15.0))],
                      [30.0 * on * on * (1.0 - on) * (1.0 - on) / RISE_U,
                       -30.0 * by * by * (1.0 - by) * (1.0 - by) / FALL_U],
                      [60.0 * on * (1.0 - on) * (1.0 - 2.0 * on) / (RISE_U * RISE_U),
                       60.0 * by * (1.0 - by) * (1.0 - 2.0 * by) / (FALL_U * FALL_U)]])
    rate, down, toes = swung * hurry, np.maximum(tip, tilt), TOE_M * eased[0, 0]
    return np.array([
        high * flying * eased[0, 0] * eased[0, 1] - REACH_M_S * late + land * flying * (1.0 - eased[0, 1])
        + flying * (HALF_M * np.maximum(-libm.sin(tip), 0.0) + (HALF_M + toes) * np.maximum(libm.sin(down), 0.0)),
        high * flying * (eased[1, 0] * eased[0, 1] + eased[0, 0] * eased[1, 1]) * rate - REACH_M_S * (late > 0.0)
        - land * flying * eased[1, 1] * rate
        + flying * (-HALF_M * (tip < 0.0) + (HALF_M + toes) * (tip > 0.0)) * libm.cos(tip) * tipping
        + flying * TOE_M * eased[1, 0] * rate * np.maximum(libm.sin(down), 0.0),
        high * flying * (eased[2, 0] * eased[0, 1] + eased[0, 0] * eased[2, 1]) * (swung * swung)
        - land * flying * eased[2, 1] * (swung * swung) + flying * TOE_M * eased[2, 0] * (swung * swung) * np.maximum(libm.sin(down), 0.0)])


def rising(u):
    """How far up its rise each swing is, 0 to 1 over the first RISE_U of it on `clears`' quintic: a swing's
    sole is asked its pitch (`impedance`, TIPPED) by so much. Asked in full as it left - its heel up HEEL_RAD and
    rising 4 rad/s against the rock's 17 deg - the ankle slammed it 500 rad/s^2, the sole flew up at 1.6 m/s, its
    knee folded 19 -> 58 deg in 0.1 s and the robot's hips swung it at 171 N m."""
    on = clip(u / RISE_U, 0.0, 1.0)
    return on * on * on * (10.0 + on * (6.0 * on - 15.0))


def eased(u, off):
    """How much of its tasks each sole in the air is asked, 0 to 1: one the robot's stride has `off` as far up
    its rise as it is (`rising`; let go on its toes before its swing, u is 0), one that is no swing - a
    leap's, a lifted one's - all of them: eased alike, a leap's soles were asked no pitch and no height in its
    flight, and the robot fell at its landing (8 of test_leap's 23); by `flying` alone, the pass a sole was
    let go asked it whole, 46 m/s^2."""
    return 1.0 - off + off * rising(u)


def flown(strode, off, stood, u, thrown, up):
    """Which sole's the robot's stride is with none standing (2,): the one further on its swing (`u`) - a sole
    bounced off the floor it landed on comes back first. `thrown` (0 to 1: the robot's support asked none, a
    throw and its flight), the one its stride had `off` as the other left the floor (`stood`, the pass
    before's stance) with its centre going `up` - it lands first -, kept while none stands (`strode`, the pass
    before's: one alone). By the swing's share alone the robot's stride aloft was the sole's it pushed off,
    its rhythm standing (u 1) as its leap left the floor: driven on and down 134 and 71 m/s^2, its knee
    straight in 50 ms, it touched first on its toes 0.21-0.27 m behind the robot - 22 mm of clearance, 0.08 s
    of air -, the swing that lands hung 0.10-0.13 m short of its landing. The robot's throws left the floor at
    0.91-1.29 m/s up, its support asked none; its soles' bounces at -0.98 to 0.22, asked or not."""
    lone, first = thrown * strode * (1.0 - strode[::-1]), thrown * up * off * (1.0 - stood) * stood[::-1]
    return lone + (1.0 - lone.max()) * (first + (1.0 - first.max()) * (u > u[::-1]))


def begins(begun, was, stood, stance, on, off, phi, phi_w, thrown):
    """Where each swing's share counts from (2,), kept while its rhythm has it `on`: its rhythm's share as it
    leaves the floor (`stood`, not in `stance`), or - `thrown`, the robot's support not whole: a leap and its
    landing - as it begins aloft before its window (`was` no swing: the other came down, `beat`), a leap's
    trailing sole's swing counted from where the other landed. A swing begun before its window is not past it
    (`beat`'s share held at 1): read so, a leap's push sole lifted 0.06 of a swing before its window went 0, 1
    and 0.06 of its share in three passes, asked on at 217 m/s^2. The robot's walk's own pre-swings keep that
    reading: without it its walk fell at 7.47 s."""
    starts = (stood + (1.0 - stood) * (1.0 - was) * ((thrown > 0.0) * (phi <= phi_w - np.pi))) * (1.0 - stance) * off
    return on * (begun + starts * (np.minimum(0.5 * (phi / phi_w + 1.0), 0.0) - begun))


def lates(phi, turns, stepping, phi_w):
    """How long past its swing each limb is, s, REACH_S at most."""
    return stepping * clip((phi - phi_w) / np.maximum(turns, TINY), 0.0, REACH_S)


def goes(meet, flat, shod, v, u, off, turns, kp, kd, phi_w):
    """A striding sole's acceleration along and across (2, 2), to where it lands (`meet`) from where it is
    (`flat`, its speed `shod`, the robot's own `v`): on a spring that stiffens as it nears - 6 over the time
    left squared, damped 4 over it -, no stiffer than the limb's own (`kp`, `kd`, an axis each): it is over
    its landing ARRIVE_U through its swing. The acceleration comes on over the swing's rise (`eased`): whole
    from the first pass - 6 over 0.31 s squared on 0.75 m, 46 m/s^2, a standing sole's weightless ask till it
    was let go - the robot's hip swung the leg at 130-170 N m, its walk 248 passes over its clamp; eased, 0,
    and its march's swing at 1.3 Hz, 0.31 s, landed under its centre and it fell - its march is at 1.1 Hz for
    it."""
    to_go = np.maximum((ARRIVE_U - u) * 2.0 * phi_w / np.maximum(turns, TINY), SOON_S)[:, None]
    return eased(u, off)[:, None] * (np.minimum(6.0 / (to_go * to_go), kp) * (meet - flat) - np.minimum(4.0 / to_go, kd) * (shod[:, :2] - v[:2]))
