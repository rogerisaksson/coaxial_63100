"""A step placed from rest: one value for where it stands, its targets led by what is sensed.

    at = placing.stepped(at, begins, due, home, over=over, clear=clear, there=there, bears=bears, lost=lost)
    ref, rate, acc, placed = placing.led((ref, rate, acc), z, at_rest, (y, fr, a, rot, c, v, om))   # the pass's references, in `impedance.ask`

Arrays in, arrays out and no branch (tests/test_ortho_texts.py). The rhythm's walk has no step from rest up a riser: its
swing goes on its clock and its body at its pace. Here nothing goes by a clock. The step stands in one of six places (`a[PLACING]`)
and `stepped` alone moves it, on what the robot senses: its capture point over the sole that is to stand, the other clear of
all floor told on its way, over its landing, bearing. Each pass the targets are worked out from the soles as they lie and
the floor told (`modal.MAP_*`): the centre over the sole that stands, as high as both legs reach; the other's place. They are
said as the modes' references, so the law's own springs, its soles' polygon and its drives' bounds hold the step as they hold a
stand. Which sole stands is the step's word (`a[PLACED]`), not the pass's load. docs/findings/step_up.md has what it was read on.
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.body import gait
from machine.body.figure import ANKLE_H, BALL, SHANK, THIGH, TOE_M
from machine.law import treads
from machine.law.modal import (AXIAL, AXIAL_M, CARRIED, CLEAR_M, CLIMBS, COM, DRIVE, DT, H0, HIP, HIPS_BY, HOT, LANDS, LATERAL, LEDS, LIFT,
                               LOAD, LOWEST, MAP_ALONG, MAP_AT, MAP_N, MAP_RISE, MAP_WAY, NEED, PACES, PLACED, PLACING, ROCK, SAGITTAL,
                               SOLE, TILT, VCOM, VSOLE, W0, WIDTH, hip_from_ankle)
from machine.law.poise import BIG, EXTENT, HALF_M, MARGIN_M, TINY, clip
from machine.law.stride import ALONG, HEEL_UP, LEFT, ROCK_RAD, STRIDE_M, UP
from machine.moves.leap import MIDDLE, TOUCH_N

#: Where a step stands: none is placed; both soles stand; the centre goes over the sole that is to stand; the other rises; it is
#: carried; it comes down.
NONE, STANDS, LEANS, LIFTS, CARRIES, LOWERS = 0.0, 1.0, 2.0, 3.0, 4.0, 5.0
#: The step's numbers, its build's (`[gait.placing]`).
_G = gait.table('placing')
#: How far on of the other a sole is set, m, and on its own floor where the next tread is out of that; how far before a
#: flight a step begins; two soles apart by less, in height or along, are side by side.
STEP_M, SHORT_M, FROM_M, EVEN_M = _G['step_m'], _G['short_m'], _G['from_m'], _G['even_m']
#: How far a sole is carried over the highest floor on its way, how near its landing it is over it and how far under its tread
#: it is asked down, m; the share of a sole's box the capture point is in before that sole bears the robot alone; how far the centre's target
#: comes ahead of it at most, m.
CLEARS_M, NEAR_M, PRESS_M, HOLDS, LEADS_M = _G['clears_m'], _G['near_m'], _G['press_m'], _G['holds'], _G['leads_m']
#: How a target goes to its goal: at its pace at most, no quicker into it than its own, slowing to it: the centre's place (`_centred`); its height, then
#: the sole's along, aside, up, and its pitch - m/s and m/s^2, rad/s and rad/s^2.
CENTRE_M_S = _G['centre_m_s']
PACE = np.array([_G['rise_m_s'], _G['sole_m_s'], _G['aside_m_s'], _G['lift_m_s'], _G['level_rad_s']])
QUICK = np.array([_G['rise_m_s2'], _G['sole_m_s2'], _G['aside_m_s2'], _G['lift_m_s2'], _G['level_rad_s2']])
SLOW = np.array([_G['rests_m_s2'], _G['stays_m_s2'], _G['aside_m_s2'], _G['settles_m_s2'], _G['level_rad_s2']])
#: The share of a straight leg's length a leg is asked, and one whose sole is in the air behind its hip, its knee free to fold; how far
#: heel-up the sole left behind is let stand, rad.
STRAIGHT, FOLDED, LEFT_RAD = _G['straight'], _G['folded'], _G['left_rad']
#: How far an ankle is asked to turn, rad, of its range; how much of the clearance a sole that is carried may lose before it is lifted again.
ANKLE_RAD, KEEPS = _G['ankle_rad'], _G['keeps']
#: A target is home within this, m; a sole comes down onto its tread, and one said to stand that bears nothing is brought down to
#: it, this fast, m/s, and as soon, 1/s, till it bears so much, N.
HOME_M, TOUCH_M_S, CLOSES_1_S, GRAZES_N = _G['home_m'], _G['touch_m_s'], _G['closes_1_s'], _G['grazes_n']
LANDING = np.array([0.0, 0.0, 0.0, TOUCH_M_S, 0.0])
#: The modes a placed step says; one place as the floor's reader takes it.
MINE, UNIT1 = HOT[SAGITTAL] + HOT[LATERAL] + HOT[AXIAL] + HOT[DRIVE] + HOT[WIDTH] + HOT[LIFT] + HOT[ROCK], np.ones(1)


def stepped(at, begins, due, home, *, over, clear, there, bears, lost):
    """Where the step stands a pass on from `at` (each read 0 or 1): begun from a stand (`begins`), another step `due` or, none and the
    targets `home`, over; the centre `over` the sole that is to stand, the sole in the air `clear` of all floor on its way,
    `there` over its landing with the centre at rest over the sole that stands, `bears`; `lost` the robot has to catch itself, and the rhythm's own steps take it."""
    return (1.0 - lost) * ((at == NONE) * begins * STANDS
                           + (at == STANDS) * (STANDS + due * (LEANS - STANDS) - (1.0 - due) * home * STANDS)
                           + (at == LEANS) * (LEANS + over * (LIFTS - LEANS))
                           + (at == LIFTS) * (LIFTS + clear * (CARRIES - LIFTS))
                           + (at == CARRIES) * (CARRIES + there * (LOWERS - CARRIES) + (1.0 - there) * (1.0 - clear) * (LIFTS - CARRIES))
                           + (at == LOWERS) * (LOWERS + bears * (STANDS - LOWERS)))


def _paced(x, rate, goal, dt):
    """(the height and the sole's targets (5,) a pass on from `x`, their rates): each to its `goal` at its PACE, into it as QUICK, SLOW to it."""
    off = goal - x
    far = np.abs(off)
    wants = np.sign(off) * np.minimum(np.minimum(PACE, np.sqrt(2.0 * SLOW * far) + LANDING), far / dt)
    rate = rate + clip(wants - rate, -QUICK * dt, QUICK * dt)
    return x + rate * dt, rate


def _centred(x, rate, goal, leaves, *, at, alone, om, dt):
    """The same of the centre's place (2,), straight to its `goal`, as quick as the pendulum lets it: its ZMP no further back than HOLDS of the box of the
    sole it `leaves`, no further on than that of the one it goes to - x'' = omega^2 (r + how far it has come) into it, as much out of it. Asked 0.8
    m/s^2 from over a sole, the centre went on 0.2 m along and none across: the two soles bear what lies between them, no more. And the target
    waits for the centre where it is (`at`) while both bear, its pace none LEADS_M ahead of it: gone on without, along it came and across it lagged 8 cm,
    over neither sole. Over one sole `alone` the centre is on its way by what it goes with, and a target that waited there stopped it 4 cm short."""
    off = goal - x
    far = np.maximum(blas.norm(off), TINY)
    on = off / far
    room = HOLDS / np.maximum(np.max(np.abs(on) / EXTENT), TINY)
    waits = np.maximum(alone, clip(2.0 - 2.0 * blas.norm(x - at) / LEADS_M, 0.0, 1.0))
    turn = on * waits * np.minimum(np.minimum(CENTRE_M_S, om * np.sqrt(far * far + 2.0 * room * far)), far / dt) - rate
    come = np.where(blas.mm(turn, on) > 0.0, blas.norm(x - leaves), far)
    rate = rate + turn * np.minimum(om * om * (room + come) * dt / np.maximum(blas.norm(turn), TINY), 1.0)
    return x + rate * dt, rate


def closes(y, a):
    """What each standing sole's own acceleration is told besides (`modal.SETTLE`: its turn, its middle), for one a step placed says stands and that
    does not touch: down at TOUCH_M_S till it does. Held still a few mm over its tread the lower sole bore the robot, and the centre never came over
    it; pressed till it bore a touch's 16 N, those held the centre back off the sole it was to leave, 2 cm of the 2.2 it had."""
    down = (a[PLACED] > 0.0) * (y[LOAD] < GRAZES_N) * CLOSES_1_S * (-TOUCH_M_S - y[VSOLE].reshape(2, 3)[:, 1])
    return np.concatenate([np.zeros((2, 4)), down[:, None], np.zeros((2, 1))], axis=1).ravel()


def _landing(fr, wants, along, level, other):
    """(where the sole that goes lands, m along the floor told, whether a step is due, whether one is asked of a stand): on the next tread up past
    the `other` sole's (2,) within STEP_M of it, else SHORT_M on toward its riser; beside the other where no climb is asked (`wants`) or no
    riser is left, due as long as the two are not side by side. Asked before a flight near by, and of a stand with a riser between its soles: left
    so, the lower sole was drawn back along its tread and off its edge (findings/stairs.md)."""
    riser, places = treads.risers(fr[MAP_ALONG], fr[MAP_RISE], fr[MAP_N]), fr[MAP_ALONG][:-1]
    s = blas.mm(other, along)
    first = np.min(np.where(riser & (places > s), places, BIG))
    then = np.min(np.where(riser & (places > first + TINY), places, BIG))
    tread = np.minimum(first + HALF_M + 2.0 * MARGIN_M, then - HALF_M - TOE_M - MARGIN_M)
    short = np.maximum(np.minimum(s + SHORT_M, first - HALF_M - TOE_M - MARGIN_M), s)
    climbs = wants * (first < BIG)
    apart = np.maximum(np.abs(along[0] - along[1]), np.abs(level[0] - level[1])) > EVEN_M
    on = np.where(tread - s <= STEP_M, tread, short)
    between = np.max(1.0 * (riser & (places > np.minimum(along[0], along[1])) & (places < np.maximum(along[0], along[1]))))
    return s + climbs * (on - s), np.maximum(climbs, 1.0 * apart), np.maximum(climbs * (first - s < FROM_M), between)


def _reached(hip_s, s, up, share):
    """How high a hip `hip_s` along stands over a sole at `s`, `up` on that share of a straight leg (2,), m."""
    long = share * (THIGH + SHANK)
    return up + ANKLE_H + np.sqrt(np.maximum(long * long - libm.sq(hip_s - s + MIDDLE), TINY))


def _highest(hips, hip_s, along, level, aims, *, swung, stand, rests):
    """How high the centre goes over the floor told, m: as the robot stands (`stand`), no higher than either leg reaches - the sole in the air
    (`swung`) where it is asked and where it lands (`aims`: along, up of each), one left behind on its ball, its heel up LEFT_RAD -; both side by
    side at rest (`rests`), as the robot stands. `hips` how far each lies under the centre, m. Lowered only as its sole came down, a body carried
    0.2 m on over a level floor had its leg straight 1.5 cm over it, and the sole swung back and struck at 0.7 m/s."""
    (x, z), (land, tread) = aims
    s, up = along + swung * (x - along), level + swung * (z - level)
    behind = (1.0 - swung) * (hip_s - along > BALL)
    heel, flat = libm.sin(LEFT_RAD), 1.0 - libm.cos(LEFT_RAD)
    s, up = s + behind * (BALL * flat + ANKLE_H * heel), up + behind * (BALL * heel - ANKLE_H * flat)
    here = _reached(hip_s, s, up, STRAIGHT + swung * (hip_s > s) * (FOLDED - STRAIGHT))
    there = _reached(np.minimum(hip_s, land), land, tread, STRAIGHT) + BIG * (1.0 - swung)
    return stand - (1.0 - rests) * np.maximum(stand - np.min(np.minimum(here, there) + hips), 0.0)


def _pitch(leg):
    """How far heel-up the sole in the air has to be for its ankle to stay within its range, rad: `leg` its hip from its ankle (along, left, up). A
    sole behind the hips, a tread up, wants its shank further over it than the ankle turns; levelled there it stood 2.5 cm under its height for good."""
    long = blas.norm(leg)
    return np.maximum(libm.arctan2(leg[ALONG], leg[UP]) + libm.arccos(clip(long / (THIGH + SHANK), 0.0, 1.0)) - ANKLE_RAD, 0.0)


def _aims(p, goals, now):
    """Where the sole in the air is to go (4,: along, aside, up, pitch) in the step's place `now`: up where it is, then on, then down (`goals`: from, its
    landing, its own side, its height, over its way, its tread, its ankle's pitch). The sole leaves pitched as it stood, `p` - levelled on its toes, that pushed the
    robot off -, levels as it is carried and comes on down past the tread told till it bears."""
    stays, land, aside, up, over, tread, pitch = goals
    return np.array([np.where(now >= CARRIES, land, stays), aside, np.where(now == LOWERS, np.minimum(tread, up) - PRESS_M, over + CLEARS_M),
                     np.where(now == LIFTS, np.maximum(p, pitch), pitch)])


def _modes(z, at, leds, rates, gains, *, side, aloft, w0, hips_by):
    """(the modes that put the centre at `leds`' first three and the sole in the air's middle at the rest from where the soles lie, `at`; their rates):
    the pendulum's sums by how far the centre is off, the limbs' differences by where that leaves the sole; and their rates' own (`gains`)."""
    (c_s, c_l, c_h, v_s, v_l), (mean_s, mean_l, lift) = at
    s, l, h, x, w, _z, p = leds
    ds, dl, dh, dx, dw, dz, dp = rates
    sag, lat = (s - mean_s) / HALF_M, (l - mean_l) / w0
    tall, rock = AXIAL_M * hips_by, ROCK_RAD * (1.0 + HEEL_UP * np.sign(p))
    ref = (HOT[SAGITTAL] * sag + HOT[LATERAL] * lat + HOT[AXIAL] * (z[AXIAL] + (c_h - h) / tall)
           + HOT[DRIVE] * (z[DRIVE] - aloft * (z[DRIVE] + side * (x - c_s + HALF_M * sag) / STRIDE_M))
           + HOT[WIDTH] * (z[WIDTH] + aloft * (side * (w - c_l) / w0 + side * lat - 1.0 - z[WIDTH]))
           + aloft * side * (HOT[LIFT] * lift / CLEAR_M + HOT[ROCK] * p / rock))
    rate = (HOT[SAGITTAL] * ds / HALF_M + HOT[LATERAL] * dl / w0 - HOT[AXIAL] * dh / tall
            - aloft * side * HOT[DRIVE] * (dx - v_s + ds) / STRIDE_M + aloft * side * HOT[WIDTH] * ((dw - v_l) / w0 + dl / w0)
            + aloft * side * (HOT[LIFT] * dz / CLEAR_M + HOT[ROCK] * dp / rock))
    gs, gl, gh, gx, gw, gz, gp = gains
    acc = (HOT[SAGITTAL] * gs / HALF_M + HOT[LATERAL] * gl / w0 - HOT[AXIAL] * gh / tall
           - aloft * side * HOT[DRIVE] * (gx + gs) / STRIDE_M + aloft * side * HOT[WIDTH] * (gw + gl) / w0
           + aloft * side * (HOT[LIFT] * gz / CLEAR_M + HOT[ROCK] * gp / rock))
    return ref, rate, acc


def led(said, z, at_rest, sensed):
    """(the modes' references, rates and accelerations this pass, whether a step is placed): those `said` where none is, `z` the modes as they are, `at_rest` whether the robot stands on both soles with its rhythm still and nothing else bearing it; `sensed` `impedance.ask`'s own. The
    step's place, its targets, its landing and what it says of each sole kept in `a`."""
    y, fr, a, rot, c, v, om = sensed
    told, rises, n, way, dt = fr[MAP_ALONG], fr[MAP_RISE], fr[MAP_N], fr[MAP_WAY], fr[DT]
    start = blas.mm(fr[MAP_AT], way)
    soles, hips = y[SOLE].reshape(2, 3), y[HIP].reshape(2, 3)
    along, across = blas.mm(soles[:, [0, 2]], way) - start, blas.mm(soles, rot[LEFT])
    c_s, v_s, hip_s = blas.mm(y[COM][[0, 2]], way) - start, blas.mm(y[VCOM][[0, 2]], way), blas.mm(hips[:, [0, 2]], way) - start
    level, at = treads.floor_at(told, rises, n, along), a[PLACING]
    # the sole that goes next is the lower one, on one level the one behind; kept from where the centre leans on
    right = (level[1] < level[0] - EVEN_M) | ((np.abs(level[1] - level[0]) <= EVEN_M) & (along[1] <= along[0]))
    k = np.where(at <= STANDS, 1.0 * right, a[CARRIED])
    own, other, side = np.array([1.0 - k, k]), np.array([k, 1.0 - k]), 1.0 - 2.0 * k
    lands, due, near = _landing(fr, fr[CLIMBS], along, level, other)
    land = np.where(at <= LEANS, lands, a[LANDS])
    tread, high = treads.floor_at(told, rises, n, land * UNIT1)[0], treads.highest(told, rises, n, np.minimum(blas.mm(own, along), land) - HALF_M, np.maximum(blas.mm(own, along), land) + HALF_M + TOE_M)
    # heights are the floor told's own, read from the sole that stands
    base = blas.mm(other, y[LOWEST] - level)
    c_h, low, o_s, o_l = y[COM][1] - base, blas.mm(own, y[LOWEST]) - base, blas.mm(other, along), blas.mm(other, across)
    stand, mean_s, mean_l = blas.mm(other, level) + fr[H0], 0.5 * along.sum(), 0.5 * across.sum()
    off = np.maximum(np.maximum(np.abs(c_s - mean_s), np.abs(c[LEFT] - mean_l)), np.abs(c_h - stand))
    rest = np.array([o_s, o_l])
    over = 1.0 * (np.max(np.abs(np.array([c_s + v_s / om, c[LEFT] + v[LEFT] / om]) - rest) / EXTENT) < HOLDS)
    now = stepped(at, near * at_rest, due, 1.0 * (off < HOME_M), over=over, clear=1.0 * (low > high + (0.5 - KEEPS * (at == CARRIES)) * CLEARS_M),
                  there=over * (np.abs(blas.mm(own, along) - land) < NEAR_M),
                  bears=1.0 * ((blas.mm(own, y[LOAD]) >= TOUCH_N) & (low < tread + CLEAR_M)), lost=1.0 * (a[NEED] >= 1.0))
    placed, aloft, rests = 1.0 * (now > NONE), 1.0 * (now >= LIFTS), (now == STANDS) * (1.0 - due)
    # each target from where it was kept, or from where the robot is, and still, as its part of the step begins
    lies = np.array([c_s, c[LEFT], c_h, blas.mm(own, along), blas.mm(own, across), low, blas.mm(own, y[TILT])])
    kept = np.where(np.arange(7.0) < 3.0, at > NONE, at >= LIFTS)
    was, paces = np.where(kept, a[LEDS], lies), np.where(kept, a[PACES], 0.0)
    centre, going = _centred(was[:2], paces[:2], rest + rests * (np.array([mean_s, mean_l]) - rest),
                             np.array([blas.mm(own, along), blas.mm(own, across)]), at=np.array([c_s, c[LEFT]]), alone=aloft, om=om, dt=dt)
    aims = _aims(was[6], (was[3], land, o_l + side * 2.0 * fr[W0], was[5], high, tread, _pitch(blas.mm(own, hip_from_ankle(y, rot)))), now)
    top = _highest(y[COM][1] - hips[:, 1], hip_s, along, level, ((was[3], was[5]), (land, tread)), swung=aloft * own, stand=stand, rests=rests)
    others, their = _paced(was[2:], paces[2:], np.concatenate([np.array([top]), aims]), dt)
    moves = np.where(np.arange(7.0) < 3.0, placed, aloft)
    leds, paces = was + moves * (np.concatenate([centre, others]) - was), moves * np.concatenate([going, their])
    mine = _modes(z, ((c_s, c[LEFT], c_h, v_s, v[LEFT]), (mean_s, mean_l, leds[5] + blas.mm(own, soles[:, 1] - y[LOWEST]) - blas.mm(other, level))),
                  leds, paces, (paces - np.where(kept, a[PACES], 0.0)) / dt, side=side, aloft=aloft, w0=fr[W0], hips_by=fr[HIPS_BY])
    a[PLACING], a[CARRIED], a[LANDS], a[LEDS], a[PACES], a[PLACED] = now, k, land, leds, paces, placed * (1.0 - 2.0 * aloft * own)
    ours = placed * MINE > 0.5
    return (*(np.where(ours, own_, else_) for own_, else_ in zip(mine, said)), placed)
