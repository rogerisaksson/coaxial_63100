"""Where each striding sole of the robot's lands, and how its swing passes the sole that stands.

    meet = landings.meets(xi, c, flat, cruise, om, turns, wide)     # where each sole lands (2, 2: along, across)
    aim = landings.guarded(meet, over, flat, apart, planted)        # its target this pass, held off the other sole
    cruise, meet, top, land, adj, over, apart, lowered = landings.on_floor(y, fr, a, ..)     # on the floor told the robot, the loop's

Arrays in, arrays out and no branch (tests/test_ortho.py); the stride's numbers and its swing are `machine.law.stride`'s.
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.body import gait
from machine.law import treads
from machine.law.modal import AIM, CELL, CLEAR_M, COM, FLOOR, LOWEST, MAP_ALONG, MAP_AT, MAP_N, MAP_RISE, MAP_WAY, MEET, PLANTED, REST_ON, SOLE, VCOM, W0
from machine.law.poise import HALF_M, TINY, clip
from machine.law.stride import (ALONG, APART_M, LAT_LEAD_K, LAT_LED_HI_M, LAT_LED_LO_M, LEADS, LED_MIN_M, LEFT, LIMBS,
                                REACH_M, SEA_ROLL, SIDE_CRUISE_M_S, SIDE_RAMP_M_S, SIDE_SEA_M_S, SIDE_THRESH_M_S, STRIDE_M, UNTOLD, UNTURNED, on_spot)

#: How far its own side of the capture point a sole lands at least as the robot turns on the spot, a share of how far
#: the other sole stands the other side: that one held off further out by this one's place (APART_M), this one lands as far out.
#: Else each step pushed the robot on to the same side: turned on the spot from a sway of 0.05 m/s it went 0.7 m aside in 5 s.
#: On its way the robot's steps widen on it instead, each further out than the last: a crouched walk fell.
EVENS = gait.table('stride')['evens']
#: How far the robot's way has turned under a planted sole, rad, for the robot to be turning on the spot: a stand's and a
#: stop's steps, told no drive either, are not a turn's.
TURNING_RAD = 0.05


#: How far on of where it is each sole is held (`guarded`), along and across: nowhere - no riser on its way.
UNHELD = np.zeros((2, 2))


def meets(xi, c, flat, cruise, om, turns, wide, *, across=0.0, reach=REACH_M, apart=APART_M, planted=UNTURNED,
          rest=UNTOLD, on=0.0, spot=1.0, share=1.0):
    """Where each sole lands (2, 2: along, across): meeting the robot's capture point `xi`, a step's offset
    (its `share`, `stride.lands`) short of it along its `cruise` and the sole's own side of it by `wide` (`e^(omega t)` on lost 0.06 m/s a
    landing; half a step ahead went 0.2 m/s), or, turning on the `spot`, as far as the other sole was held off
    (EVENS). Within `reach` of `c`, and `apart` (or `wide` sidestepping) its own side of the other sole `flat` as
    planted (`planted` rad the robot's way turned since, so an inside sole in a begun turn never lands under its
    centre). Told a point `rest` (`on`, framed as `xi`): where the capture
    point meets it as the other lands."""
    step_s = np.pi / np.maximum(turns, TINY)
    grown = libm.exp(om * step_s)
    led = LEADS * np.maximum((xi[ALONG] - c[ALONG]) - cruise / om, -LED_MIN_M)
    s_ac = np.sign(across)
    led_lat = s_ac * clip(s_ac * (xi[LEFT] - c[LEFT]) - LAT_LEAD_K * np.abs(across) / om, -LAT_LED_LO_M, LAT_LED_HI_M)
    thresh = SIDE_THRESH_M_S - SIDE_SEA_M_S * SEA_ROLL * (1.0 - clip(np.abs(cruise) / SIDE_CRUISE_M_S, 0.0, 1.0))
    w_side = (1.0 - on) * clip((np.abs(across) - thresh) / SIDE_RAMP_M_S, 0.0, 1.0)
    off = np.maximum(wide / (grown + 1.0), EVENS * spot * (1.0 - w_side) * (LIMBS[::-1] * (flat[::-1, LEFT] - xi[LEFT])))
    meet = xi - np.stack([share * (cruise * step_s / (grown - 1.0)) - led + 0.0 * LIMBS,
                          -led_lat - LIMBS * off], axis=1)
    wide_lo, wide_hi, half_reach = (0.5 * wide) / (grown + 1.0), wide / (grown - 1.0), 0.5 * reach
    told_a = (xi[ALONG] + clip(xi[ALONG] - rest[ALONG], -half_reach, half_reach) / (grown - 1.0)) + 0.0 * LIMBS
    told_l = c[LEFT] + clip((xi[LEFT] + LIMBS * clip((LIMBS * (xi[LEFT] - rest[LEFT])) / (grown - 1.0) + wide_lo,
                                                     wide_lo, wide_hi)) - c[LEFT], -reach, reach)
    told = np.stack([told_a, told_l], axis=1)
    meet = meet + on * (told - meet)
    landed = c[ALONG] + clip(meet[:, ALONG] - c[ALONG], -reach, reach)
    side = flat[::-1, LEFT] + (flat[::-1, ALONG] - landed) * libm.tan(planted[::-1])
    span = apart + w_side * np.maximum(wide - apart, 0.0)
    return np.stack([landed, side + LIMBS * np.maximum(LIMBS * (meet[:, LEFT] - side), span / libm.cos(planted[::-1]))], axis=1)


def guarded(meet, over, flat, apart, planted=UNTURNED, hold=UNHELD):
    """Each striding sole's target (2, 2: along, across) - from `flat`, or as far `hold` on as a riser on its way
    lets it (`treads.brinks`), to its landing `meet` as far as it clears the floor (`over`) - held APART_M its own side of the other sole while their middles lie within a
    sole's length along the robot's way, `apart` past it: a track narrower than its soles are wide passes the
    standing sole, then closes. As it was where far enough off. The other sole's side as `meets` reads it, as
    it was planted: read on the robot's way turned on, it held a turn's inside sole 0.2 m inside the robot's
    centre after `meets` had let it land under the robot."""
    target, other = (flat + hold * (1.0 - over[:, None])) + (meet - flat) * over[:, None], flat[::-1]
    overlap = clip(1.0 - np.abs(flat[:, ALONG] - other[:, ALONG]) / (2.0 * HALF_M), 0.0, 1.0)
    floor = apart + (APART_M - apart) * overlap
    side = other[:, LEFT] + (other[:, ALONG] - target[:, ALONG]) * libm.tan(planted[::-1])
    held = LIMBS * np.maximum(floor / libm.cos(planted[::-1]) - LIMBS * (target[:, LEFT] - side), 0.0)
    return np.stack([target[:, ALONG], target[:, LEFT] + held], axis=1)


def on_floor(y, fr, a, rot, c, flat, xi, *, cruise, asked, om, turns, wide, across, reach, stood, u, flying, flown, rest, strides=1.0, share=1.0):
    """Where each sole lands on a floor told the robot (`treads.footholds`, its frame's map): (its
    cruise no faster than a tread a step, each landing (2, 2) its way's frame, the highest floor
    between each sole and its landing, m, the landing's floor over the felt one, m, and what each
    leg's length is read longer by, m: the floor under its sole over the lower of the floor's means a stride
    behind and a stride ahead of the robot's centre - up a flight the one behind, so its height climbs as its centre
    crosses a tread, the leg on it from bent to its stance's; down a flight the one ahead, so the leg that stands
    above folds as the other swings over the edge, a human's controlled lowering: counted from behind alone the
    hips stayed 0.83 m over the top floor, the swinging leg went straight 0.14 m over its tread and the robot fell
    onto it at 0.95 m/s, 3.7 of its weight; how far each sole's lowest point is over that highest floor, 0 to 1
    over CLEAR_M, 1 with no riser up on its way and whole where its way only goes down: a swing goes on only as it clears it, up first as the mocap's
    foot, and is asked its sole's pitch only as far - `impedance.ask`). A sole's tread
    is picked by where it will touch down - its natural landing carried the cruise over the
    swing's time left (`u`, `flying`): `meets` is exact at touchdown and sits at the stance sole
    at lift-off - and kept in `a[CELL]` as it swings. Nothing told, the landings as `meets`
    has them, cleared, and the apart they lie at (none thrown aloft, `flown`: no sole stands to lie apart of), and what of
    that reading is the floor's fall ahead with how fast it grows (2, 2: m, m/s), none on a floor that never falls:
    `impedance.ask` takes the first off the length a standing sole's heel rises for, or the level walk's vault asks the
    hip back up 10.3 m/s^2, and counts the leg's rate from the second - the centre's speed along the way times the floor's
    fall over the stride ahead -, or the height's spring (7.4 rad/s, critically damped) held the hips against the very
    rate asked, 0.27 s and 9 cm behind the lowering; a point `rest`
    told the robot to come to rest over landed on (`meets`); what felled the robot: findings/stairs.md.
    The robot's `cruise` is its own while its drive is `asked` and none once that is let go (`latent.ASKED`): a stop's first step, planned on the march's cruise still
    running down, landed 1 cm ahead of its centre and 23 cm short of its capture point (0.82 m/s), it ran on to 1.24 and the next step braked it
    at 3.48 of its weight; on `stride.cruises` of none, floored at its going less AHEAD_M_S, the stop's steps kept 2-5 cm of a walk's offset short of its
    capture point; on the ask alone its march's first steps, placed for a pace it had not reached, fell it at 4.1 s on the 143 N m/rad leaf; on
    the lesser of the two, rhythm.modulated's re-asking of the drive every pass of a turn moved the landings through it and the turn's stop fell (1040 turns 9/9 -> 8/9, the
    143 leaf's -> 6/9)."""
    way, told, start = fr[MAP_WAY], fr[MAP_N], blas.mm(fr[MAP_AT], fr[MAP_WAY])
    cruise = cruise * (np.abs(asked) > TINY)
    spot = on_spot(asked) * np.minimum(np.abs(fr[PLANTED]).max() / TURNING_RAD, 1.0)
    xz = np.stack([rot[ALONG][[0, 2]], rot[LEFT][[0, 2]]])
    s_now, s_com = blas.mm(y[SOLE].reshape(2, 3)[:, [0, 2]], way) - start, blas.mm(y[COM][[0, 2]], way) - start
    hold = np.where(stood > 0.5, -1.0, a[CELL])
    # the told floor over the felt one, anchored under the standing soles: anchored at the telling,
    # its observer's height drifted 1.2 cm/s on the landing and each swing was driven under the floor
    under_now = treads.floor_at(fr[MAP_ALONG], fr[MAP_RISE], told, s_now)
    gap = -blas.mm((stood + TINY) / (stood.sum() + 2.0 * TINY), under_now)
    step_s = np.pi / np.maximum(turns, TINY)
    left_s = step_s * (1.0 - u * flying)
    apart = APART_M * np.minimum(wide / (2.0 * fr[W0]), 1.0) * (1.0 - flown)
    meet = meets(xi, c, flat, cruise, om, turns, wide, across=across, reach=reach, apart=apart, planted=fr[PLANTED], rest=rest, on=fr[REST_ON], spot=spot, share=share)
    s_meet = blas.mm(blas.mm(meet, xz), way) - start
    run = treads.runs(fr[MAP_ALONG], fr[MAP_RISE], told, s_meet + cruise * left_s, s_com, reach, hold)
    cruise = np.minimum(cruise, run.min() * turns / np.pi)
    meet = meets(xi, c, flat, cruise, om, turns, wide, across=across, reach=reach, apart=apart, planted=fr[PLANTED], rest=rest, on=fr[REST_ON], spot=spot, share=share)
    s_meet = blas.mm(blas.mm(meet, xz), way) - start
    s_new, top, land, _run, a[CELL] = treads.footholds(
        fr[MAP_ALONG], fr[MAP_RISE], told, s_meet, s_meet + cruise * left_s, s_now, s_com, reach=reach, hold=hold, gap=gap, step=cruise * step_s)
    behind, ahead = (treads.floor_mean(fr[MAP_ALONG], fr[MAP_RISE], told, s_com + back, s_com + back + STRIDE_M) for back in (-STRIDE_M, 0.0))
    adj = strides * (told > 0) * (under_now - np.minimum(behind, ahead))
    meet = meet + blas.mm((s_new - s_meet)[:, None] * way[None, :], xz.T)
    over = clip((y[LOWEST] - fr[FLOOR] - top) / CLEAR_M, 0.0, 1.0)
    # a swing that only goes down goes on at once: held till it cleared the tread it stands on, a trailing sole stood
    # 4 cm over its tread through its whole swing, its ankle at its stop, while the body went 0.4 m on
    over = np.maximum(over, 1.0 * (land < under_now + gap - TINY) * (top <= under_now + gap + TINY))
    # each sole's landing and its aim this pass (`guarded`), told in the ask
    s_hold, risen = treads.brinks(fr[MAP_ALONG], fr[MAP_RISE], told, s_now, s_new)
    hold = blas.mm((s_hold - s_now)[:, None] * way[None, :], xz.T)
    a[MEET], a[AIM] = meet.ravel(), guarded(meet, over, flat, apart, fr[PLANTED], hold).ravel()
    sunk = behind - np.minimum(behind, ahead)
    brink = treads.floor_at(fr[MAP_ALONG], fr[MAP_RISE], told, np.array([s_com, s_com + STRIDE_M]))
    sinking = (adj > 0.0) * (sunk > 0.0) * blas.mm(y[VCOM][[0, 2]], way) * (brink[0] - brink[1]) / STRIDE_M
    return cruise, meet, top, land, adj, 1.0 - risen * (1.0 - over), apart, np.stack([clip(adj, 0.0, sunk), sinking])
