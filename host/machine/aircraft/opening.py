"""The aerobat's opening off its airfield's runway: its knife pass, rolling harrier and torque-roll.

    stage, row = aerobatics.fly(route, now)              # `opening`, `rolling_harrier`, `torque_roll` give rows

Laid on the airfield's lines (`airfield.laid`) and followed as its lap is (`airfield.followed`): up the
runway, round onto the far side beyond the slalom's pylons, down the runway in knife-edge, a teardrop, and back
up it in a slow rolling harrier hung on the tail; the full-runway torque-roll walked in its hover.
"""
import math

from machine import libm
from machine.aircraft.aerobatics import HOVER, ease
from machine.aircraft.airfield import (CRUISE, GUST_S, HIGH_M, LEAD_S, PYLON_GAP_M, RUNWAY_ALONG, SLOW_M_S2, AB_TRACK,
                                       LAP, RB, ROLL_MIN, ROLL_RAMP_M, STARTS, STUNTS, _at, followed, laid, on,
                                       ramp, smooth_bend, placed)

KNIFE_PASS, ROLLING_HARRIER = STUNTS['knife_pass'], STUNTS['rolling_harrier']
#: The routine's opening off the runway, a line as the lap is: from LIFT_M up its line RUN_M
#: to OPEN_M_S, sharp right a quarter turn straight into a sharp left three quarters round on
#: OPENING_M turns - onto the runway's line again 2 OPENING_M on -, then PASS_M down it, down
#: to KNIFE_M and the aerobat rolled onto its side over DESCENT_M at PASS_M_S, its top to the
#: spectator (the other way it showed them its belly), rolled back and up over its last PULL_M; a
#: teardrop to the far side on OPENING_M turns, its leg twice them so it closes on the line,
#: and RUN_IN_M up it before the spectator. Flown as timed turns the
#: same figure ended 22 m beside the runway at 6 m/s, the teardrop 54 m out and 19 beside it;
#: turned off the lift at 13 m/s on 8 m the aerobat bled to 3.6; the 1.4 m wing ran wide of 9 m
#: turns. The aerobat's tip 4 cm over the runway on its side: at 0.45 m it struck.
LIFT_M, RUN_M, OPENING_M, OPEN_M_S = 20.0, 8.0, 11.0, 18.0
#: The opening's turns onto the far side and back, m: its leg there laid beyond the slalom's pylons by half
#: their gap, never among them - on 12 m turns it ran down their row 1.6 m off it, G7 on its wrong side.
_TRANSIT_R = 0.5 * (LAP[STARTS[4]][1] + 0.5 * PYLON_GAP_M)
_TRANSIT_M, _KNIFE_IN_M = 76.0, 12.0
PASS_M, PASS_M_S, KNIFE_M, DESCENT_M, PULL_M = 114.0, KNIFE_PASS['speed'], KNIFE_PASS['height'], 12.0, 15.0
HARRIER_M, HARRIER_H, HARRIER_M_S, HARRIER_ROLL = (
    70.5, ROLLING_HARRIER['height'], ROLLING_HARRIER['speed'], ROLLING_HARRIER['roll'])

#: Full-runway torque-roll walk from near to far threshold (`RUNWAY_ALONG[0] -> RUNWAY_ALONG[1]`):
#: flat-top cosine-ramped trapezoid inside hover-spin LQR (`wing = 0.0`, `lean` unlocked so
#: walking speed never throttles the 220 deg/s spin, tail fin pinned along the centreline).
TR_WALK_M_S, TR_SPIN_S, TR_ACC_S, TR_HOLD_S, TR_SETTLE_S = 2.35, 0.9, 3.2, 1.2, 0.3
_TR_DIST = RUNWAY_ALONG[1] - RUNWAY_ALONG[0]
_TR_CRUISE_S = max(0.0, _TR_DIST / TR_WALK_M_S - TR_ACC_S)
_TR_MOVE_S = _TR_CRUISE_S + 2.0 * TR_ACC_S
_TR_TOTAL_S = TR_SPIN_S + _TR_MOVE_S + TR_HOLD_S

#: The opening's line, runs, m, and turns, (degrees, radius): down wind, up the runway's, through the figure.
_TURNS = (RUN_M, (180.0, _TRANSIT_R), _TRANSIT_M, (180.0, _TRANSIT_R), PASS_M, (45.0, OPENING_M), 2.0 * OPENING_M,
          (-225.0, OPENING_M))
#: The run-in up the runway's line to the prop-hang's spot at its near threshold (`PROP_HANG_AT`), m: the
#: harrier flared onto it, the line's last point there and not a metre short (`_laid` lays a point at the
#: start of each metre).
RUN_IN_M = laid((LIFT_M, 0.0), _TURNS + (1.0,))[0][-1][0] - RUNWAY_ALONG[0] + 1.0
_OPEN_RAW, _OPEN_AT = laid((LIFT_M, 0.0), _TURNS + (RUN_IN_M,))
_OPEN = smooth_bend(_OPEN_RAW)
PROP_HANG_AT = placed(RUNWAY_ALONG[0], 0.0)
POISE_AT = placed(RUNWAY_ALONG[1], 0.0)
_TR_ROW = dict(STUNTS['torque_roll'], wing=0.0, lean=15.0)
_DROP = tuple(ramp((s - (_OPEN_AT[4] + _KNIFE_IN_M) + 2.0 * DESCENT_M) / (2.0 * DESCENT_M))
              - ramp((s - _OPEN_AT[5] + PULL_M) / PULL_M) for s in range(len(_OPEN)))
_SIDE = tuple(ramp((s - (_OPEN_AT[4] + _KNIFE_IN_M)) / DESCENT_M) - ramp((s - _OPEN_AT[5] + PULL_M) / PULL_M)
              for s in range(len(_OPEN)))
#: The harrier's flare into its prop-hang, m/s^2: half the hover's lean (`aerobatics.HOVER`), its speed bled
#: onto the spot - asked its pace to the line's end, it came onto the spot at 7.5 m/s and the hover stopped it in
#: 0.6 s, its nose swung past upright and back, and the swing read as gusts held its hover 0.1 m high.
FLARE_M_S2 = 0.5 * HOVER['lean']
_HARR_S0 = _OPEN_AT[8] + 44.0
#: Where the aerobat begins to slow into its harrier, m along the opening: at SLOW_M_S2 (`airfield`, its idle
#: drag's) down to the harrier's pace as its roll begins - asked it over 36 m, up to 8 m/s^2 between, it pulled
#: its nose up to bleed what its drag would not, ballooned to 4.7 m and rolled still at 8.3 m/s.
_HARR_SLOW_S0 = _HARR_S0 - (OPEN_M_S * OPEN_M_S - HARRIER_M_S * HARRIER_M_S) / (2.0 * SLOW_M_S2)
_HARR = tuple(ramp((s - (_OPEN_AT[8] + 32.0)) / 32.0) for s in range(len(_OPEN)))
OPENING = tuple(p + (HIGH_M - (HIGH_M - KNIFE_M) * d - (HIGH_M - HARRIER_H) * h, k)
                for p, d, k, h in zip(_OPEN, _DROP, _SIDE, _HARR))

#: The opening's lean the aerobat's carbon airframe's 15 g; what a turn takes short of it is its
#: wing's, short of the stall (`aerobat.law`). On 15 g the course's laps left the aerobat into the
#: floor on its final, 36 m on.
G15_M_S2 = 15.0 * RB['gravity']


def _open_step(route, start, end, hold):
    fresh = {'began': route['at'], 'k': start}
    run = route.get('open', fresh)
    run = route['open'] = (run, fresh)[int(run['began'] != route['at'])]
    wn = AB_TRACK['roll_track_wn'] if _HARR_S0 <= run['k'] <= _HARR_S0 + HARRIER_M else None
    k, s, rate = followed(OPENING, run['k'], route.get('seen', {}), False, wn)
    run['k'] = k
    route['holds'] = (route.get('holds', ()), (hold,))[int(k >= end)]
    knife = _at(OPENING, s + LEAD_S[1] * PASS_M_S, False)[5]
    roll_env = (ramp((s - _HARR_S0) / ROLL_RAMP_M)
                * (1.0 - ramp((s - (_HARR_S0 + HARRIER_M - ROLL_RAMP_M)) / ROLL_RAMP_M)))
    roll = HARRIER_ROLL * (roll_env if roll_env >= ROLL_MIN else 0.0)
    pace = math.sqrt(max(HARRIER_M_S * HARRIER_M_S,
                         OPEN_M_S * OPEN_M_S - 2.0 * SLOW_M_S2 * max(0.0, s - _HARR_SLOW_S0)))
    lead_h = LEAD_S[0] * pace
    # Gusty, the aerobat's pass higher by its law's gusts (`aerokin.seen`): at KNIFE_M on the 17x8 the
    # page's tours sank it onto its tip 15 times in 47 crashes.
    lift = GUST_S * route.get('seen', {}).get('gust', 0.0)
    flare = math.sqrt(2.0 * FLARE_M_S2 * max(0.0, len(OPENING) - 1 - s))
    return dict(CRUISE, turn=math.degrees(rate), **on(OPENING, s),
                height=_at(OPENING, s + lead_h, False)[4] + lift,
                knife=knife, roll=roll, speed=min(flare, pace + (PASS_M_S - OPEN_M_S) * abs(knife)),
                light=0.1, lined=0.0, lean=G15_M_S2)


def opening(route, now):
    """The routine's knife-edge pass (`aerobatics.fly`'s giver): OPENING's line from the runway
    round onto the far side, down the runway in knife-edge (`knife_pass`) and round the far
    turnaround to `_OPEN_AT[8]`; `knifed` there."""
    return _open_step(route, 0, _OPEN_AT[8], 'knifed')


def rolling_harrier(route, now):
    """The routine's low rolling harrier pass (`aerobatics.fly`'s giver): OPENING's line from
    `_OPEN_AT[8]` back up the full runway in a slow high-alpha rolling harrier
    (`rolling_harrier`); `passed` at the near threshold."""
    return _open_step(route, _OPEN_AT[8], len(OPENING) - 2, 'passed')


def _tr_along(tau):
    """Distance walked along the runway `tau` s into the flat-top cosine-ramped torque-roll, m."""
    if tau <= 0.0:
        return 0.0
    if tau >= _TR_MOVE_S:
        return _TR_DIST
    if tau < TR_ACC_S:
        return 0.5 * TR_WALK_M_S * (tau - (TR_ACC_S / math.pi) * libm.sin(math.pi * tau / TR_ACC_S))
    s_acc = 0.5 * TR_WALK_M_S * TR_ACC_S
    if tau <= TR_ACC_S + _TR_CRUISE_S:
        return s_acc + TR_WALK_M_S * (tau - TR_ACC_S)
    u = tau - (TR_ACC_S + _TR_CRUISE_S)
    return s_acc + TR_WALK_M_S * _TR_CRUISE_S + 0.5 * TR_WALK_M_S * (
        u + (TR_ACC_S / math.pi) * libm.sin(math.pi * u / TR_ACC_S))


def torque_roll(route, now):
    """The routine's full-runway torque-roll (`aerobatics.fly`'s giver): spins up at the near
    threshold, walks the vertical tail-pinned prop-hang down `RUNWAY_ALONG` to the far threshold,
    holds and spins down; `rolled` at its end."""
    t = now - route['at']
    x, z = placed(RUNWAY_ALONG[0] + _tr_along(t - TR_SPIN_S), 0.0)
    spin_up = ease(t / TR_SPIN_S)
    spin_dn = 1.0 - ease((t - (TR_SPIN_S + _TR_MOVE_S + TR_SETTLE_S)) / (TR_HOLD_S - TR_SETTLE_S))
    route['holds'] = (route.get('holds', ()), ('rolled',))[int(t >= _TR_TOTAL_S)]
    return dict(_TR_ROW, x=x, z=z, turn=_TR_ROW['turn'] * spin_up * spin_dn)
