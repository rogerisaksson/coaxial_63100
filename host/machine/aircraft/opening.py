"""The aerobat's passes along its runway: knife, rolling harrier, torque-roll, dash, inverted harrier.

    stage, row = aerobatics.fly(route, now)              # `opening`, `rolling_harrier`, `torque_roll` give rows

The runway is the stage and the spectator stands beside its middle: every pass flies the length of it, what
is flown on the spot is flown abreast of them. Laid on the airfield's lines (`airfield.laid`) and followed as its
lap is (`airfield.followed`): up the runway, round onto the far side beyond the slalom's pylons, down the runway in
knife-edge and up onto the prop at its end; back down it in a slow rolling harrier hung on the tail; up it again
in the torque-roll walked in its hover. The dash and the inverted harrier are straight runs told by where the
aerobat is on it (`run`), not by the clock.
"""
import math

from machine import libm
from machine.aircraft.aerobatics import HOVER, ease, eased
from machine.aircraft.airfield import (CRUISE, GUST_S, HIGH_M, LEAD_S, PYLON_GAP_M, RUNWAY_ALONG, RUNWAY_RAD, AB_TRACK,
                                       LAP, RB, ROLL_RAMP_M, STARTS, STUNTS, at, followed, laid, on,
                                       ramp, smooth_bend, placed)

KNIFE_PASS, ROLLING_HARRIER = STUNTS['knife_pass'], STUNTS['rolling_harrier']
#: The routine's opening off the runway, a line as the lap is: from LIFT_M up its line RUN_M to OPEN_M_S, round
#: onto the far side and back onto the runway's line, then PASS_M down it, down to KNIFE_M and the aerobat rolled onto
#: its side over DESCENT_M at PASS_M_S, its top to the spectator (the other way it showed them its belly), rolled back
#: and up over its last PULL_M: on its side the whole runway, past the spectator, level again at KNIFE_END_M along, where
#: it is snapped up onto its prop. The aerobat's tip 4 cm over the runway on its side: at 0.45 m it struck. Flown on
#: 27 m further, with a teardrop on 11 m turns to come back by, the figure went 112 m out.
LIFT_M, RUN_M, OPEN_M_S, KNIFE_END_M = 20.0, 8.0, 18.0, 51.0
#: The opening's turns onto the far side and back, m: its leg there laid beyond the slalom's pylons by half
#: their gap, never among them - on 12 m turns it ran down their row 1.6 m off it, G7 on its wrong side.
_TRANSIT_R = 0.5 * (LAP[STARTS[4]][1] + 0.5 * PYLON_GAP_M)
_KNIFE_IN_M = 12.0
PASS_M, PASS_M_S, KNIFE_M, DESCENT_M, PULL_M = 102.0, KNIFE_PASS['speed'], KNIFE_PASS['height'], 12.0, 11.0
_TRANSIT_M = LIFT_M + RUN_M + PASS_M - KNIFE_END_M
HARRIER_H, HARRIER_M_S, HARRIER_ROLL = (
    ROLLING_HARRIER['height'], ROLLING_HARRIER['speed'], ROLLING_HARRIER['roll'])

#: Full-runway torque-roll walk from near to far threshold (`RUNWAY_ALONG[0] -> RUNWAY_ALONG[1]`):
#: flat-top cosine-ramped trapezoid inside hover-spin LQR (`wing = 0.0`, `lean` unlocked so
#: walking speed never throttles the 220 deg/s spin, tail fin pinned along the centreline). Walked at 3.4 m/s the frame
#: leant 2.4 degrees to and fro and the tail 28 mm; at 2.6, 1.2 and 8.
TR_WALK_M_S, TR_SPIN_S, TR_ACC_S, TR_HOLD_S, TR_SETTLE_S = 2.6, 0.9, 4.0, 0.8, 0.3
_TR_DIST = RUNWAY_ALONG[1] - RUNWAY_ALONG[0]
_TR_CRUISE_S = max(0.0, _TR_DIST / TR_WALK_M_S - TR_ACC_S)
_TR_MOVE_S = _TR_CRUISE_S + 2.0 * TR_ACC_S
_TR_TOTAL_S = TR_SPIN_S + _TR_MOVE_S + TR_HOLD_S

#: The opening's line, runs, m, and turns, (degrees, radius): down wind, up the runway's, its pass.
_OPEN_RAW, _OPEN_AT = laid((LIFT_M, 0.0), (RUN_M, (180.0, _TRANSIT_R), _TRANSIT_M, (180.0, _TRANSIT_R), PASS_M))
_OPEN = smooth_bend(_OPEN_RAW)
PROP_HANG_AT = placed(RUNWAY_ALONG[0], 0.0)
POISE_AT = placed(RUNWAY_ALONG[1], 0.0)
_TR_ROW = dict(STUNTS['torque_roll'], wing=0.0, lean=15.0)
_DROP = tuple(ramp((s - (_OPEN_AT[4] + _KNIFE_IN_M) + 2.0 * DESCENT_M) / (2.0 * DESCENT_M))
              - ramp((s - len(_OPEN) + PULL_M) / PULL_M) for s in range(len(_OPEN)))
_SIDE = tuple(ramp((s - (_OPEN_AT[4] + _KNIFE_IN_M)) / DESCENT_M) - ramp((s - len(_OPEN) + PULL_M) / PULL_M)
              for s in range(len(_OPEN)))
OPENING = tuple(p + (HIGH_M - (HIGH_M - KNIFE_M) * d, k) for p, d, k in zip(_OPEN, _DROP, _SIDE))

#: The rolling harrier's line, off the prop where the knife pass was stopped, down the whole runway to its near end:
#: down to HARRIER_H and the roll begun over its first HARRIER_IN_M, the roll over ROLL_RAMP_M before its flare. Begun
#: 40 m along, its nose still swung 14 degrees abreast of the spectator. Flown at HARRIER_OUT_M_S to the runway's strip, and
#: slowed over HARRIER_SLOW_M there: past its end no one sees it. Climbed to the prop-hang's height over its flare: its
#: tail hangs 5 to 10 cm lower on the prop, and was put so deep in the runway; begun 4 m earlier, as the roll is left, the
#: climb raised its nose half a degree over the strip's end, 6.4 degrees from its lowest in a wind where its roll rocks it 5.7.
HARRIER_FROM_M, HARRIER_IN_M, FLARE_IN_M, HARRIER_OUT_M_S, HARRIER_SLOW_M = 62.0, 12.0, 3.0, 7.6, 6.0
#: With the signal lost the harrier is flown as much higher as its height may be off (`senses.read`'s `adrift`): told its height 2 cm wrong the
#: tail went 12 mm into the runway, was held back there and the wing's tip struck, 6 flights of 6; the asphalt without friction, 3 of 6.
_HARRIER_N = int(HARRIER_FROM_M - RUNWAY_ALONG[0]) + 2
HARRIER = tuple((HARRIER_FROM_M - k, 0.0, math.pi, 0.0,
                 HIGH_M - (HIGH_M - HARRIER_H) * ramp(k / HARRIER_IN_M)
                 + (STUNTS['hover']['height'] - HARRIER_H) * ramp((k - _HARRIER_N + 1 + FLARE_IN_M) / FLARE_IN_M), 0.0)
                for k in range(_HARRIER_N))
#: The runway's line, out along it (1) and back (-1), past both its ends; how fast along it a run is held to it, from none
#: to whole.
RUN_LINED_M_S = (2.0, 5.0)
STRAIGHT = {way: tuple((way * (k - 70.0), 0.0, 0.5 * math.pi * (1 - way), 0.0, 0.0, 0.0) for k in range(141)) for way in (1, -1)}
#: The harrier's flare into its prop-hang, m/s^2: half the hover's lean (`aerobatics.HOVER`), its speed bled
#: onto the spot - asked its pace to the line's end, it came onto the spot at 7.5 m/s and the hover stopped it in
#: 0.6 s, its nose swung past upright and back, and the swing read as gusts held its hover 0.1 m high.
FLARE_M_S2 = 0.5 * HOVER['lean']

#: The opening's lean the aerobat's carbon airframe's 15 g; what a turn takes short of it is its
#: wing's, short of the stall (`aerobat.law`). On 15 g the course's laps left the aerobat into the
#: floor on its final, 36 m on.
G15_M_S2 = 15.0 * RB['gravity']


def _followed(route, key, line, start=None, wn=None):
    """(the aerobat's place on `line` from where it was on it - as its row begins from `start`, none told anywhere -, m
    along it; the rate that keeps it on it) for now, the line's run kept in `route[key]`."""
    fresh = {'began': route['at'], 'k': start}
    run = route.get(key, fresh)
    run = route[key] = (run, fresh)[int(run['began'] != route['at'])]
    run['k'], s, rate = followed(line, run['k'], route.get('seen', {}), False, wn)
    return s, rate


def opening(route, _now):
    """The routine's knife-edge pass (`aerobatics.fly`'s giver): OPENING's line from the runway round onto the far side
    and down the runway in knife-edge (`knife_pass`); `knifed` at its end."""
    s, rate = _followed(route, 'open', OPENING, 0)
    route['holds'] = (route.get('holds', ()), ('knifed',))[int(s >= len(OPENING) - 2)]
    knife = at(OPENING, s + LEAD_S[1] * PASS_M_S, False)[5]
    # Gusty, the aerobat's pass higher by its law's gusts (`aerokin.seen`): at KNIFE_M on the 17x8 the
    # page's tours sank it onto its tip 15 times in 47 crashes.
    lift = GUST_S * route.get('seen', {}).get('gust', 0.0)
    return dict(CRUISE, turn=math.degrees(rate), **on(OPENING, s),
                height=at(OPENING, s + LEAD_S[0] * OPEN_M_S, False)[4] + lift,
                knife=knife, speed=OPEN_M_S + (PASS_M_S - OPEN_M_S) * abs(knife),
                light=0.1, lined=0.0, lean=G15_M_S2)


def rolling_harrier(route, _now):
    """The routine's rolling harrier (`aerobatics.fly`'s giver): HARRIER's line down the whole runway in a slow high-alpha
    roll (`rolling_harrier`), its tail striking the runway as it comes round, no higher in gusts, and off it where its height is not known; flared onto its near end,
    `passed` there."""
    s, rate = _followed(route, 'harrier', HARRIER, wn=AB_TRACK['roll_track_wn'])
    end = len(HARRIER) - 1
    route['holds'] = (route.get('holds', ()), ('passed',))[int(s >= end - 1)]
    rolls = ramp((s - 0.5 * HARRIER_IN_M) / ROLL_RAMP_M) * (1.0 - ramp((s - (end - FLARE_IN_M - ROLL_RAMP_M)) / ROLL_RAMP_M))
    slow = ramp((s - (HARRIER_FROM_M - RUNWAY_ALONG[1]) + HARRIER_SLOW_M) / HARRIER_SLOW_M)
    asked = HARRIER_OUT_M_S + (HARRIER_M_S - HARRIER_OUT_M_S) * slow
    return dict(CRUISE, turn=math.degrees(rate), **on(HARRIER, s),
                height=at(HARRIER, s + LEAD_S[0] * asked, False)[4] + route.get('seen', {}).get('adrift', 0.0),
                knife=0.0, roll=HARRIER_ROLL * rolls,
                speed=min(asked, math.sqrt(2.0 * FLARE_M_S2 * max(0.0, end - s))),
                light=0.1, lined=0.0, lean=G15_M_S2, skim=ROLLING_HARRIER['skim'])


def run(route, now, *, asked, way, until, over):
    """A straight run along the runway's line (`aerobatics.fly`'s giver): the row `asked` out along it (`way` 1) or back (-1),
    eased in over `over` s, `there` once the aerobat is `until` m along it - where it is, not when: begun by the clock, a
    wind moved the figure after it off the spectator's front. Told the runway's heading till it goes RUN_LINED_M_S that
    way, and from there held to its line (STRAIGHT): its heading alone, it ran 16 m aside where its nose came round
    as it sped up; its line alone, a gust drifting it back off its box turn read as its way and spun it into the floor."""
    s, rate = _followed(route, 'run', STRAIGHT[way])
    route['holds'] = (route.get('holds', ()), ('there',))[int(way * (at(STRAIGHT[way], s)[0] - until) >= 0.0)]
    vx, _vy, vz = route.get('seen', {}).get('vel', (0.0, 0.0, 0.0))
    fast = way * (vx * libm.sin(RUNWAY_RAD) + vz * libm.cos(RUNWAY_RAD))
    lined = ramp((fast - RUN_LINED_M_S[0]) / (RUN_LINED_M_S[1] - RUN_LINED_M_S[0]))
    row = dict(asked, turn=math.degrees(rate) * lined, facing=1.0 - lined, face=RUNWAY_RAD + 0.5 * math.pi * (1 - way),
               **on(STRAIGHT[way], s))
    return eased(dict(route['was'], turn=row['turn'], face=row['face'], facing=row['facing']), row, now - route['at'], over)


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
