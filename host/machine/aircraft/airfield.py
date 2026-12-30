"""The aerobat's airfield: its runway, a course laid for a plane, what stands about them.

    route = aerobatics.routine(airfield.CARD)            # off the runway, its laps, back onto it
    name, row = aerobatics.fly(route, now, holds)        # `line` gives the lap's rows
    sky = aerobat.Sky(airfield.solids())                 # the field as the plane's world has it

The runway ends at the middle of the world on RUNWAY_RAD. The lap (LEGS) is a plane's, flown
at SPEED_M_S on turns of TURN_M from the near turn's exit: up the runway's line through an air
gate and under a limbo bar at LOW_M, round the far turn up through a hoop at TOP_M, a slalom of
five pylons down the back straight, a knife gate taken on its side, round the near turn onto
the runway's line. The lap's line (`track`) is what the aerobat flies and what is drawn:
straights and arcs a metre apart, each with its height and its knife. The gates stand only
while it is flown (`quad.Sky.stand`); what stands always is clear of every line the routine and
the course fly.
"""
import math
from typing import Any

from machine import libm
from machine.aircraft import aerolisp, compile as aircraft_compile, grounds, text
from machine.aircraft.aerobatics import DOWN, HOVER, PRESSED, mix
from machine.aircraft.runway import PAD, PAD_M, RUNWAY_ALONG, RUNWAY_RAD, placed

AB_TRACK = aircraft_compile.part('aerobat')
_TRACK_WN, _TRACK_ZETA = AB_TRACK['track_wn'], AB_TRACK['track_zeta']
_TRACK_K_PSI, _TRACK_K_Y = 2.0 * _TRACK_ZETA * _TRACK_WN, _TRACK_WN * _TRACK_WN
_TRACK_LEAD_S, _TRACK_MIN_V = AB_TRACK['track_lead_s'], AB_TRACK['track_min_v']

with open(text('aerobat'), encoding='utf-8') as _f:
    _MANIFEST = aerolisp.compile_manifest(_f.read())
STUNTS = _MANIFEST['stunts']
_AS, RB = _MANIFEST['aerodynamics']['aero_surfaces'], _MANIFEST['dynamics']['rigid_body']

#: The aerobat's lap asked at SPEED_M_S, faster than it holds: full throttle round it, as an air race
#: is flown. On the 60 V pack its 17x8 tops at 786 rad/s, 25 m/s of pitch: asked 22 m/s it lapped at
#: 19.6-20.5 m/s on average, its prop at its top, clean in 25 of 25 airs. At 20 m/s on a pack sagged
#: to 48 V, its top 600 rad/s, it hung nose-high at 4-9 m/s into the slalom's pylons.
SPEED_M_S, TURN_M, HIGH_M, LOW_M, TOP_M, LAPS = 22.0, 11.0, 3.0, 0.9, 8.5, 2
#: The point on the line the aerobat turns for, s ahead over the floor (L1, ArduPlane's), its rate
#: at the most; the height and the knife read so far ahead, s. The line's tangent crabbed onto it
#: over a second (`wingborne.lined`) put the aerobat 3.9 m off the hoop in gusts.
L1_S, TURN_RAD_S, LEAD_S = 0.7, math.radians(170.0), (0.8, 0.5)
#: The aerobat faster on its side, m/s: at 14 m/s in gusts its wings swung 34 deg off upright in the gate.
KNIFE_M_S = 2.0
#: A pylon's side and the knife gate's width, m: an air race's, 1.75x the wings plus the pylon,
#: taken with the aerobat on its side by the rule - at 1.5 m, narrower than them, gusts put it
#: 1.6 m off in knife-edge.
PYLON_M = 0.4
SLOT_M = round(1.75 * _AS['wing_span'] + PYLON_M, 2)
REST_M = round(RB['skid_height'] + RB['foot_radius'], 2)
#: Where the lap starts, (along, across) the runway from its end: the near turn's exit.
START = (-80.0, 0.0)
#: The slalom's pylons' gap along their row, m, and how near the line passes each, its middle to the pylon's:
#: the wing's half and the pylon's beside a metre of the line's own room. The line hugs each pylon on its
#: side, reversing on the widest arcs that pass it so near - laid on 10 m arcs reversing 100 deg, it swung
#: 3.6 m wide of each and pulled 4.1 g at 20 m/s for it.
PYLON_GAP_M, PYLON_CLEAR_M = 15.32, 0.5 * (_AS['wing_span'] + PYLON_M) + 0.6
#: The slalom, (deg, m) turned, + toward the far side: reversals round five pylons, each arc tangent to the
#: next and the line PYLON_CLEAR_M off its pylon; the slot 38 m after them.
_WEAVE_R = (0.25 * libm.sq(PYLON_GAP_M) + libm.sq(PYLON_CLEAR_M)) / (2.0 * PYLON_CLEAR_M)
_WEAVE_DEG = math.degrees(float(libm.arcsin(0.5 * PYLON_GAP_M / _WEAVE_R)))
_LEAD_IN_M, _FRONT_M = 8.0, 184.0
WEAVE = ((-_WEAVE_DEG, _WEAVE_R),) + ((2.0 * _WEAVE_DEG, _WEAVE_R), (-2.0 * _WEAVE_DEG, _WEAVE_R)) * 2 + (
    (2.0 * _WEAVE_DEG, _WEAVE_R), (-_WEAVE_DEG, _WEAVE_R))
_BACK_M = _FRONT_M - _LEAD_IN_M - (2 * len(WEAVE) - 2) * _WEAVE_R * libm.sin(_WEAVE_DEG * math.pi / 180.0)
#: The lap: metres straight, or (deg, m) turned.
LEGS = (_FRONT_M, (180.0, TURN_M), _LEAD_IN_M) + WEAVE + (_BACK_M, (180.0, TURN_M))
LAP_PACE_M_S, LAP_LEAN_M_S2 = 9.5, 60.0
NEAR_LOOKAHEAD, HARRIER_RAMP_M, FLARE_SLOPE_M = 40, 18.0, 0.15
ROLL_RAMP_M, ROLL_MIN, _GLIDE_IN_M = 4.0, 0.02, 0.40


def laid(start=START, legs=LEGS):
    """A line from `start` up the runway's way a metre apart, [(along, across, heading rad off
    the runway's, 1/m turned)], `legs` metres straight or (deg, m) turned; where each begins."""
    a, c, psi, out, starts = start[0], start[1], 0.0, [], []
    for leg in legs:
        starts.append(len(out))
        if isinstance(leg, tuple):
            turned, r = math.radians(leg[0]), leg[1]
            length = abs(turned) * r
        else:
            turned, r, length = 0.0, math.inf, leg
        bend, n = math.copysign(1.0 / r, turned), max(1, round(length))
        for _ in range(n):
            out.append((a, c, psi, bend))
            step = length / n
            if bend:
                a += (math.sin(psi + bend * step) - math.sin(psi)) / bend
                c += (math.cos(psi) - math.cos(psi + bend * step)) / bend
                psi += bend * step
            else:
                a, c = a + step * math.cos(psi), c + step * math.sin(psi)
    return out, starts


LAP, STARTS = laid()
#: Where along the lap, m: the air gate, the limbo, the hoop at the far turn's top, the pylons
#: at the slalom's middle arcs, the slot.
S_GATE, S_LIMBO = 120.0, 144.0
S_HOOP = STARTS[1] + 0.5 * math.pi * TURN_M
S_PYLONS = tuple(STARTS[k] + 0.5 * (STARTS[k + 1] - STARTS[k]) for k in range(4, 2 + len(WEAVE)))
S_SLOT = STARTS[3 + len(WEAVE)] + 0.45 * _BACK_M


def _bump(d, w):
    return 0.5 * (1.0 + math.cos(math.pi * d / w)) if abs(d) < w else 0.0


#: The lap's line: [(along, across, heading, 1/m turned, m high, knife)] a metre apart.
TRACK = tuple(p + (HIGH_M - (HIGH_M - LOW_M) * _bump(s - S_LIMBO, 28.0) + (TOP_M - HIGH_M) * _bump(s - S_HOOP, 48.0),
                   1.0 if abs(s - S_SLOT) <= 7.0 else _bump(abs(s - S_SLOT) - 7.0, 18.0))
              for s, p in enumerate(LAP))


def ramp(x):
    return 0.5 * (1.0 - math.cos(math.pi * min(1.0, max(0.0, x))))


#: Gusty, the opening's pass higher by the law's gusts times GUST_S, m (`aerobat.law.GUST_S`).
GUST_S = 0.6
def smooth_bend(pts, radius=3):
    """Smooth step curvature transitions along a laid path while keeping `(a, b, psi)` geometry exact."""
    n = len(pts)
    ws = tuple(0.5 * (1.0 + libm.cos(math.pi * k / (radius + 1))) for k in range(-radius, radius + 1))
    norm = sum(ws)
    return tuple(
        (pts[i][0], pts[i][1], pts[i][2],
         sum(ws[k + radius] * pts[max(0, min(n - 1, i + k))][3] for k in range(-radius, radius + 1)) / norm)
        for i in range(n))


def _gate(s, wide, high, middle, across=None):
    a, c, psi = LAP[int(s)][:3]
    x, z = placed(a, c if across is None else across)
    return x, middle, z, math.degrees(RUNWAY_RAD + psi), wide, high


#: The gates in the order flown, (x, y, z, heading, wide, high): the air gate, the limbo bar,
#: the hoop, the pylons on the slalom's middle line, the slot.
GATES = (_gate(S_GATE, 4.4, 4.4, 2.7), _gate(S_LIMBO, 4.6, 2.7, 1.35),
         _gate(S_HOOP, 5.6, 5.6, TOP_M)) + tuple(
    _gate(s, PYLON_M, 8.0, 4.0, LAP[STARTS[4]][1]) for s in S_PYLONS) + (_gate(S_SLOT, SLOT_M, 4.4, 2.7),)

#: What stands always: a tree line down the far side and across the far end, (x, z, m high,
#: crown m); the hangar by the runway's start, (x, z, wide, deep, wall, ridge); two cars by it.
TREES = tuple(placed(a, c) + (h, 1.4) for a, c, h in (
    [(a, -85.0, 7.0 + (a % 3)) for a in range(-100, 101, 25)]
    + [(165.0, c, 8.0) for c in (-45.0, -15.0, 15.0, 45.0, 75.0)] + [(a, 100.0, 6.5) for a in (-60.0, 0.0, 60.0)]))
HOUSES = (placed(-12.0, -22.0) + (12.0, 10.0, 4.0, 5.5),)
CARS = tuple(placed(a, c) + (math.degrees(RUNWAY_RAD),) for a, c in ((-3.0, -19.0), (0.5, -19.5)))
MASTS, HALLS = (), ()
PADS = (PAD + (PAD_M, math.degrees(RUNWAY_RAD)),)

#: The cruise's lean the wing's, m/s^2: 12 at 14 m/s is 10.5 deg; the hover's 8 left 0.7 in a turn. A row on
#: one of the field's laid lines (`followed`) is on its rail, its heading the follower's alone
#: (`wingborne.align_rate`).
CRUISE = dict(HOVER, height=HIGH_M, pace=5.0, speed=SPEED_M_S, home=0.0, lean=50.0, rail=1.0)
FINAL: dict[Any, Any] = dict(CRUISE, height=0.22, speed=AB_TRACK['final_speed'], pace=AB_TRACK['final_pace'])


def solids():
    """The field as the plane's world has it (`grounds.solids`)."""
    import sys
    return grounds.solids(sys.modules[__name__])


def track():
    """{'at': [(x, y, z)]}: the lap's line a metre apart at its height, as `course.track` gives its line."""
    return {'at': [(x, h, z) for a, c, _psi, _bend, h, _knife in TRACK for x, z in [placed(a, c)]]}


def at(track, s, round_=False):
    """Linearly interpolated point along `track` at continuous arc-length coordinate `s`."""
    n = len(track)
    s = s % n if round_ else max(0.0, min(n - 1.0, s))
    i = min(int(s), n - 1)
    f = s - i
    p, q = track[i], track[(i + 1) % n if round_ else min(n - 1, i + 1)]
    return tuple(a + f * (b - a) for a, b in zip(p, q))


def line(route, now):
    """The lap's row for now (`aerobatics.fly`'s giver): the aerobat on its wing at SPEED_M_S at the
    height and the knife the line asks LEAD_S ahead, turned for its point L1_S ahead as `2 sin(eta)
    / L1_S`, eta its way over the floor off it, TURN_RAD_S at the most; a lap at its end, LAPS
    laps, `lapped` there."""
    fresh: dict[str, Any] = {'began': route['at'], 'k': None, 'laps': 0, 'gate': 0, 'of': LAPS}
    lap = route.get('lap', fresh)
    lap = route['lap'] = (lap, fresh)[int(lap['began'] != route['at'])]
    k, s, rate = followed(TRACK, lap['k'], route.get('seen', {}), True)
    lap.update(laps=lap['laps'] + int(lap['k'] is not None and k < lap['k']), k=k)
    lap['gate'] = next((g for g, at in enumerate(S_GATES) if at > k), 0)
    route['holds'] = (route.get('holds', ()), ('lapped',))[int(lap['laps'] >= LAPS)]
    knife = at(TRACK, s + LEAD_S[1] * SPEED_M_S, True)[5]
    h_cur, h_lead = at(TRACK, s, True)[4], at(TRACK, s + LEAD_S[0] * SPEED_M_S, True)[4]
    h_cmd = min(h_cur, h_lead) if s <= S_LIMBO + 2.0 else h_lead
    return dict(CRUISE, turn=math.degrees(rate), height=h_cmd, pace=LAP_PACE_M_S, lean=LAP_LEAN_M_S2,
                **on(TRACK, s, True),
                knife=knife, speed=SPEED_M_S + KNIFE_M_S * knife, lined=0.0)


def on(track, s, round_=False):
    """The row's place, world {x, z}: the line's point `s` the frame follows. A hover after the line is eased in
    from there - the place left at the field's middle, the prop-hang after the harrier was hauled 20 m back
    toward the middle and on again across its ramp, braked from 7 m/s, its hang swung 85 to 7 deg."""
    x, z = placed(*at(track, s, round_)[:2])
    return {'x': x, 'z': z}


def followed(track, k, seen, round_, wn=None):
    """(the point of `track` nearest the frame from `k` on - none, anywhere -, its continuous
    arc-length coordinate `s`, and the curvature-feedforward plus critically damped turn rate):
    round its end where it is `round_`, else held."""
    x, _y, z = seen.get('at', (0.0, 0.0, 0.0))
    vel, heading = seen.get('vel', (0.0, 0.0, 0.0)), seen.get('heading', RUNWAY_RAD)
    s_r, c_r = libm.sin(RUNWAY_RAD), libm.cos(RUNWAY_RAD)
    a, b, n = x * s_r + z * c_r, x * c_r - z * s_r, len(track)
    near = range(n) if k is None else range(k, k + NEAR_LOOKAHEAD) if round_ else range(k, min(n, k + NEAR_LOOKAHEAD))
    k = min(near, key=lambda i: (track[i % n][0] - a) ** 2 + (track[i % n][1] - b) ** 2) % n
    ds = max(-0.5, min(0.5, (a - track[k][0]) * libm.cos(track[k][2]) + (b - track[k][1]) * libm.sin(track[k][2])))
    s_cur = k + ds
    a_p, b_p, psi_p = at(track, s_cur, round_)[:3]
    fast = libm.hypot(vel[0], vel[2])
    span_s = _TRACK_LEAD_S * fast
    b_ff = (at(track, s_cur + 0.5 * span_s, round_)[3] + 2.0 * at(track, s_cur + span_s, round_)[3]
            + at(track, s_cur + 1.5 * span_s, round_)[3]) * 0.25
    e_y = -(a - a_p) * libm.sin(psi_p) + (b - b_p) * libm.cos(psi_p)
    v_hdg = libm.arctan2(vel[0], vel[2]) if fast > 1.0 else heading
    e_psi = (RUNWAY_RAD + psi_p - v_hdg + math.pi) % math.tau - math.pi
    k_psi = _TRACK_K_PSI if wn is None else 2.0 * AB_TRACK['track_zeta'] * wn
    k_y = _TRACK_K_Y if wn is None else wn * wn
    rate = fast * b_ff + k_psi * e_psi - k_y * e_y / max(fast, _TRACK_MIN_V)
    return k, s_cur, max(-TURN_RAD_S, min(TURN_RAD_S, rate))


#: The rounds the aerobat flies while it waits for a word (`machine.aircraft.repertoire`): over the runway past the spectator, round a
#: turn of ROUND_TURN_M, back on the far side and round again, as fast as the lap: 3.8 g across in the turns, 3.2 m off its line at the most in gusts
#: and turbulence. Slower its wing has not the pull for them: 8 m round at 16 m/s it was 17 m off in gusts, past the spectator. So fast that way it is
#: held to the line, from none to whole: from a stand on its propeller it is told the line's way alone (`opening.run`), and goes as fast as its nose is
#: round to that: sent off at once with its nose the other way, it swung 20 m aside and into the hangar.
ROUND_LEG_M, ROUND_TURN_M, ROUND_LINED_M_S = 30.0, 13.0, (2.0, 5.0)
ROUND = tuple(laid((-2.0 - 0.5 * ROUND_LEG_M, 0.0), (ROUND_LEG_M, (180.0, ROUND_TURN_M), ROUND_LEG_M, (180.0, ROUND_TURN_M)))[0])


def rounds(route, now):
    """The rounds' row for now (`aerobatics.fly`'s giver): ROUND followed as the lap is, from where the frame joins it; `there` on
    the leg over the runway, where the circuit is gone on into."""
    seen = route.get('seen', {})
    fresh: dict[str, Any] = {'began': route['at'], 'k': None}
    run = route.get('rounds', fresh)
    run = route['rounds'] = (run, fresh)[int(run['began'] != route['at'])]
    run['k'], s, rate = followed(ROUND, run['k'], seen, True)
    way = RUNWAY_RAD + ROUND[run['k']][2]
    vx, _vy, vz = seen.get('vel', (0.0, 0.0, 0.0))
    lined = ramp((vx * libm.sin(way) + vz * libm.cos(way) - ROUND_LINED_M_S[0]) / (ROUND_LINED_M_S[1] - ROUND_LINED_M_S[0]))
    round_to = max(0.0, libm.cos(way - seen.get('heading', way)))
    route['holds'] = ((), ('there',))[int(run['k'] < ROUND_LEG_M)]          # each pass anew: held from one leg to the next it was left on the far side
    return dict(CRUISE, turn=math.degrees(rate) * lined, facing=1.0 - lined, face=way, height=HIGH_M, pace=LAP_PACE_M_S, lean=LAP_LEAN_M_S2,
                speed=SPEED_M_S * max(lined, round_to * round_to), lined=0.0, **on(ROUND, s, True))


#: The circuit, a line as the lap is: from the lap's START up the runway's line to TURN_AT_M,
#: round to its near side on CIRCUIT_M, down it and round onto its line at BASE_M, CIRCUIT_H up
#: at CIRCUIT_M_S, slowed SLOW_M_S2 to it before its first turn; the routine joins it off its hold.
#: As timed legs the aerobat came down 25-37 m beside the runway in gusts, or into the house. On
#: 12 m turns at 12 m/s - 12.3 deg of the stall's 15 - the aerobat stalled in gusts, the course in
#: its last near turn in all of eight; at 14 m/s a tip struck lining up low. The far side's gates
#: stood 1.3 m off. At 1.8 m the aerobat's final came in on a 2 deg glide. The circuit's first turn is
#: laid half its radius short of the air gate, room to swing wide in: off the laps at 19 m/s, hotter than
#: the 12 m/s it is laid for, the aerobat swung 9.6 m beside the gate across its plane where the turn's
#: top was laid on it.
CIRCUIT_M, BASE_M, CIRCUIT_H, CIRCUIT_M_S = 20.0, -63.5, 3.0, 12.0
TURN_AT_M = START[0] + S_GATE - 1.5 * CIRCUIT_M
CIRCUIT = tuple(p + (CIRCUIT_H, 0.0) for p in smooth_bend(laid(
    START, (TURN_AT_M - START[0], (-180.0, CIRCUIT_M), TURN_AT_M - BASE_M, (-180.0, CIRCUIT_M)))[0]))
_TURN_K = round(TURN_AT_M - START[0])
#: The final down the runway's line from where the circuit leaves it: on a glide from CIRCUIT_H
#: there to TOUCH_M along, flared where the glide is FLARE_H up. Flown on its heading for its
#: seconds the aerobat touched 15-62 m short of the runway, 0.3-4.8 m off its line.
TOUCH_M, FLARE_H = -13.5, 0.22
GLIDE = CIRCUIT_H / (TOUCH_M - BASE_M)
#: The aerobat's speed down to FINAL's where it flares, slowed SLOW_M_S2 a second - its idle drag's
#: 1.7-2.9 at 11.5-15 m/s -, the one it came on with at the most. Asked FINAL's at once off the
#: lap's 18 m/s the aerobat pitched up to slow, ballooned to 8 m and came down at 1.7 m/s into its
#: flare; slowed as its drag does, 0.01 of its speed a metre, it held 20 m/s first and touched
#: 15-35 m on.
SLOW_M_S2 = 1.5
_FLARE_AT = TOUCH_M - FLARE_H / GLIDE
APPROACH = tuple(p + (min(HIGH_M, max(0.0, GLIDE * (TOUCH_M - p[0]))), 0.0)
                 for p in laid((-130.0, 0.0), (160.0,))[0])


def circuit(route, now):
    """The circuit's row for now (`aerobatics.fly`'s giver): CIRCUIT flown as the lap is
    (`followed`) from where the frame joins it, slowed from the speed it came on with to
    CIRCUIT_M_S at its first turn; `circled` at its end, on the runway's line."""
    seen = route.get('seen', {})
    fresh: dict[str, Any] = {'began': route['at'], 'k': None, 'v': min(SPEED_M_S, math.hypot(*seen.get('vel', (0.0, 0.0, 0.0))[::2]))}
    run = route.get('circle', fresh)
    run = route['circle'] = (run, fresh)[int(run['began'] != route['at'])]
    k, s, rate = followed(CIRCUIT, run['k'], seen, False)
    run['k'], n = k, len(CIRCUIT)
    route['holds'] = (route.get('holds', ()), ('circled',))[int(k >= n - 2)]
    speed = max(CIRCUIT_M_S, min(run['v'], math.sqrt(CIRCUIT_M_S ** 2 + 2.0 * SLOW_M_S2 * max(0.0, _TURN_K - s))))
    return dict(CRUISE, turn=math.degrees(rate), height=CIRCUIT_H, speed=speed, lined=0.0, **on(CIRCUIT, s))


def approach(route, now):
    """The final's row for now (`aerobatics.fly`'s giver): APPROACH flown as the lap is from where
    the frame joins it, on its glide where it is - its slope the climb -; `flared` where the
    glide is FLARE_H. APPROACH's height LEAD_S ahead brought the aerobat down at 1.3 m/s into
    the flare."""
    seen = route.get('seen', {})
    vel = seen.get('vel', (0.0, 0.0, 0.0))
    v_g = math.hypot(vel[0], vel[2])
    h = seen.get('at', (0.0, 1.0, 0.0))[1] - REST_M
    fresh: dict[str, Any] = {'began': route['at'], 'k': None, 'v': min(CIRCUIT_M_S, v_g)}
    run = route.get('glide', fresh)
    run = route['glide'] = (run, fresh)[int(run['began'] != route['at'])]
    s_in = ramp((now - route['at']) / 0.5)
    wn_f = _TRACK_WN + s_in * (AB_TRACK['final_track_wn'] - _TRACK_WN)
    k, s, rate = followed(APPROACH, run['k'], seen, False, wn_f)
    pt = at(APPROACH, s, False)
    run['k'], here = k, pt[4]
    h_pred = h + AB_TRACK['flare_lead_s'] * min(0.0, vel[1])
    flared = pt[0] >= RUNWAY_ALONG[0] and (
        here <= FLARE_H or (here < AB_TRACK['flare_near_h'] and h_pred <= FLARE_H))
    route['holds'] = (route.get('holds', ()), ('flared',))[int(flared)]
    left = max(0.0, _FLARE_AT - pt[0])
    decel = AB_TRACK['final_slow_share'] * SLOW_M_S2
    speed = max(FINAL['speed'], min(run['v'], math.sqrt(FINAL['speed'] ** 2 + 2.0 * decel * left)))
    sloped = min(1.0, max(0.0, (HIGH_M - here) / _GLIDE_IN_M)) * min(1.0, max(0.0, (h - FLARE_H) / FLARE_SLOPE_M))
    row = dict(FINAL, turn=math.degrees(rate), height=max(FLARE_H, here), speed=speed, **on(APPROACH, s),
               climb=-sloped * GLIDE * max(speed, v_g))
    return mix(route.get('was', row), row, s_in)


#: Where along the lap each gate stands, m.
S_GATES = (S_GATE, S_LIMBO, S_HOOP) + S_PYLONS + (S_SLOT,)

#: The course's flight: off the runway into its laps and round its circuit back onto it.
CARD = (
    ('idle', DOWN, 2.0, 0.0, 'fit'),
    ('spool', PRESSED, 2.5, 2.5, 'turning'),
    ('lap', line, 0.0, 0.0, 'lapped'),
    ('circuit', circuit, 0.0, 0.0, 'circled'),
    ('final', approach, 0.0, 0.0, 'flared'),
    ('land', PRESSED, 10.0, 0.0, ''),
)
