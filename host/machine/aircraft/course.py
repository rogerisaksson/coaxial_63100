"""The quad's course: gates in the air among trees, houses and cars, a lap a line flown as rows.

    route = aerobatics.routine(course.CARD)        # on the floor, its laps ahead
    route['seen'] = aerokin.seen(law, sky.state(), dt, pull, top)    # what the line's rows go by
    name, row = aerobatics.fly(route, now, holds)  # the card's row, or the line's for now

The line is a closed curve through every gate along its heading, a Hermite span a gate. The frame
is flown along it as fast as its plan's sphere lets it, pointed wherever it must - down, where a
dive is faster than a fall: each bend at the speed its sphere turns it, braked for ahead of it.
Rotors that have less than the quad's sphere asks, it is flown on what they have. The course's gates
and what stands about it are `grounds`'.
"""
import functools
import itertools
import math

from machine.aircraft.aerobatics import DOWN, HOVER, OVER, PRESSED, resized
from machine.aircraft import aerokin, course_line as _cl, grounds, quad

#: The line: a span's tangents this much of its chord, sampled every DS m; its laps. And how
#: it crosses each gate, a row a gate - the tuner's (`tools/sim/quad_race.py`), the first as
#: it stands: turned off the gate's heading, degrees; its tangent there, of TENSION's; where
#: across and up its opening, m off its middle - its apex. The line rises through a gate SLOPE of
#: the way from the gate before it to the one after, the first level: level through each, a
#: climb of 3.5 m in 12.5 was an S of 10 m/s^2 up and down at 10 m/s. The places across and
#: up are laid by flight: each moved by what the frame crossed its gate off the searched
#: line's own crossing, till it was 0.01 m rms.
TENSION, DS, LAPS, SLOPE = 1.098, 0.25, 2, 1.067
WAYS, HELI_WAYS, ORNI_WAYS = _cl.WAYS, _cl.HELI_WAYS, _cl.ORNI_WAYS

#: The plan (raw - a dive pushed inverted, no level flight kept): a sphere about gravity, PULL of
#: what the rotors pull on the flight's clamp - no more than they have (`aerokin.seen`) -, the
#: thrust v^2 k + a t + g up wherever that points. A bend takes what its speed asks across; it is
#: braked for BRAKE and sped out of GO of what is left along its way, the air through the discs
#: taking their thrust (`quad.inflow`), the slope and the drag theirs; braked to the quad's finish
#: on STOP of it; the sphere comes down to what they have in EASE_S and back in twice that; bends
#: braked for AHEAD_M ahead; a bend's pull swings from one side to the other in its tilt's own
#: swing at the fastest (`swing`); the sphere FLOOR of gravity at the least. On a circle of 0.249
#: of the quad's pull along the floor, a crest no faster than 0.511 g let it fall and 0.30 of the
#: pull along its way, the 16x14s lapped in 19.6 and 19.2 s, 15.2 m/s at the most, never sped down
#: past -8.8 m/s^2. Searched raw over boards, winds, sizes and heat: 13.8 and 14.0, on four boards
#: 14.1 and 14.7; in two winds the quad never flew every flight whole, the boards' tips
#: 0.06-0.09 m past their margin, SOA 0.84-1.00, WEP 0.6-2.4 s. These, the law's gains, LOOK_S,
#: SOFT_S, SLACK, TENSION, SLOPE and the crossings are the tuner's. PULL 0.399 was searched on
#: boards whose envelopes left 34-60 % of their pull on a second lap; on boards that hold 88 % of
#: it at the least the quad came into gate 7 1.1 m high off the dive in two winds of three, as the
#: ideal rotors did in one. Gridded there: 0.37, 34 flights of 34 whole in eleven winds, 14.2-14.3
#: and 14.5-15.2 s; 0.38 struck one. Off the quad's pad straight into its laps, 0.37 came into
#: gate 7 0.65 m high on its second in still air, 0.03 m into a tip's room; 0.36 left 0.085 m at
#: the least in six winds.
#: `PULL` is derived from what the quad's law leaves (`course_line.quad_pull_share`): its flight-clamp
#: headroom less differential attitude-torque authority at the tilt clamp, weather drag, and outer
#: position/altitude tracking reserve (scale-invariant under `quad.sized`).
PULL = _cl.quad_pull_share()
BRAKE, GO, EASE_S, STOP, FLOOR, AHEAD_M, SPHERE_QUANT_M_S2 = 0.735, 0.708, 2.0, 0.45, 1.1, 40.0, 0.02

#: The frame's place on the line is looked for REACH_M on from the last; the law's spot is kept on
#: the line, SLACK_M from that place along it at most; a bend's pull is asked ahead of it by what
#: the frame trails one (`trailed`); the frame's miss of the line is taken back over LOOK_S of its
#: speed, LOOK_M at least. The law's heading comes round to its way at AIM_K, 1/s, no faster than
#: TURN_RAD_S, and its lean turns with it; the quad's nose is left free of it: a turn of the frame
#: is the discs' drag's, 10 N of thrust apart a N m - held on its heading, the rotors were at
#: their clamp 12 % of a lap, 5 % with the heading still - and then the lean's own turn trailed
#: its bend and a gate was passed 0.65 m wide. The quad stands STAND_M from its finish, this slow.
#: Flown by the clock the quad fell 10 m behind its place and cut its bends 4 m inside their
#: gates; its spot homed to the frame's own place, it kept the frame's speed, 2.5 m/s under the
#: plan's. The speed it asks comes to the plan's over SOFT_S, the plan looked up as much further
#: on: it stepped from its way out of a bend to its brake for the next, 14 m/s^2 in a pass.
REACH_M, SLACK_M, LOOK_S, LOOK_M, SOFT_S = 3.0, 2.0, 0.191, 3.0, 0.217
AIM_K, TURN_RAD_S, STAND_M, STAND_M_S = 5.0, math.tau, 0.6, 0.5

#: The lap's rows: the hover's, at any pace up and down, its nose free; the lean a row may take
#: this much of the pull it is planned on. The quad's discs point down as far as its line asks - the
#: drag's part in it - and SLACK of gravity past that: free, 0.4 m over a rise in a bend the
#: frame turned over to 125 degrees, and fell 1.5 m into the floor righting itself.
RACE, LEAN_OVER, SLACK = dict(HOVER, pace=100.0, nose=0.0), 1.5, 0.264
#: On the grid: the quad over its spot in the first gate.
GRID = dict(HOVER, height=grounds.GATES[0][1])


#: The course's constants that have a unit, each by the powers of its metres and seconds:
#: for a frame of another size the course is as much larger (`grounds.sized`) and its plan goes
#: by that frame's clock (`sized`); its shares and angles are any frame's.
_UNITS = {'DS': (1, 0), 'AHEAD_M': (1, 0),
          'REACH_M': (1, 0), 'SLACK_M': (1, 0), 'LOOK_M': (1, 0), 'STAND_M': (1, 0),
          'EASE_S': (0, 1), 'SOFT_S': (0, 1),
          'LOOK_S': (0, 1), 'AIM_K': (0, -1), 'TURN_RAD_S': (0, -1), 'STAND_M_S': (1, -1)}
_BUILT, _SET, _ROWS, _LAID, _LINES = {}, {}, [], itertools.count(), {}


def sized():
    """The course for the frame as `quad.sized` has it, its grounds `sized` first: its plan's
    lengths and times, its rows and its card's seconds; the line laid again."""
    global CARD
    if not _SET:
        _SET.update(CARD=CARD)
        _ROWS.extend((row, dict(row)) for row in (RACE, GRID))
    quad.rescaled(globals(), _UNITS, _BUILT)
    CARD = resized(_SET['CARD'], _ROWS)
    _LINES.clear()
    track.cache_clear()
    braked.cache_clear()



def _span(a, b, u):
    """The point `u` of the way along the Hermite span from crossing `a` to crossing `b` - where
    it crosses a gate, the way through it, degrees, its tangent's tension and its rise, m a m
    along the floor: through each along its way."""
    chord = TENSION * math.dist(a[:3], b[:3])
    out = []
    for k in range(3):
        m0, m1 = ((g[4] * chord * math.sin(math.radians(g[3])), g[4] * chord * g[5],
                   g[4] * chord * math.cos(math.radians(g[3])))[k] for g in (a, b))
        out.append((2 * u ** 3 - 3 * u ** 2 + 1) * a[k] + (u ** 3 - 2 * u ** 2 + u) * m0
                   + (-2 * u ** 3 + 3 * u ** 2) * b[k] + (u ** 3 - u ** 2) * m1)
    return tuple(out)


@functools.lru_cache(maxsize=16)
def track(ways=None):
    """The course's line through its gates (`laid`): where WAYS crosses them, or across and up
    their middles as `ways` has it (`HELI_WAYS`, `ORNI_WAYS`) - for a craft WAYS was not laid for."""
    fine, marks, gates = [], [], grounds.GATES
    places = [(a, u) for _t, _k, a, u in WAYS] if ways is None else ways
    count = len(gates)
    rises = [SLOPE * (gates[(i + 1) % count][1] - gates[i - 1][1]) / (
        math.dist(gates[i - 1][:3:2], gates[i][:3:2])
        + math.dist(gates[i][:3:2], gates[(i + 1) % count][:3:2])) if i else 0.0
        for i in range(count)]
    cross = [(x + across * math.cos(math.radians(heading)), y + up,
              z - across * math.sin(math.radians(heading)), heading + turn, tension, rise)
             for (x, y, z, heading, _size), (turn, tension, _a, _u), (across, up), rise
             in zip(gates, WAYS, places, rises)]
    for i, gate in enumerate(cross):
        marks.append(len(fine))
        fine += [_span(gate, cross[(i + 1) % len(cross)], u / 64.0) for u in range(64)]
    from machine.aircraft import sweep
    return laid(fine, marks) if ways is None else sweep.smoothed(laid(fine, marks))


def laid(fine, marks):
    """The closed line through `fine`, a sample every DS m round it: {'at': its points, 'way':
    its unit tangents, 'bends': its (curvature, 1/m, its slope's own, 1/m, its bearing's turn,
    rad/m), 'curve': its way's turn, a vector, 1/m, 'swings': what that changes by a metre,
    1/m^2, 'gates': where each gate is along it, m (`marks` where along `fine`), 'next': the
    gate flown to from each sample, 'length', 'step', 'laid': which laying of it this is}."""
    run = [0.0]
    for p, q in zip(fine, fine[1:] + fine[:1]):
        run.append(run[-1] + math.dist(p, q))
    length, n = run[-1], int(run[-1] / DS)
    at, k = [], 0
    for j in range(n):
        s = j * length / n
        while run[k + 1] < s:
            k += 1
        share = (s - run[k]) / max(1e-9, run[k + 1] - run[k])
        p, q = fine[k], fine[(k + 1) % len(fine)]
        at.append(tuple(a + (b - a) * share for a, b in zip(p, q)))
    way = []
    for j in range(n):
        d = [b - a for a, b in zip(at[j - 1], at[(j + 1) % n])]
        size = math.sqrt(sum(x * x for x in d))
        way.append(tuple(x / size for x in d))
    step = length / n
    bends = [(math.dist(a, b) / (4.0 * step), (b[1] - a[1]) / (4.0 * step),
              ((math.atan2(b[0], b[2]) - math.atan2(a[0], a[2]) + math.pi) % math.tau - math.pi)
              / (4.0 * step)) for j in range(n) for a, b in [(way[j - 2], way[(j + 2) % n])]]
    curve = [tuple((b - a) / (4.0 * step) for a, b in zip(way[j - 2], way[(j + 2) % n]))
             for j in range(n)]
    swings = [math.dist(curve[(j + 2) % n], curve[j - 2]) / (4.0 * step) for j in range(n)]
    where = [run[m] for m in marks]
    out = {'at': at, 'way': way, 'bends': bends, 'curve': curve, 'swings': swings,
           'length': length, 'step': step, 'gates': where, 'laid': next(_LAID),
           'next': [next((g for g, mark in enumerate(where) if mark > j * step), 0)
                    for j in range(n)]}
    while len(_LINES) >= 32:
        _LINES.pop(next(iter(_LINES)))
    _LINES[out['laid']] = out
    return out


def trailed(dt):
    """What the frame trails a pull asked of it by, s, a row of `dt`: its tilt's damping over
    its stiffness, its rotors' lag - a quarter of their spin - and half the pass its row is
    blended over (`aerokin.step`), less the core's first step."""
    return aerokin.TILT_D / aerokin.TILT_K + 0.25 * quad.SPIN_S + 0.5 * dt - quad.STEP_S


def swing():
    """How long a pull takes from one side to the other at the fastest, s: half a turn of the
    tilt's own loop, where its step stands at the far side. Searched, 0.36 s; at 0.18 every
    flight whole, at 0.15 a gate's frame 0.17 m past its margin."""
    return _cl.swing_of(aerokin.TILT_K, aerokin.TILT_D)


_on, nearest = _cl._on, _cl.nearest
_across, _fastest = _cl._across, _cl._fastest
correction_reserve = _cl.correction_reserve


@functools.lru_cache(maxsize=16)
def braked(laid, sphere, brake, swing_s, drag=-1.0):
    """The line's speeds in a `sphere`, a row a sample, computed once a sphere for the line as
    `laid`: (v^2 its bend and its swing allow there; v^2 allowed there, what is ahead braked
    for on `brake` of what its bend leaves along its way, the slope's and the drag's in it;
    what that braking gains of v^2 a sample back). Run back from AHEAD_M past a lap's end:
    from twice as far the table is the same."""
    line_ = _LINES[laid]
    n, step = len(line_['at']), line_['step']
    drag_k = (drag, 0.5 * quad.RHO * quad.BODY_CDA / quad.MASS_KG)[int(drag < 0.0)]
    g = quad.GRAVITY
    sp2, swung, two_b_step = sphere * sphere, 2.0 * sphere / swing_s, 2.0 * brake * step
    curve, way, swings = line_['curve'], line_['way'], line_['swings']
    flat = line_.get('_flat')
    if flat is None or flat[0] is not curve or flat[1] is not way:
        g2 = g * g
        turns = tuple(c[0] * c[0] + c[1] * c[1] + c[2] * c[2] for c in curve)
        cys = tuple(c[1] for c in curve)
        rises = tuple(w[1] for w in way)
        free_b = tuple(g2 * (1.0 - r * r) for r in rises)
        flat = line_['_flat'] = (curve, way, turns, cys, rises, free_b)
    _, _, turns, cys, rises, free_b = flat
    sqrt, inf = math.sqrt, math.inf
    local = [0.0] * n
    for k in range(n):
        tk = turns[k]
        if tk < 1e-12:
            fk = inf
        else:
            lk = g * cys[k]
            disc = lk * lk - tk * (free_b[k] - sp2)
            fk = ((sqrt(disc) if disc > 0.0 else 0.0) - lk) / tk
        sw = swings[k]
        if sw > 0.0:
            sv = (swung / sw) ** (2.0 / 3.0)
            if sv < fk:
                fk = sv
        local[k] = fk
    allowed, gains, square = [0.0] * n, [0.0] * n, inf
    for j in range(n + int(AHEAD_M / step), -1, -1):
        k = j % n
        lk = local[k]
        if lk < square:
            square = lk
        ac2 = square * square * turns[k] + 2.0 * square * g * cys[k] + free_b[k]
        ac = sqrt(ac2) if ac2 > 0.0 else 0.0
        rem = sp2 - ac * ac
        along = (sqrt(rem) if rem > 0.0 else 0.0) + g * rises[k] + drag_k * square
        gk = two_b_step * (along if along > 0.0 else 0.0)
        allowed[k], gains[k] = square, gk
        square += gk
    return local, allowed, gains


_along = _cl._along


def line(route, now):
    """The lap's row for now (`aerobatics.fly`'s giver): the course's line (`track`) flown LAPS
    times (`flown`), `lapped` at its end."""
    return flown(route, track(), LAPS, 'lapped', math.inf)


line.ways = None


def craft_sphere(craft, have=None):
    """Course acceleration sphere, m/s^2, for a decoupled-torque craft (`helicopter`,
    `ornithopter`): what it has less its law's wind and outer-loop correction reserve, at least
    FLOOR of gravity."""
    return _cl.craft_sphere(craft, FLOOR, have)


def craft_card(ways, kp, kd, drag, pitch, smooth_pole=0.0):
    """Course flight card for a craft on its own laid crossings `ways`, attitude loop `(kp, kd)`,
    parasitic drag factor `drag` (1/m), axial inflow ceiling `pitch` (m/s), and SO(3) prefilter
    pole `smooth_pole` (rad/s). The lap runs on the full sphere passed in `seen['pull']`."""
    swing_s = _cl.swing_of(kp, kd)
    lag = _cl.lag_of(kp, kd, smooth_pole)

    def giver(route, now):
        return flown(route, track(ways), LAPS, 'lapped', math.inf, lag, swing_s, drag, pitch, 1.0)

    giver.ways = ways
    return _card(giver)


def craft_setup(craft, ways, smooth_pole=0.0):
    """`(COURSE_SPHERE, COURSE_PITCH, COURSE_CARD, course_sphere)` for a decoupled craft
    airframe `craft` on its dedicated crossings `ways` and SO(3) prefilter `smooth_pole`."""
    cda = getattr(craft, '_wing_cda', lambda: craft.BODY_CDA)()
    pitch = craft._inflow_v0(craft.GOV_RAD_S * craft.STUNT_BOOST)
    card = craft_card(ways, craft.ATT_KP, craft.ATT_KD,
                      0.5 * craft.RHO * cda / craft.MASS_KG, pitch, smooth_pole)
    return craft_sphere(craft), pitch, card, lambda have=None: craft_sphere(craft, have)


def flown(route, line_, laps, word, most_m_s, lag=0.0, swing_s=-1.0, drag=-1.0, pitch=-1.0,
          pull_share=-1.0):
    """A row of the laid `line_` for now, by what `route['seen']` says (`aerokin.seen`) - where
    the frame is and goes, the law's spot and heading, the pull its rotors have, the pass's
    seconds, whether it is `spent`: its speed the one the bends ahead allow in its sphere
    (`braked`, read where it is), along the line's way and back onto it, its bend's pull asked
    ahead (`trailed`), no faster than `most_m_s`, its spot kept on the line - the air none of its
    own. The quad's `laps` flown -
    spent, the one it is on - it stands where the line starts, `word`. Where the line's turn
    swings, no faster than the bend's pull goes from one side to the other in the craft's tilt's
    swing (`swing_s`): v^3 a metre of swing is the pull's change a second. No clause: a choice is
    a number of 0 or 1, a bound a least or a most."""
    fresh = {'began': route['at'], 'k': 0, 'v': 0.0, 'asks': 0.0, 'laps': 0, 'gate': 1,
             'of': laps, 'pull': 0.0}
    lap = route.get('lap', fresh)
    lap = route['lap'] = (lap, fresh)[int(lap['began'] != route['at'])]
    seen = route.get('seen', {})
    n, step = len(line_['at']), line_['step']
    dt, heading = seen.get('dt', 0.0), seen.get('heading', 0.0)
    at, vel = seen.get('at', line_['at'][0]), seen.get('vel', (0.0, 0.0, 0.0))
    # the plan's sphere (PULL or craft's own share, FLOOR), come to slowly
    share = (pull_share, PULL)[int(pull_share < 0.0)]
    whole = max(FLOOR * quad.GRAVITY, min(share * seen.get('full', 2.0 * quad.GRAVITY),
                                          seen.get('pull', math.inf)))
    # at a share of all of it a second: of what is left, a stuffy room's spent boards were
    # asked twice what they had for 2 s and the quad flew into a house
    ease = share * seen.get('full', 2.0 * quad.GRAVITY) * dt / EASE_S
    sphere = lap['pull'] = (max(lap['pull'] - ease, min(whole, lap['pull'] + 0.5 * ease)),
                            whole)[int(not lap['pull'])]
    # where the frame is on the line, from where it was on
    s = nearest(line_, at, lap['k'], lap['k'] + int(REACH_M / step))
    lap['of'] = min(lap['of'], (lap['of'], int(s) // n + 1)[int(bool(seen.get('spent')))])
    end = float(lap['of'] * n)
    s = min(end, s)
    k = lap['k'] = int(s)
    here, way = _on(line_['at'], s), _on(line_['way'], s)
    along = max(0.0, sum(float(v) * w for v, w in zip(vel, way)))
    # what the law takes the change of spans the pass to come; lead is measured from s directly
    # so large variable dt steps do not double-count dt over a crest.
    on = min(end, s + along * dt / step)
    lead = min(end, s + (trailed(dt) + lag) * lap['v'] / step)
    # as fast as the bends ahead allow in the craft's sphere, read as much further on as its asked
    # speed trails: a bend at the speed all of the sphere turns it, braked for on what the
    # bend there leaves along its way; to a stand at its finish; sped up on what is left
    # where it is, through the air along its discs
    soon = min(end, lead + SOFT_S * lap['v'] / step)
    drag_k = (drag, 0.5 * quad.RHO * quad.BODY_CDA / quad.MASS_KG)[int(drag < 0.0)]
    sphere_q = round(sphere / SPHERE_QUANT_M_S2) * SPHERE_QUANT_M_S2
    local, allowed, gains = braked(
        line_['laid'], sphere_q, BRAKE, (swing_s, swing())[int(swing_s < 0.0)], drag_k)
    base = int(soon)
    square = (local[base % n], min(local[base % n], allowed[(base + 1) % n]
                                   + gains[(base + 1) % n] * (1.0 - soon % 1.0)))[
        int(min(int(AHEAD_M / step), int(end - soon)) >= 1)]
    most = min(most_m_s, math.sqrt(max(0.0, min(square, 2.0 * STOP * sphere * (end - soon) * step))))
    was, curve = lap['v'], _on(line_['curve'], s)
    pitch_m_s = (pitch, seen.get('pitch', math.inf))[int(pitch < 0.0)]
    sped = (GO * _along(was, _across(was * was, curve, way[1]), sphere, pitch_m_s)
            - quad.GRAVITY * way[1] - drag_k * was * was)
    speed = lap['v'] = max(0.0, min(most, was + sped * dt))
    lap.update(laps=min(lap['of'] - 1, k // n), gate=line_['next'][k % n])
    stood = int((end - s) * step <= STAND_M) * int(
        math.sqrt(sum(float(v) ** 2 for v in vel)) <= STAND_M_S)
    route['holds'] = (route.get('holds', ()), (word,))[stood]
    # its way: the line's, the frame's miss of the line taken back over its look
    to, veer = _on(line_['way'], on), _on(line_['bends'], on)[2]
    look = max(LOOK_M, LOOK_S * speed)
    aim = math.atan2(look * to[0] - (at[0] - here[0]), look * to[2] - (at[2] - here[2]))
    # its heading round to it as the line turns, and its speed along that way
    turn = speed * veer + AIM_K * ((aim - heading + math.pi) % math.tau - math.pi)
    turn = max(-TURN_RAD_S, min(TURN_RAD_S, turn))
    nose = heading + turn * dt
    was_asks = lap['asks']
    lap['asks'] += (speed - was_asks) * min(1.0, dt / SOFT_S)
    gained = float(dt > 0.0) * max(-sphere, min(sphere, (lap['asks'] - was_asks) / max(dt, 1e-12)))
    flat = lap['asks'] * math.hypot(to[0], to[2])
    # the pull the craft's bend takes a lag ahead, over the one where it is: the row's own
    ahead, bent = _on(line_['way'], lead), _on(line_['bends'], lead)[2]
    more = [flat * flat * (bent * a / math.hypot(ahead[0], ahead[2])
                           - veer * b / math.hypot(to[0], to[2]))
            for a, b in ((ahead[2], to[2]), (-ahead[0], -to[0]))]
    # the law's spot onto the line, no further along it from the frame than its slack
    slack = SLACK_M / step
    spot = seen.get('spot', (here[0], here[2]))
    place = _on(line_['at'], max(s - slack, min(s + slack, end, nearest(
        line_, (spot[0], 0.0, spot[1]), k - int(slack), k + int(slack) + 1))))
    c, sn = math.cos(nose), math.sin(nose)
    push = along * along * _on(line_['bends'], lead)[1] + gained * way[1]
    held = push + drag_k * along * along * way[1]
    return dict(RACE, height=here[1], climb=along * way[1], lean=LEAN_OVER * sphere, push=push,
                light=min(RACE['light'], 1.0 + held / quad.GRAVITY - SLACK), x=place[0],
                z=place[2],
                speed=flat * math.cos(aim - nose), slide=flat * math.sin(aim - nose),
                surge=more[0] * sn + more[1] * c, sway=more[0] * c - more[1] * sn,
                turn=math.degrees(turn))


def _card(giver, spool_s=2.5):
    """The course's flight on `giver`'s line: off the quad's pad (`grounds.PADS`) straight into its
    laps on all its sphere, and down on the pad - its descent not held: on its skids 0.25 m off
    its spot in gusts, asked to hold it, a quad leant over and struck."""
    return (('idle', DOWN, 2.0, 0.0, 'fit'), ('spool', PRESSED, spool_s, spool_s, ''),
            ('lap', giver, 0.0, 0.0, 'lapped'), ('level', GRID, 1.5, 1.0, 'held'),
            ('descend', OVER, 1.5, 1.5, ''), ('land', PRESSED, 3.0, 3.0, ''))


#: The quad's course flight on the line laid for it; the helicopter and ornithopter build their
#: own `COURSE_CARD` and `COURSE_SPHERE` via `craft_card` and `craft_sphere`.
CARD = _card(line, 0.60)
