"""The course: gates in the air among trees, houses and cars, a lap a line flown as rows.

    route = aerobatics.routine(course.CARD)        # on the floor, its laps ahead
    route['seen'] = aerokin.seen(law, sky.state(), dt, pull, top)    # what the line's rows go by
    name, row = aerobatics.fly(route, now, holds)  # the card's row, or the line's for now

The quad's flight is one line, solved whole and flown by its own time (`raced`). The helicopter's and the ornithopter's laps are a closed
curve through every gate along its heading, a Hermite span a gate, each on its own crossings (`track`,
`flown`): the craft flown along it as fast as its plan's sphere lets it, pointed wherever it must - down,
where a dive is faster than a fall: each bend at the speed its sphere turns it, braked for ahead of it.
The course's gates and what stands about it are `grounds`'.
"""
import functools
import itertools
import math
from typing import Any, NamedTuple

from machine.aircraft.aerobatics import DOWN, HOVER, OVER, PRESSED, resized
from machine.aircraft import course_line as _cl, grounds, quad, raced
from machine.carried import carrying

#: The laps; a craft's line: a span's tangents this much of its chord, sampled every DS m. And how it crosses each gate,
#: a row a gate (`course_line.HELI_WAYS`, `ORNI_WAYS`), the first as it stands: turned off the gate's
#: heading, degrees; its tangent there, of TENSION's; where across and up its opening, m off its middle - its
#: apex. The line rises through a gate SLOPE of the way from the gate before it to the one after, the
#: first level: level through each, a climb of 3.5 m in 12.5 was an S of 10 m/s^2 up and down at
#: 10 m/s. The places across and up are laid by flight: each moved by what the frame crossed its gate
#: off the searched line's own crossing, till it was 0.01 m rms.
TENSION, DS, SLOPE, LAPS = 0.942, 0.25, 1.085, raced.LAPS
HELI_WAYS, ORNI_WAYS = _cl.HELI_WAYS, _cl.ORNI_WAYS
HELI_WAYS_G, ORNI_WAYS_G = _cl.HELI_WAYS_G, _cl.ORNI_WAYS_G

#: The plan (raw - a dive pushed inverted, no level flight kept): a sphere about gravity, a share of what the
#: rotors pull on the flight's clamp - no more than they have (`aerokin.seen`) -, the thrust v^2 k + a t + g up
#: wherever that points. A bend takes what its speed asks across; it is braked for BRAKE and sped out of
#: GO of what is left along its way, the air through the discs taking their thrust (`quad.inflow`), the slope and
#: the drag theirs; braked to its finish on STOP of it; the sphere comes down to what they have in EASE_S and
#: back in twice that; a bend's pull swings from one side to the other in its tilt's own swing at the fastest
#: (`swing`); the sphere FLOOR of gravity at the least.
BRAKE, GO, EASE_S, STOP, FLOOR, SPHERE_QUANT_M_S2 = 0.755, 0.708, 2.0, 0.469, 1.1, 0.02

#: The frame's place on the line is looked for REACH_M on from the last; the law's spot is kept on
#: the line, SLACK_M from that place along it at most; a bend's pull is asked ahead of it by what
#: the frame trails one (`trailed`); the frame's miss of the line is taken back over LOOK_S of its
#: speed, LOOK_M at least. The law's heading comes round to its way at AIM_K, 1/s, no faster than
#: TURN_RAD_S, and its lean turns with it. The craft stands STAND_M from its finish, this slow.
#: The speed it asks comes to the plan's over SOFT_S, the plan looked up as much further
#: on: it stepped from its way out of a bend to its brake for the next, 14 m/s^2 in a pass.
REACH_M, SLACK_M, LOOK_S, LOOK_M, SOFT_S = 3.0, 2.0, 0.191, 3.0, 0.217
AIM_K, TURN_RAD_S, STAND_M, STAND_M_S = 5.0, math.tau, 0.6, 0.5

#: The lap's rows: the hover's, at any pace up and down, its nose free; the lean a row may take
#: this much of the pull it is planned on; its discs point down as far as its line asks - the
#: drag's part in it - and SLACK of gravity past that.
RACE, LEAN_OVER, SLACK = dict(HOVER, pace=100.0, nose=0.0), 1.5, 0.284
#: On the grid: the craft over its spot in the first gate.
GRID = dict(HOVER, height=grounds.GATES[0][1])


#: The course's constants that have a unit, each by the powers of its metres and seconds:
#: for a frame of another size the course is as much larger (`grounds.sized`) and its plan goes
#: by that frame's clock (`sized`); its shares and angles are any frame's.
_UNITS = {'DS': (1, 0),
          'REACH_M': (1, 0), 'SLACK_M': (1, 0), 'LOOK_M': (1, 0), 'STAND_M': (1, 0),
          'EASE_S': (0, 1), 'SOFT_S': (0, 1),
          'LOOK_S': (0, 1), 'AIM_K': (0, -1), 'TURN_RAD_S': (0, -1), 'STAND_M_S': (1, -1)}
_BUILT, _SET, _ROWS, _LAID, _LINES = {}, {}, [], itertools.count(), {}


def sized():
    """The course for the frame as `quad.sized` has it, its grounds `sized` first: its plan's
    lengths and times, its rows and its card's seconds; the line laid again."""
    if not _SET:
        _SET.update(CARD=CARD)
        _ROWS.extend((row, dict(row)) for row in (RACE, GRID))
    quad.rescaled(globals(), _UNITS, _BUILT)
    globals()['CARD'] = resized(_SET['CARD'], _ROWS)     # set for the frame as `rescaled` sets the rest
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


class Solved(NamedTuple):

    """A craft's own lap solved whole (`raced.kept_lap`), in place of its crossings: its places, and where along them it crosses
    each gate."""

    at: tuple
    marks: tuple


@functools.lru_cache(maxsize=16)
def track(ways=None) -> dict[str, Any]:
    """The course's line through its gates (`laid`): the quad's kept lap, a craft's own (`Solved`), or its own crossings `ways`
    (`HELI_WAYS`, `ORNI_WAYS`), smoothed."""
    if ways is None or isinstance(ways, Solved):
        return laid(*(ways or raced.kept_lap(*raced.own())))
    fine, marks, gates = [], [], grounds.GATES
    count = len(gates)
    rises = [SLOPE * (gates[(i + 1) % count][1] - gates[i - 1][1]) / (
        math.dist(gates[i - 1][:3:2], gates[i][:3:2])
        + math.dist(gates[i][:3:2], gates[(i + 1) % count][:3:2])) if i else 0.0
        for i in range(count)]
    cross = [(x + across * math.cos(math.radians(heading)), y + up,
              z - across * math.sin(math.radians(heading)), heading + turn, tension, rise)
             for (x, y, z, heading, _size), (turn, tension, across, up), rise
             in zip(gates, ways, rises)]
    for i, gate in enumerate(cross):
        marks.append(len(fine))
        fine += [_span(gate, cross[(i + 1) % len(cross)], u / 64.0) for u in range(64)]
    from machine.aircraft import sweep
    return sweep.smoothed(laid(fine, marks))


def laid(fine, marks):
    """The closed line through `fine`, a sample every DS m round it: {'at': its points, 'way':
    its unit tangents, 'bends': its (curvature, 1/m, its slope's own, 1/m, its bearing's turn,
    rad/m), 'curve': its way's turn, a vector, 1/m, 'swings': what that changes by a metre,
    1/m^2, 'gates': where each gate is along it, m (`marks` where along `fine`), 'next': the
    gate flown to from each sample, 'length', 'step', 'laid': which laying of it this is}."""
    at, run, length = _cl.even(fine, DS)
    n = len(at)
    step = length / n
    way, bends, curve, swings = _cl.bent(at, step)
    where = [run[m] for m in marks]
    turns = tuple(c[0] * c[0] + c[1] * c[1] + c[2] * c[2] for c in curve)
    cys = tuple(c[1] for c in curve)
    rises = tuple(w[1] for w in way)
    free_n = tuple(1.0 - r * r for r in rises)
    out = {'at': at, 'way': way, 'bends': bends, 'curve': curve, 'swings': swings,
           'turns': turns, 'cys': cys, 'rises': rises, 'free_n': free_n,
           'length': length, 'step': step, 'gates': where, 'laid': next(_LAID),
           'next': [next((g for g, mark in enumerate(where) if mark > j * step), 0)
                    for j in range(n)]}
    while len(_LINES) >= 32:
        _LINES.pop(next(iter(_LINES)))
    _LINES[out['laid']] = out
    return out


def trailed(dt):
    """What the frame trails a pull asked of it by beside its own lag (`course_line.lag_of`), s, a row of `dt`: half
    the pass its row is blended over, less the core's first step."""
    return 0.5 * dt - quad.STEP_S


_on, nearest = _cl.on, _cl.nearest
_across, _fastest = _cl.across, _cl.fastest
correction_reserve = _cl.correction_reserve


@functools.lru_cache(maxsize=16)
def braked(laid, sphere, brake, swing_s, drag_k):
    """The line's speeds in a `sphere`, a row a sample, computed once a sphere for the line as
    `laid`: (v^2 its bend and its swing allow there, in a bend that falls no faster than the pull
    left along its way holds the craft; v^2 allowed there, what is ahead braked
    for on `brake` of what its bend leaves along its way, the slope's and the drag's in it;
    what that braking gains of v^2 a sample back). Run a lap back from its slowest bend, that
    nothing ahead of it slows: so it holds however far on a bend is braked for."""
    line_ = _LINES[laid]
    n, step = len(line_['at']), line_['step']
    g = quad.GRAVITY
    g2, sp2, swung, two_b_step = g * g, sphere * sphere, 2.0 * sphere / swing_s, 2.0 * brake * step
    turns, cys, rises, free_n, swings = (
        line_['turns'], line_['cys'], line_['rises'], line_['free_n'], line_['swings'])
    sqrt, inf, min_, max_ = math.sqrt, math.inf, min, max
    local = [0.0] * n
    for k in range(n):
        tk = turns[k]
        lk = g * cys[k]
        fb = g2 * free_n[k]
        fk_bend = ((sqrt(max_(0.0, lk * lk - tk * (fb - sp2))) - lk) / max_(tk, 1e-300), inf)[int(tk < 1e-12)]
        # the whole pull with what holds its speed in it: across, and against the slope along
        fall = g * rises[k]
        th, lh = tk + drag_k * drag_k, lk + fall * drag_k
        fk_held = (sqrt(max_(0.0, lh * lh - th * (g2 - sp2))) - lh) / max_(th, 1e-300)
        sw = swings[k]
        sv = (inf, (swung / max_(sw, 1e-300)) ** (2.0 / 3.0))[int(sw > 0.0)]
        local[k] = min_((fk_bend, fk_held)[int(fall + drag_k * fk_bend < 0.0)], sv)
    allowed, gains, square = [0.0] * n, [0.0] * n, inf
    slowest = min(range(n), key=local.__getitem__)
    for j in range(slowest + n, slowest, -1):
        k = j % n
        square = min_(square, local[k])
        ac2 = square * square * turns[k] + 2.0 * square * g * cys[k] + g2 * free_n[k]
        ac = sqrt(max_(0.0, ac2))
        along = sqrt(max_(0.0, sp2 - ac * ac)) + g * rises[k] + drag_k * square
        gk = two_b_step * max_(0.0, along)
        allowed[k], gains[k] = square, gk
        square += gk
    return local, allowed, gains


_along = _cl.along


def craft_sphere(craft, have=None, laid_g=math.inf):
    """Course acceleration sphere, m/s^2, for a decoupled-torque craft (`helicopter`,
    `ornithopter`): what it has less its law's wind and outer-loop correction reserve, at least
    FLOOR of gravity, at the most the sphere its crossings were laid on, `laid_g` g."""
    return _cl.craft_sphere(craft, FLOOR, have, laid_g)


#: What a craft's rotors have to come up to their speed in on the pad, s, where the craft states none (`craft_setup`).
SPOOL_S = 2.5


class Flier(NamedTuple):

    """What a line is flown by (`flown`): what a craft's own attitude trails its ask by, s; how long its pull takes from one
    side to the other, s; its drag, 1/m; the air along its axis its pull is gone at, m/s; the share of its pull its plan's
    sphere takes; what of what a bend leaves of that it brakes on, and speeds up on."""

    lag: float
    swing_s: float
    drag: float
    pitch: float
    share: float = 1.0
    brake: float = BRAKE
    go: float = GO


def flier(craft, smooth_pole=0.0, laid_m_s=math.inf):
    """The `Flier` of a decoupled craft's airframe `craft` with an SO(3) prefilter at `smooth_pole`, rad/s, no faster down
    than `laid_m_s`: what its attitude trails its ask by and how long its pull takes round its loop's, but where the craft states them."""
    cda = getattr(craft, 'wing_cda', lambda: craft.BODY_CDA)()
    trails, swings = (getattr(craft, key, own) for key, own in (('TRAILS_S', _cl.lag_of(craft.ATT_KP, craft.ATT_KD)), ('SWINGS_S', _cl.swing_of(craft.ATT_KP, craft.ATT_KD))))
    return Flier(_cl.lag_of(1.0, trails, smooth_pole), swings,
                 0.5 * craft.RHO * cda / craft.MASS_KG,
                 min(craft.inflow_v0(craft.GOV_RAD_S * craft.STUNT_BOOST), laid_m_s), 1.0, *getattr(craft, 'COURSE_SHARES', (BRAKE, GO)))


def craft_card(ways, by, spool_s=SPOOL_S):
    """The course's flight of a craft on its own laid crossings `ways`, flown by `by` (`Flier`) on the full sphere passed in
    `seen['pull']`, off its pad after `spool_s`."""
    def giver(route, _now):
        """The lap's row for now."""
        return flown(route, track(ways), LAPS, 'lapped', by)

    return carded(carrying(giver, ways=ways, by=by), spool_s)


def craft_setup(craft, ways, smooth_pole, laid_g=math.inf):
    """`(FLIER, COURSE_SPHERE, COURSE_CARD, course_sphere)` for a decoupled craft airframe `craft` with an SO(3) prefilter at
    `smooth_pole`, rad/s: what its lines are flown by (`flier`), and its course on its dedicated crossings `ways`."""
    by = flier(craft, smooth_pole)
    card = craft_card(ways, by, getattr(craft, 'SPOOL_S', SPOOL_S))
    return by, craft_sphere(craft, None, laid_g), card, lambda have=None: craft_sphere(craft, have, laid_g)


def _sphered(lap, seen, dt, share):
    """The plan's sphere, m/s^2, of `lap` `dt` s on: the craft's `share` of its pull, FLOOR at the least, come to slowly."""
    full = max(FLOOR * quad.GRAVITY, min(share * seen.get('full', 2.0 * quad.GRAVITY),
                                         seen.get('pull', math.inf)))
    # at a share of all of it a second: of what is left, a stuffy room's spent boards were
    # asked twice what they had for 2 s
    ease = share * seen.get('full', 2.0 * quad.GRAVITY) * dt / EASE_S
    sphere = lap['pull'] = (max(lap['pull'] - ease, min(full, lap['pull'] + 0.5 * ease)),
                            full)[int(not lap['pull'])]
    return sphere


def quantized(sphere):
    """`sphere`, m/s^2, as a table of speeds is laid for it (`braked`): one every SPHERE_QUANT_M_S2."""
    return round(sphere / SPHERE_QUANT_M_S2) * SPHERE_QUANT_M_S2


def _allowed(line_, sphere, by, soon, end):
    """v^2 the line lets the frame have `soon` samples along it, short of its `end`: what its bend there takes of the
    `sphere`, and what the next sample's does, braked for (`braked`) as `by` does."""
    n = len(line_['at'])
    local, allowed, gains = braked(line_['laid'], quantized(sphere), by.brake, by.swing_s, by.drag)
    base = int(soon)
    return (local[base % n], min(local[base % n], allowed[(base + 1) % n]
                                 + gains[(base + 1) % n] * (1.0 - soon % 1.0)))[int(end - soon >= 1.0)]


def _lap_of(route, laps):
    """The route's lap: the one it is on, or a fresh one of `laps` where the route's row began since."""
    fresh = {'began': route['at'], 'k': 0, 'v': 0.0, 'asks': 0.0, 'laps': 0, 'gate': 1,
             'of': laps, 'pull': 0.0}
    lap = route.get('lap', fresh)
    lap = route['lap'] = (lap, fresh)[int(lap['began'] != route['at'])]
    return lap


def _turned(to, veer, speed, at, here, heading):
    """(the way to fly, rad, the heading's turn, rad/s) of a frame at `at` by its line's place `here`: the line's way `to`
    with the frame's miss of the line taken back over its look, its heading round to it as the line turns (`veer`)."""
    look = max(LOOK_M, LOOK_S * speed)
    aim = math.atan2(look * to[0] - (at[0] - here[0]), look * to[2] - (at[2] - here[2]))
    turn = speed * veer + AIM_K * ((aim - heading + math.pi) % math.tau - math.pi)
    return aim, max(-TURN_RAD_S, min(TURN_RAD_S, turn))


def _placed(line_, spot, s, k, end):
    """The line's point nearest the law's `spot` (x, z), no further along it from the frame, `s` samples on, than its
    slack."""
    slack = SLACK_M / line_['step']
    return _on(line_['at'], max(s - slack, min(s + slack, end, nearest(
        line_, (spot[0], 0.0, spot[1]), k - int(slack), k + int(slack) + 1))))


def flown(route, line_, laps, word, by, most_m_s=math.inf):
    """A row of the laid `line_` for now, flown by `by` (`Flier`) and by what `route['seen']` says
    (`aerokin.seen`) - where the frame is and goes, the law's spot and heading, the pull its rotors have,
    the pass's seconds, whether it is `spent`: its speed the one the bends ahead allow in its sphere
    (`braked`, read where it is), along the line's way and back onto it, its bend's pull asked
    ahead (`trailed`), no faster than `most_m_s`, its spot kept on the line - the air none of its
    own. `laps` of the line flown - spent, the one the frame is on - the frame stands where it starts, `word`. Where the
    line's turn swings, no faster than the bend's pull goes from one side to the other in the craft's
    tilt's swing: v^3 a metre of swing is the pull's change a second. No clause: a choice is
    a number of 0 or 1, a bound a least or a most."""
    lap = _lap_of(route, laps)
    seen = route.get('seen', {})
    n, step = len(line_['at']), line_['step']
    dt, heading = seen.get('dt', 0.0), seen.get('heading', 0.0)
    at, vel = seen.get('at', line_['at'][0]), seen.get('vel', (0.0, 0.0, 0.0))
    sphere = _sphered(lap, seen, dt, by.share)
    # where the frame is on the line, from where it was on
    s = nearest(line_, at, lap['k'], lap['k'] + int(REACH_M / step))
    lap['of'] = min(lap['of'], (lap['of'], int(s) // n + 1)[int(bool(seen.get('spent')))])
    end = float((lap['of'] - 1) * n) + line_.get('ends', float(n))      # a line's own end, or where it begins
    s = min(end, s)
    k = lap['k'] = int(s)
    here, way = _on(line_['at'], s), _on(line_['way'], s)
    along = max(0.0, sum(float(v) * w for v, w in zip(vel, way)))
    # what the law takes the change of spans the pass to come; lead is measured from s directly
    # so large variable dt steps do not double-count dt over a crest.
    on = min(end, s + along * dt / step)
    lead = min(end, s + (trailed(dt) + by.lag) * lap['v'] / step)
    # as fast as the bends ahead allow in the craft's sphere, read as much further on as its asked
    # speed trails: a bend at the speed all of the sphere turns it, braked for on what the
    # bend there leaves along its way; to a stand at its finish; sped up on what is left
    # where it is, through the air along its discs
    soon = min(end, lead + SOFT_S * lap['v'] / step)
    drag_k = by.drag
    square = _allowed(line_, sphere, by, soon, end)
    most = min(most_m_s, math.sqrt(max(0.0, min(square, 2.0 * STOP * sphere * (end - soon) * step))))
    was, curve = lap['v'], _on(line_['curve'], s)
    sped = (by.go * _along(was, _across(was * was, curve, way[1]), sphere, by.pitch)
            - quad.GRAVITY * way[1] - drag_k * was * was)
    speed = lap['v'] = max(0.0, min(most, was + sped * dt))
    lap.update(laps=min(lap['of'] - 1, k // n), gate=line_['next'][k % n])
    stood = int((end - s) * step <= STAND_M) * int(
        math.sqrt(sum(float(v) ** 2 for v in vel)) <= STAND_M_S)
    route['holds'] = (route.get('holds', ()), (word,))[stood]
    to, veer = _on(line_['way'], on), _on(line_['bends'], on)[2]
    aim, turn = _turned(to, veer, speed, at, here, heading)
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
    place = _placed(line_, seen.get('spot', (here[0], here[2])), s, k, end)
    c, sn = math.cos(nose), math.sin(nose)
    push = along * along * _on(line_['bends'], lead)[1] + gained * way[1]
    held = push + drag_k * along * along * way[1]
    return dict(RACE, height=here[1], climb=along * way[1], lean=LEAN_OVER * sphere, push=push,
                light=min(RACE['light'], 1.0 + held / quad.GRAVITY - SLACK), x=place[0],
                z=place[2],
                speed=flat * math.cos(aim - nose), slide=flat * math.sin(aim - nose),
                surge=more[0] * sn + more[1] * c, sway=more[0] * c - more[1] * sn,
                turn=math.degrees(turn))


#: Down from a craft's laps: level over its spot in the first gate, to the stop's mark, onto its pad (`grounds.PADS`) - the
#: descent not held: on its skids 0.25 m off its spot in gusts, asked to hold it, a craft leant over and struck. The
#: quad's line ends in that gate: held there, it lands.
_LEVEL = (('level', GRID, 1.5, 1.0, 'held'), ('descend', OVER, 1.5, 1.5, ''), ('land', PRESSED, 3.0, 3.0, ''))


def carded(giver, spool_s=SPOOL_S, down=_LEVEL, ends='lapped'):
    """The course's flight on `giver`'s line: off its pad straight into its laps on all its sphere, till it `ends`, and
    `down`; its rotors' speed asked over SPOOL_S at the most of the `spool_s` they have to come to it."""
    return (('idle', DOWN, 2.0, 0.0, 'fit'), ('spool', PRESSED, spool_s, min(spool_s, SPOOL_S), 'turning'),
            ('lap', giver, 0.0, 0.0, ends), *down)


#: The quad's course flight; the helicopter and ornithopter build their own `COURSE_CARD` and `COURSE_SPHERE`
#: (`craft_setup`).
CARD = carded(raced.line, 0.60, (('land', PRESSED, 2.6, 2.6, ''),), 'lapped held')
