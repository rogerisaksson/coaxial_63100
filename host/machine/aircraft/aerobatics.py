"""The quad's flight before its spectator: a row of setpoints a stage, a routine a card of them.

    route = aerobatics.routine(card)                 # a card's table, at its first row
    name, row = aerobatics.fly(route, now, holds)    # the card's row for now, eased in
    payload = aerokin.step(law, row, frame, dt, pull)    # that row flown: aero/'s payload

The quad's figures are a line its card names (`planned.stages`), a row a figure, each its line's own; the other
crafts' a row of setpoints each. Spent - the pack, the boards' envelopes - the routine comes down from
wherever it is, off a line once that is flown, and waits on the floor until it is fit.
"""
import functools
import itertools
import math
from typing import Any

from machine import libm
from machine.aircraft import planned, quad, runway

#: A figure a row of setpoints: height, m over the floor, and the pace the quad may go there at, m/s,
#: come to and stopped from in a second; climb and push, that height's own rate and pull, m/s
#: and m/s^2 - a row's none, its easing's on the way to it; speed along its heading and slide
#: across it, m/s, surge and sway a pull along and across it over what those speeds' change
#: takes, m/s^2 - a line's bend, asked ahead of it; turn, its heading's, deg/s, and nose, how
#: firmly its nose is held on that heading, 0 to 1 - free, its lean alone turns with it; x and
#: z, its place, m from where it rose, and home, how much its spot goes there, 0 to 1; lean,
#: the pull along the floor it may take, m/s^2 - 39 degrees in a hover; roll and flip,
#: turns/s about its nose and about its wing; light, the least share of gravity its discs lean
#: against, under none pointed down - half in a figure: leant against all of it while asked to
#: fall, the thrust cut for the fall took the pull along the floor with it, over a crest at 0.3
#: of its weight a bend had 0.6 of its pull and the frame ran 1.2 m wide.
_ST, _KIN = quad.STUNTS, quad.KINEMATICS
HOVER = _ST['hover']
#: Full tilt: a height out of reach, at any pace.
SKY = _ST['sky']
#: The stop over the floor, from wherever the quad is: let fall, burned, held. The quad falls free,
#: half its weight on the rotors - 13 m/s, blown 10-13 m off in a gusty wind -, and its burn
#: begins the rotors' spool before the stop on all they have: at the mark in four winds of
#: four. And on the floor: let fall half a metre under it, the skids down and the rotors at
#: their idle.
STOP = _ST['stop']
DOWN = _ST['down']
#: The height a flight's way down is entered from at the most without its setpoints begun anew.
TOP_M = _KIN['envelope']['top_height']
#: Pressed on the floor, the quad's height asked this far under it, m: the skids down, the rotors
#: bearing all but a twentieth of it - where a landing ends and a lift begins.
PRESSED = _ST['pressed']
#: Down to the stop's mark over the quad's spot from wherever it is, at a pace.
OVER = _ST['over']

#: The routine: (name, row, seconds on it at least, seconds eased into it, what it waits for
#: before it leaves). `held`: the frame at its height and its spot, still, its turns whole - where its row is eased to by
#: then, so a row that waits for it is all in by its seconds: left in its ramp, a stand 1.2 m under a line's end was none;
#: `fit`: a pack with more than its reserve in it, the boards' envelopes with their room. A
#: row may be what gives one - `row(route, now)` - where its setpoints are not a figure's but
#: a line's (`aircraft.course`); what it holds itself it leaves in the route's `holds`.


def placed(row, at):
    """The card's `row` flown at `at`, (x, z), m."""
    name, figure, *rest = row
    return (name, dict(figure, x=at[0], z=at[1]), *rest)


def carded(rows, stages):
    """The text's `rows` as a card: its own on the show's pad (`runway.PAD`), where the line it names begins and ends, and of
    that line a row a figure (`stages`)."""
    cut = [figure is None for _name, figure, *_rest in rows].index(True)
    own = [placed(row, runway.PAD) for row in rows[:cut] + rows[cut + 1:]]
    return (*own[:cut], *stages(rows[cut][0]), *own[cut:])


#: What a flight's last row waits for besides its own words: its rotors run down till they stand; what it waits for as they are let go to (`waited`).
SPUN_DOWN, LET_GO = 'spun down', frozenset(('down',))
#: What no craft that was told a figure is while its signal is lost, by whether it is: held. Such a craft stands till the signal is found and only then flies
#: its next figure, or lands: a show is begun on fresh instruments, words are told for minutes on the same, and in 12 s with no fix a height is
#: 0.2 to 0.3 m off. A 700 told down so struck as it landed, 2 flights of 26, and none with its signal.
BLIND = (frozenset(), frozenset(('held',)))

CARD = carded(quad.MANIFEST['routines']['quadcopter'], planned.stages)
#: `spent` among what holds takes the routine to its flight's row of this name, the next before
#: one that waits to be fit - but from one that waits to be fit, on the floor already, and from
#: one that gives its own row: a line ends itself (`aircraft.course`: where the quad is on it, things
#: stand under it).
SPENT_TO = 'descend'


#: A row's setpoints that have a unit, each by the powers of its metres and its seconds, and
#: the routine's own: at a frame of another size they go by its size and its clock (`sized`).
KEYS = {'height': (1, 0), 'pace': (1, -1), 'climb': (1, -1), 'push': (1, -2), 'speed': (1, -1),
        'slide': (1, -1), 'surge': (1, -2), 'sway': (1, -2), 'turn': (0, -1), 'x': (1, 0),
        'z': (1, 0), 'lean': (1, -2), 'roll': (0, -1), 'flip': (0, -1)}
_UNITS = {'TOP_M': (1, 0)}
_BUILT, _ROWS, _CARD = {}, [], []
#: Minimum-jerk quintic s(x) = x^3 (10 - 15 x + 6 x^2) and first/second derivative scales 30, 60.
_EASE_C3, _EASE_C4, _EASE_C5 = 10.0, 15.0, 6.0
_EASE_VEL, _EASE_ACC = 30.0, 60.0
#: `ease`'s own rate, a unit of its mean, by its powers of x: x^2 (PACED[0] - PACED[1] x + PACED[2] x^2).
PACED = (3.0 * _EASE_C3, 4.0 * _EASE_C4, 5.0 * _EASE_C5)
#: A figure's turn's share of r11 squared, read on so many points of its way (`kept_up`).
KEPT_POINTS = 256


def mix(a, b, k):
    """The row `k` of the way from `a` to `b`; a `nose` naming a mode at either end (below 0: inverted, tic-toc,
    side-on) is `b`'s at once - eased from a side-on tic-toc's -2 into a hover's 1, it passed the inverted code."""
    there = {name: a[name] + (b[name] - a[name]) * k for name in a.keys() & b.keys()}
    there['nose'] = (there.get('nose', 1.0), b.get('nose', 1.0))[int(min(a.get('nose', 1.0), b.get('nose', 1.0)) < 0.0)]
    return there


def resized(card, rows):
    """`card`'s seconds and the setpoints of `rows` - [(a row, as built)] - for the frame as
    it is sized: the card. A line's row goes by its own plan."""
    size, clock = quad.scales()
    for row, built in rows:
        row.update({key: built[key] * size ** metres * clock ** seconds
                    for key, (metres, seconds) in KEYS.items()})
    return tuple((name, row, seconds * clock, over * clock, waits)
                 for name, row, seconds, over, waits in card)


def sized():
    """The routine for the frame as `quad.sized` has it: every row's setpoints, this module's and the
    card's own, and its card's seconds."""
    if not _ROWS:
        named = [row for row in globals().values() if isinstance(row, dict) and 'height' in row and row is not KEYS]
        rows = {id(row): row for row in named + [row for _name, row, *_rest in CARD if isinstance(row, dict)]}
        _ROWS.extend((row, dict(row)) for row in rows.values())
        _CARD.append(CARD)
    quad.rescaled(globals(), _UNITS, _BUILT)
    globals()['CARD'] = resized(_CARD[0], _ROWS)     # set for the frame as `rescaled` sets the rest


def ease(x):
    """The share of a move made `x` of the way through its time, at rest and unpulled at both
    ends: the least jerk a move has."""
    x = max(0.0, min(1.0, x))
    return x * x * x * (_EASE_C3 - _EASE_C4 * x + _EASE_C5 * x * x)


def paced(x):
    """The rate a figure turns at `x` of the way through its seconds, a unit of its mean: `ease`'s own,
    at rest at both ends and its turn whole; none told (`x` < 0), its mean throughout."""
    told, x = float(x >= 0.0), min(1.0, max(0.0, x))
    return told * x * x * (PACED[0] - PACED[1] * x + PACED[2] * x * x) + (1.0 - told)


def accel(x):
    """The acceleration of `paced` at `x` of the way through a unit span: `ease`'s second derivative; none told (`x` < 0), 0."""
    told, x = float(x >= 0.0), min(1.0, max(0.0, x))
    return told * _EASE_ACC * x * (1.0 - x) * (1.0 - 2.0 * x)


@functools.lru_cache(maxsize=64)
def kept_up(turns):
    """A paced figure's thrust a unit of the even turn's (twice gravity by r11), solved over its
    `min(1, paced)` entry-and-exit ramp so mean vertical lift matches gravity across `turns` eased
    whole turns; no turn, the even one's."""
    ups = [libm.cos(math.tau * turns * ease((k + 0.5) / KEPT_POINTS)) for k in range(KEPT_POINTS)]
    c2 = [v * v for v in ups]
    ksh = [min(1.0, paced((k + 0.5) / KEPT_POINTS)) for k in range(KEPT_POINTS)]
    num = 1.0 - sum((1.0 - s) * c for s, c in zip(ksh, c2)) / KEPT_POINTS
    den = 2.0 * sum(s * c for s, c in zip(ksh, c2)) / KEPT_POINTS
    return (1.0, num / max(den, 1e-12))[int(turns > 0.0)]


#: Ease ramp bounds (unitless share of a threshold): velocity band `[0.8, 1.2]` and torque-cap fade `[0.8, 1.0]`.
BAND_LO, BAND_SPAN = 0.8, 0.4
CAP_LO, CAP_SPAN = 0.8, 0.2
#: Opposing-turn damping scale, rad^2/s: smooths heading reversal against ground-track error.
OPP_RATE = 0.05


def eased(was, row, into, seconds):
    """The row `into` s of the way from `was` to `row`, eased over `seconds` - none, it is
    there -, its height's own rate and pull on it."""
    over = max(seconds, 1e-12)
    x, span = max(float(seconds <= 0.0), min(1.0, into / over)), row['height'] - was['height']
    there = dict(mix(was, row, ease(x)), climb=span * _EASE_VEL * x * x * (1.0 - x) ** 2 / over,
                 push=span * _EASE_ACC * x * (1.0 - x) * (1.0 - 2.0 * x) / (over * over))
    return (there, dict(row))[int(x >= 1.0)]


def _way_down(card, row):
    """The row a flight spent at `row` goes to: the pad it is still on, where its rotors are being started - sent down from
    there it was in its descent, on the floor, a rotor not driven -; off it the SPENT_TO's of the flight `row` is in and
    ahead of it, or None: a flight is the rows up to the next that waits to be fit. Sought to the card's end, a pack spent
    on the first flight's way down went on to the second's, and its flight was never flown."""
    if 'turning' in card[row][4].split():
        return max((k for k in range(row) if 'fit' in card[k][4].split()), default=None)
    for k in range(row + 1, len(card)):
        if 'fit' in card[k][4].split():
            return None
        if card[k][0] == SPENT_TO:
            return k
    return None


def pads(card):
    """The rows a `card`'s flights begin at: those that wait to be fit."""
    return list(itertools.compress(range(len(card)), ('fit' in waits.split() for *_row, waits in card)))


def _upright(row):
    """Whether the card's `row` is held the right way up in the air: a figure broken off is caught there."""
    _name, figure, _seconds, _over, waits = row
    return 'held' in waits.split() and isinstance(figure, dict) and figure.get('nose', 1.0) >= 0.0 and figure['height'] > STOP['height']


def _caught(card, row):
    """The row a figure broken off at `row` goes to: the next of its flight that is held the right way up, or None - from one such none, nor from the last."""
    after = next((k for k in range(row, len(card)) if _upright(card[k]) or 'fit' in card[k][4].split()), row)
    return (None, after)[int(after > row and _upright(card[after]))]


def _off_pad(ways, words_per):
    """The rows `ways` of each row, none (-1) where it has none or waits to be fit: a craft on its pad is sent nowhere."""
    return [(-1, way)[int(way is not None and 'fit' not in w)] for way, w in zip(ways, words_per)]


def _lapped(words_per):
    """Whether each row's flight - its rows from one that waits to be fit to the next - waits for laps of a line."""
    floors = [0] + [k for k, w in enumerate(words_per) if 'fit' in w and k > 0] + [len(words_per)]
    return tuple(on for a, b in zip(floors, floors[1:]) for on in [any('lapped' in w for w in words_per[a:b])] * (b - a))


def _ended(words_per, after):
    """What each row waits for, by its own words: the last of a flight, before one that waits to be fit - the row flown `after`
    it -, for its rotors to stand too."""
    return [(own, own | {SPUN_DOWN})[int('fit' in words_per[k] - own)] for own, k in zip(words_per, after)]


def laid(card, again=0):
    """A card as its table, a column a thing a pass asks of a row: its name; what gives its
    setpoints for now - a figure eased in from the row left, a line's own giver -; its
    seconds; what it waits for, a flight's last row for its rotors to stand; the row flown after it, the last one's `again`: the
    rows before that are flown once; the ground it is flown on, whether that is a course's and whether its flight is
    one of those; the row a spent flight goes to from it, or none (-1): from a
    figure that does not wait to be fit; the one a flight too weak for its row goes to, from a line's too; and the one a figure broken off
    is caught at (`_caught`)."""
    figures = [isinstance(row, dict) for _name, row, *_rest in card]
    words_per = [frozenset(waits.split()) for *_rest, waits in card]
    after, lined = [*range(1, len(card)), again], _lapped(words_per)
    out, caught = (_off_pad([of(card, k) for k in range(len(card))], words_per) for of in (_way_down, _caught))
    return {'_card': card,
            'name': [name for name, *_rest in card],
            'give': [(row, lambda route, now, row=row, over=over: eased(
                route['was'], row, now - route['at'], over))[int(figure)]
                for (_name, row, _seconds, over, _waits), figure in zip(card, figures)],
            'seconds': [seconds for _name, _row, seconds, *_rest in card],
            'waits': _ended(words_per, after),
            'next': after,
            'lined': lined,
            'ground': [(laps, r < again) for r, laps in enumerate(lined)],
            'down': [(-1, way)[int(figure)] for way, figure in zip(out, figures)],
            'out': out, 'caught': caught}


def begun(route, row, now) -> dict[str, Any]:
    """`route` at its card's `row` from `now`, nothing else of what it held kept - a lap, a line's clock, what a row waited
    for, a landing -: its card and that card's table (`laid`), the row left and the row flown last."""
    card, plan, there = route['card'], route['plan'], route['card'][row][1]
    route.clear()
    route.update(row=row, at=now, was=dict(there), flown=dict(there), landed=0, card=card, plan=plan)
    return route


def routine(card, again=0) -> dict[str, Any]:
    """A routine at its first row (`begun`), come round to its card's row `again` (`laid`)."""
    return begun({'card': card, 'plan': laid(card, again)}, 0, 0.0)


def ground(route):
    """The ground `route` is flown on (`laid`): on another than the row before, the craft is put on its spot there."""
    return route['plan']['ground'][route['row']]


def told(route):
    """Whether `route` flies one of the flights before the row its card comes round to: what its craft was told, once."""
    return ground(route)[1]


def waited(route):
    """What the row flown waits for: a flight's last, its craft landed (`fly`), 'down' too - its rotors are let go, and the card goes
    on, to another ground maybe, once they stand. Put there at their idle, they stopped between two pictures, their sound cut."""
    return route['plan']['waits'][route['row']] | (frozenset(), LET_GO)[route['landed']]


def fly(route, now, holds=('held', 'fit'), turning=True, still=True) -> tuple[str, dict[str, Any]]:
    """(the figure's name, its row for `now`): `route` moved on where its row's seconds are up
    and all it waits for is among `holds` or what its row held last pass - or to its flight's
    SPENT_TO's row, `spent` among `holds`, or `weak` among what a line's row held: the rotors
    have not the pull for it -, or, `short` among `holds`, to where a figure broken off is caught, then its row's setpoints for now, a figure's
    eased in from the row flown last over its own seconds. `turning` whether the rotors are all driven, as ideal
    ones are: a spool is left once they are; `still` whether they all stand: a landing is. A move is a number of 0 or 1: no clause a kind of row."""
    plan, row = route['plan'], route['row']
    down = max(int('spent' in holds) * int(plan['down'][row] >= 0),
               int('weak' in route.get('holds', ())) * int(plan['out'][row] >= 0))
    held = {*holds, *route.get('holds', ()), ('', 'turning')[int(turning)]} - BLIND[int(told(route)) * int(route.get('seen', {}).get('lost', False))]
    waits, up = plan['waits'][row], int(now - route['at'] >= plan['seconds'][row])
    landed = max(route['landed'], up * int(waits - held == {SPUN_DOWN}))    # all its own words held once: let go of, it is not started again
    broken = (1 - down) * int('short' in holds) * int(plan['caught'][row] >= 0)
    on = (1 - down) * (1 - broken) * up * (int(waits <= held), int(still))[landed]
    moved = down + broken + on
    row = down * plan['out'][row] + broken * plan['caught'][row] + on * plan['next'][row] + (1 - moved) * row
    flown = route['flown']
    abort = (down + broken) * (int(flown.get('roll', 0.0) != 0.0) | int(flown.get('flip', 0.0) != 0.0)
                    | int(flown.get('height', 0.0) > TOP_M))
    target = route['card'][row][1]
    was = dict((flown, target)[abort * int(isinstance(target, dict))])
    route.update(row=row, at=(route['at'], now)[moved], was=(route['was'], was)[moved],
                 holds=(route.get('holds', ()), ())[moved], landed=(1 - moved) * landed)
    route['flown'] = here = plan['give'][row](route, now)
    seconds = plan['seconds'][row]                # a figure's turns, paced and its thrust kept as its row's `kept` asks
    turns = int(isinstance(target, dict)) * (abs(here.get('flip', 0.0)) + abs(here.get('roll', 0.0))) * seconds
    here = (here, dict(here, through=min(1.0, (now - route['at']) / max(seconds, 1e-12)),
                       span=seconds, kappa=kept_up(round(turns, 3)) * here.get('kept', 1.0)))[int(turns > 0.0)]
    return plan['name'][row], here
