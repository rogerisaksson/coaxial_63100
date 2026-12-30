"""What a craft can be told to fly, one figure after another off its pad, and how it goes back.

    rep = repertoire.of(flown)                           # read off the card the flight's module `flown` flies
    move = repertoire.heard(rep, told, route, 'roll')    # what the craft of `route` is told now, and where that takes it (`Move`)
    move = repertoire.went(rep, told, route)             # ... after a pass of its route, None where nothing changed
    card, again, needs = repertoire.laid(rep, move.told)     # the card flown then: `aerobatics.laid(card, again)`
    word = repertoire.meant('do a double flip', rep.acts)    # the act a prompt's plain words name, or None

Each figure of a show is flown by itself from over the pad back to there (`Act.rows`), so any follows any: off the pad, out, the
figure, back over the pad, the next. Nothing more told, the craft lands, waits for a word and goes back to its program, the show
and the course by turns; one that flies on its wing waits in the air, on rounds of its field (the flight's `ROUNDS`), and then
lands. A figure is what its show flies between two stands (`cut`); one the show does not cut free - of a line solved whole, or
begun where another ends - has rows of its own (`ALONE`).

What is told stands ahead of the program in the card, and the card comes round to the program's first row: the way back is the
card itself. What a word does depends on where the craft is, a row of one table (JUMPS).
"""
import re
from typing import Any, NamedTuple

from machine.aircraft import aerobatics, runway

#: What is told that is no figure: the show from its start, the course, the program the craft flies untold - both by turns.
SHOW, COURSE, PROGRAM = 'show', 'course', 'program'
#: The stage a craft waits at once all it was told is flown, and how long at the least, s: a next word's time.
WAIT, WAIT_S = 'wait', 8.0
#: A show's rows by name: the last that takes its craft off the pad; the stand over it a figure is come from and gone back to,
#: the first of these it has; those that bring it down.
LIFT, OVER, WAY_DOWN = 'lift', ('level', 'descend'), ('circuit', 'final', 'descend', 'land')
#: The stage of that stand in a told flight.
OVER_PAD = 'over the pad'
#: What a stand has none of: a turn about any axis, a way it goes.
MOVES = ('flip', 'roll', 'turn', 'speed', 'slide')
#: The show's stand over home, for a figure flown on the spot where the one before it says no place; its way home, braked there; its
#: row that stops a craft dead off its wing, onto its propeller.
CATCH, HOME, STOPS = 'catch', 'home', 'wall'
#: A stand so many times as high as the highest the show holds its craft on is a climb, a figure's own.
CLIMBS = 2.0

#: What can be told, in an operator's words, under the headings of a page's help: the model reads them beside the name. A figure with none
#: here is a way between two.
KINDS: dict[str, dict[str, str]] = {
    'ON THE SPOT': {
        'flip': 'one flip, a somersault, nose over tail',
        'roll': 'one roll, sideways about its long axis',
        'double-flip': 'two flips on end, two somersaults, nose over tail',
        'double-roll': 'two rolls on end, sideways',
        'snap-roll': 'one roll, snapped round as fast as it goes',
        'rifle-roll': 'two quick rolls at speed, straight on as a bullet spins',
        'flick': 'half a flip and straight back again',
        'cube': 'four half turns over, sideways and nose over tail by turns',
        'slash': 'a flip and a spin at once',
        'lomcevak': 'a wild tumble, over and over: a flip, a roll and a spin at once',
        'waterfall': 'tumbles tail over nose on the spot, falling as it goes',
        'pirouette': 'spins round on the spot, upright',
        'box-turn': 'half a spin on the spot, snapped round',
        'piro-inv': 'spins round on the spot, upside down',
        'piro-dive': 'spins round upside down after its dive',
        'piro-flip': 'a flip while it spins round, a piro-flip',
        'piro-flips': 'flip after flip while it spins round',
        'tic-toc': 'rocks to and fro on its edge on the spot, as a clock ticks',
        'side-toc': 'rocks to and fro on its edge, seen from the side',
        'chaos': 'rocks to and fro on its edge while it spins round',
        'wing-rock': 'rocks its wings to and fro on the spot',
        'inverted': 'hovers upside down, close over the ground'},
    'ROUND AND UP': {
        'orbit': 'round a flat circle, leant into it',
        'funnel': 'a funnel: leant right over, fast round a circle as round the inside of a funnel',
        'ridge': 'soars round a circle on its wings',
        'spiral': 'climbs round the circle, a spiral upward',
        'corkscrew': 'climbs round and round, a corkscrew upward',
        'harrier': 'slow and nose-high, climbing round a circle',
        'unwind': 'round the circle the other way, low',
        'hurricane': 'a hurricane: upside down, fast round a wide circle',
        'back-hurricane': 'upside down round a circle, flying backwards',
        'loop': 'one big loop, up and over',
        'power loops': 'two loops on end at full power',
        'split-s': 'half a roll and down through half a loop, back the other way',
        'stall-turn': 'straight up, stopped at the top and spun round there',
        'pop-top': 'straight up and over the top with the throttle cut',
        'dive': 'a dive: folds over and dives upside down, stopped close over the ground',
        'rocket': 'straight up upside down at full power, and over at the top',
        'full tilt': 'full throttle straight up into the sky, then falls and brakes just over the ground'},
    'ALONG THE RUNWAY': {
        'sweep': 'out along the runway and back, fast and low past the spectator',
        'sprint': 'flat out down the whole runway, low',
        'dash': 'a fast, low pass nose first along the runway',
        'knife turn': 'a hard turn standing on its edge',
        'knife pass': 'along the runway on its side, in knife-edge, low past the spectator',
        'rolling harrier': 'slow and nose-high along the runway, rolling all the way',
        'inverted-harrier': 'slow and nose-high along the runway, upside down',
        'tic-toc run': 'rocks from side to side down the runway, its blade tips scraping it',
        'tic-toc pass': 'rocks from side to side the whole runway at speed',
        'blade scrape': 'weaves along the runway, scraping it with its blade tips',
        'pad scrape': 'upside down round its pad, scraping it with its blade tips',
        'torque-roll': 'hangs on its propeller and spins about it, all along the runway'},
    'PROGRAM': {
        SHOW: 'its whole show before the spectator, every figure',
        COURSE: 'the obstacle course, flown through its gates among trees, houses and cars',
        PROGRAM: 'back to its usual program, nothing told: the show and the obstacle course by turns'},
}
SAID = {word: said for kind in KINDS.values() for word, said in kind.items()}


class Act(NamedTuple):

    """What one word tells a craft: that in words; a figure's rows, from the stand it begins on to the one it ends on, none where
    the word is a place in the program; the program's row that is."""

    said: str
    rows: tuple = ()
    at: int = 0


class Repertoire(NamedTuple):

    """All a craft can be told (`of`): {a word: its `Act`}; its program and what each of that one's flights takes of a pack; its
    show's rows off the pad, the stand over it, those down again; the wait before those, in the air, or after them, on its pad:
    a row, or none."""

    acts: dict
    program: tuple
    needs: tuple
    up: tuple
    over: tuple
    aloft: tuple
    down: tuple
    grounded: tuple
    #: The stop between its rounds and a figure, a row or none.
    stop: tuple
    #: Where a craft called back on its way down goes by the stage it is at, where that is not over its pad: LIFT, or None, on.
    back: dict


class Told(NamedTuple):

    """What a craft is told and has not flown yet: its figures in their order, the first the one under way; the row its program
    goes on from after them; whether it waits for a word before that; whether it is stopped dead ahead of the first, come off its
    rounds. A craft told nothing, in its program, has none."""

    queue: tuple = ()
    then: int = 0
    waits: bool = True
    stops: bool = False


class Move(NamedTuple):

    """What a craft is `told` now (`Told`, or None), and where that takes it: `how` (ON to RETURNED), to which `row` of its card."""

    told: Any
    how: str
    row: int


#: Where a craft is as a word reaches it (`place`): in its program; on its pad and not off it yet; at the figures it was told;
#: done with them, on its way down; down, its rotors let go.
AWAY, RISING, AT_IT, LEAVING, DOWN = 'away', 'rising', 'at it', 'leaving', 'on its pad'
#: Where a word or a pass takes it: on as it flies, its card another; back over its pad, its landing given up; off its pad
#: again from where it stands; the scene cut, the craft put on its pad; past all it was told, in its program again.
ON, BACK, OFF, CUT, RETURNED = 'flown on', 'called back', 'off its pad', 'scene cut', 'returned'
#: What a word does by where the craft is, a figure's first, one of the program's second.
JUMPS = {AWAY: (CUT, CUT), RISING: (ON, CUT), AT_IT: (ON, ON), LEAVING: (BACK, ON), DOWN: (OFF, CUT)}
#: The parts of a told flight in the order flown (`parts`): off its pad; over it; its figures, each back over it; waiting in the air;
#: on its way down; waiting on its pad; and past them its program.
UP, HELD, FIGURES, ALOFT, HOMEWARD, GROUNDED, PROGRAMMED = range(7)


def stands(row):
    """Whether a card's `row` is a stand, its craft the right way up over the floor and going nowhere."""
    figure = row[1]
    return (isinstance(figure, dict) and figure['height'] > 0.0 and figure['nose'] >= 0.0
            and not any(figure.get(name, 0.0) for name in MOVES))


def held(row):
    """A stand waited for till the craft is held on it, all in by its seconds."""
    name, figure, seconds, over, _waits = row
    return name, figure, max(seconds, over), over, 'held'


def named(show, name):
    """The `show`'s first row of that `name`."""
    return next(row for row in show if row[0] == name)


def strung(show, begins, *names):
    """A figure's rows where it begins where another one ends (`ALONE`): the `show`'s stand over home held at the place `begins`
    - its setpoints there -, then its rows of those `names`, the last of them held where it is a stand."""
    _catch, figure, *rest = held(named(show, CATCH))
    *rows, last = (named(show, name) for name in names)
    return ('out', dict(figure, **begins), *rest), *rows, held(last) if stands(last) else last


def _begun_on(row, show):
    """The stand a figure is begun on, held: `row`, or as high on the show's own over home where that says no place."""
    if row[1].get('home', 1.0) > 0.0:
        return held(row)
    name, figure, *rest = held(named(show, CATCH))
    return name, dict(figure, height=row[1]['height']), *rest


def _ended_on(row, show):
    """The stand a figure is ended on, held: `row`, or the show's way home where that is out where the show begins another figure -
    44 m off, a helicopter went there and back between two it was told."""
    at = row[1]['x'], row[1]['z']
    return held(row if at in ((0.0, 0.0), runway.PAD) else named(show, HOME))


def cut(show):
    """[(the figures' names, their rows from the stand before them to the stand after)] of a `show`, cut at its stands - no
    climb (CLIMBS) - and at its lift."""
    names = [row[0] for row in show]
    if LIFT not in names:
        return []
    lift, top = names.index(LIFT), CLIMBS * max(row[1]['height'] for row in show if 'held' in row[4].split() and stands(row))
    at = [lift] + [k for k in range(lift + 1, len(show)) if stands(show[k]) and show[k][1]['height'] < top]
    return [(tuple(names[a + 1:b]), (*(() if a == lift else (_begun_on(show[a], show),)), *show[a + 1:b], _ended_on(show[b], show)))
            for a, b in zip(at, at[1:]) if b > a + 1]


def of(flown):
    """The `Repertoire` of the flight's module `flown`: off its CARD, its show and then its course, and NEEDS; what it has of its
    own, its figures by themselves (`ALONE`) and what gives the row of its rounds (`ROUNDS`): with those the stand over its pad is
    passed and not waited for."""
    program, alone = flown.CARD, getattr(flown, 'ALONE', {})
    courses = aerobatics.pads(program)[1:2]                      # none of a card of one flight
    show, acts = program[:next(iter(courses), len(program))], {word: Act(SAID[word]) for word in (SHOW, PROGRAM)}
    acts.update({COURSE: Act(SAID[COURSE], at=course) for course in courses})
    names = [row[0] for row in show]
    if not set(names) & set(OVER):                               # a course by itself: nowhere to begin a figure from, its program alone
        return Repertoire(acts, program, flown.NEEDS, (), (), (), (), (), (), {})
    first = names.index(LIFT) + 1 if LIFT in names else next(k for k, row in enumerate(show) if callable(row[1]))
    rounds, stand = getattr(flown, 'ROUNDS', None), held(named(show, next(name for name in OVER if name in names)))
    over = (OVER_PAD, *stand[1:]) if rounds is None else (OVER_PAD, stand[1], 0.0, 0.0, '')
    acts.update(_figures(show, alone, over[1] if rounds is None else None))
    (_first, *leaves), *rest = (row for row in show if row[0] in WAY_DOWN)
    down = ((aerobatics.SPENT_TO, *leaves), *rest)               # by the name a flight spent among its figures goes down to
    return _waiting(Repertoire(acts, program, flown.NEEDS, show[:first], over, (), down, (), (), {}), show, rounds)


def _figures(show, alone, stand):
    """{a word: its `Act`} of the figures of a `show`: those `alone` by their own rows, the rest as `cut`; one begun on the `stand` over the
    pad waits for it once."""
    pieces, acts = [(figures, rows) for figures, rows in cut(show) if not set(figures) & set(alone)], {}
    for figures, rows in [((name,), rows) for name, rows in alone.items()] + pieces:
        rows = rows[int(rows[0][1] is stand):]
        acts.update({name: Act(SAID[name], rows) for name in figures if name in SAID and name not in acts})
    return acts


def _waiting(rep, show, rounds):
    """`rep` with where its craft waits for a word: on its pad, or in the air on its `rounds` where it has any."""
    if rounds is None:
        return rep._replace(grounded=((WAIT, show[0][1], WAIT_S, 0.0, 'fit'),))
    # On its wing a craft leaves its rounds over the runway alone, stopped dead there, flies its circuit out, whose way home stands
    # clear, and goes round again off the runway: sent to its next figure out of the rounds at 22 m/s, or out of the circuit, it flew
    # into the hangar, and hung on its propeller from its flare it would strike with its tail.
    back = {WAIT: None, rep.down[0][0]: None, **{row[0]: LIFT for row in rep.down[1:]}}
    return rep._replace(aloft=((WAIT, rounds, WAIT_S, 0.0, 'there'),), stop=(named(show, STOPS),), back=back)


def laid(rep, told):
    """(the card of a craft told `told`, the row that comes round to, what of a pack each of its flights takes): its figures one
    after the other, over its pad between, and its program from where it goes on; told nothing, that alone. A told flight takes
    no more of a pack than the show it is of, or it comes down for another; the wait after it changes the program's."""
    if told is None:
        return rep.program, 0, rep.needs
    k = aerobatics.pads(rep.program).index(told.then)
    program, needs = rep.program[told.then:] + rep.program[:told.then], rep.needs[k:] + rep.needs[:k]
    own = tuple(row for part in parts(rep, told) for row in part)
    return own + program, len(own), rep.needs[:1] * len(aerobatics.pads(own)) + needs


def parts(rep, told):
    """The rows of a flight told `told`, a part each (UP to GROUNDED)."""
    figures = tuple(row for word in told.queue for row in (*rep.acts[word].rows, rep.over))
    return rep.up, (rep.over, *rep.stop * told.stops), figures, rep.aloft * told.waits, rep.down, rep.grounded * told.waits


def within(rep, told, row):
    """(the part of a flight told `told` its card's `row` is in, how many rows into that)."""
    for part, rows in enumerate(parts(rep, told)):
        if row < len(rows):
            return part, row
        row -= len(rows)
    return PROGRAMMED, row


def row_at(rep, told, part, k):
    """The row of the card of a flight told `told` that is `k` into its `part`."""
    return sum(len(rows) for rows in parts(rep, told)[:part]) + k


def place(rep, told, route):
    """Where the craft of `route`, told `told`, is (JUMPS)."""
    if told is None:
        return AWAY
    part, _k = within(rep, told, route['row'])
    if route['landed'] or part in (GROUNDED, PROGRAMMED):
        return DOWN
    if part == UP and route['card'][route['row']][1]['height'] <= 0.0:           # pressed on its pad, its rotors being started
        return RISING
    return LEAVING if part in (ALOFT, HOMEWARD) or not told.queue else AT_IT


def _called(rep, told, now, stage):
    """The `Move` of a craft called back at its way down's `stage`, told `now` where it was told `told`: over its pad, off the runway
    again where it is on that, or none yet, its rounds or its circuit flown out first (`Repertoire.back`)."""
    to = rep.back.get(stage, OVER_PAD)
    return None if to is None else Move(now, BACK, len(rep.up) - int(to == LIFT))


def heard(rep, told, route, word):
    """The `Move` of a craft told `told` on `route` that hears `word`: a figure is flown after those it was told; a place in its
    program after the figure under way, with no wait before it but the one it is at and none of the others."""
    act, queue, row = rep.acts[word], () if told is None else told.queue, route['row']
    how = JUMPS[place(rep, told, route)][int(not act.rows)]
    part, k = (PROGRAMMED, 0) if told is None else within(rep, told, row)
    now = Told((*queue, word)) if act.rows else None if how == CUT else Told(queue[:1], act.at, part == ALOFT)
    called = _called(rep, told, now, route['card'][row][0]) if how == BACK else None
    if called is not None:
        return called
    if how in (ON, BACK):
        return Move(now, ON, row_at(rep, now, part, k))
    return Move(now, how, act.at)


def went(rep, told, route):
    """The `Move` a pass of `route` made, None where none: a figure is off the queue once the craft is back over its pad; come down
    with some left, its pack spent, it goes off again for them; past all it was told it is in its program."""
    if told is None:
        return None
    (part, k), queue = within(rep, told, route['row']), told.queue
    if part in (GROUNDED, PROGRAMMED) and queue:
        return Move(told, OFF, 0)
    if part == PROGRAMMED:
        return Move(None, RETURNED, (k + told.then) % len(rep.program))
    if part == FIGURES and k == len(rep.acts[queue[0]].rows):
        return Move(told._replace(queue=queue[1:], stops=False), ON, len(rep.up))
    if part == ALOFT and queue and 'there' in route.get('holds', ()):
        return Move(told._replace(stops=True), BACK, len(rep.up))
    waited_out = part == HOMEWARD and k > 0 and rep.back.get(rep.down[k - 1][0], OVER_PAD) is None
    if waited_out and queue and not route.get('seen', {}).get('spent'):
        return _called(rep, told, told, rep.down[k][0])
    return None


def offers(acts):
    """What a craft of those `acts` can be told, {a heading of KINDS: {a word: what it is}}, the headings it has words under."""
    kinds = {heading: {word: said for word, said in kind.items() if word in acts} for heading, kind in KINDS.items()}
    return {heading: said for heading, said in kinds.items() if said}


def meant(text, known: Any):
    """The word of the acts `known` that `text` names plainly: the one with the most words of its own, every one of them in it."""
    said = set(re.findall(r'[a-z0-9]+', text.lower()))
    fits = [(len(own), name) for name in known for own in (re.findall(r'[a-z0-9]+', name),) if set(own) <= said]
    return max(fits)[1] if fits else None
